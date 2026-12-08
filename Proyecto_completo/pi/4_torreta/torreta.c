// torreta.c: lado de la Raspberry: EKF + MPC + enlace con la ESP32 (ver torreta.h).

// Ideas clave: tres partes, en este orden: el reloj de la ESP32 visto desde la Raspberry, el
// puerto serie (con una version vacia fuera de Linux) y la torreta, cuyo punto de entrada es
// torreta_cuadro (pasos 1 a 4, numerados en el codigo).
#if defined(__linux__) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE // CLOCK_BOOTTIME
#endif
#include "torreta.h"

#include <time.h>

// ==========================================================================================
// Reloj de la ESP32 visto desde la Raspberry (ver torreta.h):

#include <math.h>

// -------------------------------------------------------------
// Deja el reloj sin muestras ni desfase.
void reloj_iniciar(Reloj *r, double ventana, double retardo_min)
{
    r->ventana = ventana;
    r->retardo_min = retardo_min;
    r->n = r->pos = 0;
    r->t_estado_ultimo = -INFINITY;
    r->desfase = 0.0;
    r->valido = 0;
}
// -------------------------------------------------------------
// Agrega un reporte (t_estado de la ESP32, t_llegada de la Raspberry) y recalcula el desfase.
void reloj_agregar(Reloj *r, double t_estado, double t_llegada)
{
    if (!isfinite(t_estado) || !isfinite(t_llegada))
        return;
    // La ESP32 se reinicio (su reloj volvio atras): las muestras viejas tienen otro desfase.
    if (t_estado < r->t_estado_ultimo)
        r->n = r->pos = 0;
    r->t_estado_ultimo = t_estado;
    r->t_llegada[r->pos] = t_llegada;
    r->dif[r->pos] = t_estado - t_llegada;
    r->pos = (r->pos + 1) % RELOJ_MUESTRAS;
    if (r->n < RELOJ_MUESTRAS)
        r->n++;
    // El reporte de menor retardo de la ventana es el de mayor diferencia. Se recorre todo el
    // buffer (a lo mas RELOJ_MUESTRAS) en vez de mantener un maximo deslizante: es mas simple y
    // cuesta microsegundos.
    double mx = -INFINITY;
    for (int i = 0; i < r->n; ++i)
        if (t_llegada - r->t_llegada[i] <= r->ventana && r->dif[i] > mx)
            mx = r->dif[i];
    r->desfase = mx + r->retardo_min;
    r->valido = 1;
}
// -------------------------------------------------------------
// Lleva un instante del reloj de la Raspberry al de la ESP32.
double reloj_a_esp32(const Reloj *r, double t)
{
    return t + r->desfase;
}

// ==========================================================================================
// Puerto serie hacia la ESP32 y hora de la Raspberry (ver torreta.h):
#ifdef __linux__

#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>


#if TORRETA_BAUDIOS != 921600
#error "Ajustar la constante B921600 de uart_abrir"
#endif

// -------------------------------------------------------------
// Abre el puerto en modo crudo 8N1, sin bloqueo, a 921600 baudios. Devuelve el descriptor o -1.
int uart_abrir(const char *puerto)
{
    const int fd = open(puerto, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0)
        return -1;
    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) {
        close(fd);
        return -1;
    }
    cfmakeraw(&tio); // 8N1, sin eco ni traduccion de bytes
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~CRTSCTS;
    cfsetispeed(&tio, B921600);
    cfsetospeed(&tio, B921600);
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        close(fd);
        return -1;
    }
    tcflush(fd, TCIOFLUSH); // descarta lo que la ESP32 mando antes (mensajes de arranque)
    return fd;
}
// -------------------------------------------------------------
// Lee lo que haya sin esperar (0 si no hay nada, -1 si fallo).
int uart_leer(int fd, uint8_t *buf, int max)
{
    const ssize_t n = read(fd, buf, (size_t)max);
    if (n < 0)
        return (errno == EAGAIN || errno == EWOULDBLOCK) ? 0 : -1;
    return (int)n;
}
// -------------------------------------------------------------
// Escribe los n bytes, reintentando mientras el puerto este ocupado.
int uart_escribir(int fd, const uint8_t *buf, int n)
{
    while (n > 0) {
        const ssize_t m = write(fd, buf, (size_t)n);
        if (m < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
                continue;
            return 0;
        }
        buf += m;
        n -= (int)m;
    }
    return 1;
}
// -------------------------------------------------------------
// Hora de la Raspberry (s, CLOCK_BOOTTIME).
double uart_ahora(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_BOOTTIME, &ts);
    return ts.tv_sec + 1e-9 * ts.tv_nsec;
}
#else
// -------------------------------------------------------------
// Fuera de Linux (PC): sin puerto serie; la hora es la de C.
int uart_abrir(const char *puerto)
{
    (void)puerto;
    return -1;
}
int uart_leer(int fd, uint8_t *buf, int max)
{
    (void)fd, (void)buf, (void)max;
    return -1;
}
int uart_escribir(int fd, const uint8_t *buf, int n)
{
    (void)fd, (void)buf, (void)n;
    return 0;
}
double uart_ahora(void)
{
    struct timespec ts;
    timespec_get(&ts, TIME_UTC);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}
#endif

// ==========================================================================================
// La torreta:
#include <math.h>
#include <string.h>

// -------------------------------------------------------------
// Ultimo reporte de estado guardado.
static const Estado *ultimo(const Torreta *t)
{
    return &t->hist[(t->hist_pos + TORRETA_HISTORIA - 1) % TORRETA_HISTORIA];
}
// -------------------------------------------------------------
// Configuracion del MPC con los valores de la ESP32 (parametros.h) y latencia de 20 ms.
MpcConfig torreta_config_mpc(void)
{
    MpcConfig c = mpc_config_por_defecto();
    c.q_min[0] = Q_MIN_PAN + MARGEN_LIMITE;
    c.q_max[0] = Q_MAX_PAN - MARGEN_LIMITE;
    c.q_min[1] = Q_MIN_TILT + MARGEN_LIMITE;
    c.q_max[1] = Q_MAX_TILT - MARGEN_LIMITE;
    c.qd_max = QD_MAX;
    c.u_max = U_MAX;
    c.frenado = FRENADO;
    c.Ts = TS_PLAN_US * 1e-6; // mpc_iniciar verifica que sea el del solver generado
    c.latencia = 0.020;
    return c;
}
// -------------------------------------------------------------
// Inicia MPC, supervisor del EKF, reloj y lector de tramas. Devuelve 0 si la latencia no es un numero entero
// de ms o si el MPC no se pudo crear.
int torreta_iniciar(Torreta *t, const MpcConfig *cfg_mpc, const ConfigEKF *cfg_ekf,
                    const ConfigSeguimiento *cfg_seg)
{
    memset(t, 0, sizeof(*t));
    const double L_ms = cfg_mpc->latencia * 1e3;
    if (!(fabs(L_ms - round(L_ms)) < 1e-6))
        return 0;
    t->latencia_us = (int64_t)llround(L_ms) * 1000;
    t->t_llegada = t->t_m = t->q_m[0] = t->q_m[1] = t->nis = t->sigma_ultima = NAN;
    if (!mpc_iniciar(&t->mpc, cfg_mpc))
        return 0;
    t->cfg_ekf = *cfg_ekf;
    t->cfg_seg = *cfg_seg;
    seguimiento_iniciar(&t->seg, cfg_seg, cfg_ekf, &t->mpc.cfg.geo);
    // Retardo minimo de un reporte: lo que tarda su trama en el cable.
    reloj_iniciar(&t->reloj, 2.0, (5 + PROTOCOLO_DATOS_ESTADO) * 10.0 / TORRETA_BAUDIOS);
    protocolo_iniciar(&t->lector);
    return 1;
}
// -------------------------------------------------------------
// Libera el solver del MPC.
void torreta_liberar(Torreta *t)
{
    mpc_liberar(&t->mpc);
}
// -------------------------------------------------------------
// Procesa los bytes leidos de la UART: guarda cada reporte de estado en la historia y alimenta
// el reloj. Si la ESP32 se reinicio, empieza de cero.
void torreta_recibir(Torreta *t, const uint8_t *bytes, int n, double t_llegada)
{
    for (int i = 0; i < n; ++i) {
        if (protocolo_leer(&t->lector, bytes[i]) != PROTOCOLO_ESTADO)
            continue;
        Estado e;
        protocolo_decodificar_estado(&t->lector, &e);
        if (t->hist_n > 0 && e.t_estado <= ultimo(t)->t_estado) {
            // La ESP32 se reinicio (su reloj volvio atras): el EKF y los planes recordados por el
            // MPC estan en el reloj viejo. Se empieza de cero (el reloj se reinicia solo).
            t->hist_n = t->hist_pos = 0;
            t->hay_plan = 0;
            seguimiento_iniciar(&t->seg, &t->cfg_seg, &t->cfg_ekf, &t->mpc.cfg.geo);
            t->mpc.hist_n = t->mpc.hist_pos = 0;
            mpc_reiniciar(&t->mpc);
        }
        t->hist[t->hist_pos] = e;
        t->hist_pos = (t->hist_pos + 1) % TORRETA_HISTORIA;
        if (t->hist_n < TORRETA_HISTORIA)
            t->hist_n++;
        t->t_llegada = t_llegada;
        // Si llegaron varios reportes en la misma lectura, los mas viejos parecen demorados: el
        // reloj se queda con el de menor retardo, asi que no molestan.
        reloj_agregar(&t->reloj, e.t_estado * 1e-6, t_llegada);
    }
}
// -------------------------------------------------------------
// Pose del encoder en el instante s (s, reloj de la ESP32): interpolada entre los dos reportes que
// lo rodean; despues del ultimo, extrapolada con la velocidad comandada; antes del primero, la de
// ese reporte.
static void pose_en(const Torreta *t, double s, double q[2])
{
    const Estado *b = ultimo(t);
    if (s >= b->t_estado * 1e-6) {
        for (int j = 0; j < 2; ++j)
            q[j] = b->q_enc[j] + b->qd[j] * (s - b->t_estado * 1e-6);
        return;
    }
    for (int i = 2; i <= t->hist_n; ++i) {
        const Estado *a = &t->hist[(t->hist_pos + TORRETA_HISTORIA - i) % TORRETA_HISTORIA];
        const double ta = a->t_estado * 1e-6, tb = b->t_estado * 1e-6;
        if (ta <= s) {
            const double w = (s - ta) / (tb - ta);
            for (int j = 0; j < 2; ++j)
                q[j] = a->q_enc[j] + w * (b->q_enc[j] - a->q_enc[j]);
            return;
        }
        b = a;
    }
    q[0] = b->q_enc[0];
    q[1] = b->q_enc[1];
}
// -------------------------------------------------------------
// Pixel y covarianza donde el EKF espera ver el blanco en el cuadro (para la percepcion).
int torreta_puerta(const Torreta *t, double t_captura, double sigma, double s[2], double S[4])
{
    if (t->hist_n == 0)
        return 0;
    const double t_m = reloj_a_esp32(&t->reloj, t_captura);
    double q[2];
    pose_en(t, t_m, q);
    return ekf_puerta_imagen(&t->seg.ekf, &t->mpc.cfg.geo, q, t_m, sigma, s, S);
}
// -------------------------------------------------------------
// Un cuadro: supervisor del EKF con la deteccion, MPC desde el ultimo estado de la ESP32 y trama del plan.
int torreta_cuadro(Torreta *t, double t_captura, const double z[2], double sigma, uint8_t trama[PROTOCOLO_LARGO_MAX],
                   int *largo)
{
    *largo = 0;
    t->hay_z = z != NULL;
    t->aceptada = 0;
    t->nis = NAN;
    if (z)
        t->sigma_ultima = sigma;
    if (t->hist_n == 0)
        return TORRETA_SIN_ESTADO;
    const Estado *e = ultimo(t);

    // 1-2. Deteccion al reloj de la ESP32, con la pose de ese instante, y supervisor del EKF.
    const double t_m = reloj_a_esp32(&t->reloj, t_captura);
    t->t_m = t_m;
    pose_en(t, t_m, t->q_m);
    MedicionEKF m = {t_m, {0.0, 0.0}, sigma, {t->q_m[0], t->q_m[1]}};
    if (z) {
        m.z[0] = z[0];
        m.z[1] = z[1];
    }
    t->aceptada = seguimiento_cuadro(&t->seg, z ? &m : NULL, t_m);
    t->nis = t->seg.nis;

    // Otro cuadro con el mismo ultimo reporte (cuadros que terminan casi juntos): su plan empieza
    // 1 ms despues que el anterior. Con el mismo t_inicio, la ESP32 lo descartaria si el anterior
    // ya empezo; con uno posterior, lo reemplaza en ese instante, y el MPC lo modela exacto (son
    // dos planes recordados con inicios distintos).
    t->repetidos = t->hay_plan && e->t_estado == t->t_estado_plan ? t->repetidos + 1 : 0;
    const int64_t L = t->latencia_us + 1000 * (int64_t)t->repetidos;
    if (L > (MPC_HISTORIA - 2) * t->mpc.cfg.Ts * 1e6) // mas de lo que el MPC puede compensar
        return TORRETA_SIN_ESTADO_NUEVO;
    t->hay_plan = 1;
    t->t_estado_plan = e->t_estado;

    // 3. MPC desde el ultimo estado de la ESP32; el plan empieza en t_estado + L.
    const double x0[4] = {e->q[0], e->q[1], e->qd[0], e->qd[1]};
    const MpcBlanco b = {seguimiento_predecir_blanco, &t->seg};
    double U[MPC_HORIZONTE][2];
    t->mpc.cfg.latencia = L * 1e-6; // el MPC adelanta x0 hasta t_a + cfg.latencia
    const int r = mpc_resolver(&t->mpc, &b, e->t_estado * 1e-6, x0, U);
    t->mpc.cfg.latencia = t->latencia_us * 1e-6;

    // 4. Plan con su t_inicio en el reloj de la ESP32.
    Plan p;
    p.id = t->id++;
    p.t_inicio = e->t_estado + L;
    for (int i = 0; i < HORIZONTE_MPC; ++i)
        for (int j = 0; j < 2; ++j)
            p.U[i][j] = (float)U[i][j];
    *largo = protocolo_codificar_plan(&p, t->mpc.cfg.u_max, trama);
    return r;
}
