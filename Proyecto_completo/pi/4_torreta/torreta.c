// torreta.c: lado de la Raspberry: EKF + MPC + enlace con la ESP32 (ver torreta.h).

// La torreta es el "pegamento" del lazo: recibe los reportes de estado de la ESP32, lleva cada
// cuadro de la cámara al reloj de la ESP32, se lo pasa a la estimación y con su predicción resuelve
// el MPC, cuyo plan se envía de vuelta a la ESP32.
//
// Orden del archivo: reloj de la ESP32, puerto serie (con una versión vacía fuera de Linux) y la
// torreta, cuyo punto de entrada es torreta_cuadro (al final, pasos 1 a 4).
#if defined(__linux__) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE // CLOCK_BOOTTIME
#endif
#include "torreta.h"

#include <math.h>
#include <string.h>
#include <time.h>

// ==========================================================================================
// 1. Reloj de la ESP32 visto desde la Raspberry:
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
// Agrega un reporte y recalcula el desfase.
//   Recordemos (detalle en torreta.h):
//   - dif = t_estado - t_llegada = desfase - retardo del reporte.
//   - El reporte menos demorado de la ventana es el de mayor dif: desfase = max(dif) + retardo_min.
void reloj_agregar(Reloj *r, double t_estado, double t_llegada)
{
    if (!isfinite(t_estado) || !isfinite(t_llegada))
        return;
    if (t_estado < r->t_estado_ultimo) // la ESP32 se reinició: las muestras viejas tienen otro desfase
        r->n = r->pos = 0;
    r->t_estado_ultimo = t_estado;
    r->t_llegada[r->pos] = t_llegada; // guarda en el buffer circular
    r->dif[r->pos] = t_estado - t_llegada;
    r->pos = (r->pos + 1) % RELOJ_MUESTRAS;
    if (r->n < RELOJ_MUESTRAS)
        r->n++;
    // Mayor dif de la ventana (se recorre todo el buffer: es simple y cuesta microsegundos):
    double dif_max = -INFINITY;
    for (int muestra = 0; muestra < r->n; ++muestra)
        if (t_llegada - r->t_llegada[muestra] <= r->ventana && r->dif[muestra] > dif_max)
            dif_max = r->dif[muestra];
    r->desfase = dif_max + r->retardo_min;
    r->valido = 1;
}
// -------------------------------------------------------------
// Lleva un instante del reloj de la Raspberry al de la ESP32.
double reloj_a_esp32(const Reloj *r, double t)
{
    return t + r->desfase;
}

// ==========================================================================================
// 2. Puerto serie hacia la ESP32 y hora de la Raspberry:
#ifdef __linux__

#include <errno.h>
#include <fcntl.h>
#include <termios.h>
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
    cfmakeraw(&tio);                // 8N1, sin eco ni traducción de bytes
    tio.c_cflag |= CLOCAL | CREAD;  // ignora las líneas de módem y habilita la recepción
    tio.c_cflag &= ~CRTSCTS;        // sin control de flujo por hardware
    cfsetispeed(&tio, B921600);
    cfsetospeed(&tio, B921600);
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        close(fd);
        return -1;
    }
    tcflush(fd, TCIOFLUSH); // descarta lo que la ESP32 mandó antes (mensajes de arranque)
    return fd;
}
// -------------------------------------------------------------
// Lee lo que haya sin esperar (0 si no hay nada, -1 si falló).
int uart_leer(int fd, uint8_t *buf, int max)
{
    const ssize_t n = read(fd, buf, (size_t)max);
    if (n < 0)
        return (errno == EAGAIN || errno == EWOULDBLOCK) ? 0 : -1; // "no hay nada" no es un error
    return (int)n;
}
// -------------------------------------------------------------
// Escribe los n bytes, reintentando mientras el puerto esté ocupado.
int uart_escribir(int fd, const uint8_t *buf, int n)
{
    while (n > 0) {
        const ssize_t escritos = write(fd, buf, (size_t)n);
        if (escritos < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) // ocupado: reintentar
                continue;
            return 0;
        }
        buf += escritos; // avanza a lo que falta
        n -= (int)escritos;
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
// 3. La torreta:
// -------------------------------------------------------------
// Último reporte de estado guardado.
static const Estado *ultimo(const Torreta *t)
{
    return &t->hist[(t->hist_pos + TORRETA_HISTORIA - 1) % TORRETA_HISTORIA];
}
// -------------------------------------------------------------
// Configuración del MPC con los valores de la ESP32 (parametros.h) y latencia de 20 ms.
MpcConfig torreta_config_mpc(void)
{
    MpcConfig c = mpc_config_por_defecto();
    c.q_min[0] = Q_MIN_PAN + MARGEN_LIMITE;  // recorrido de pan, con margen hasta el tope
    c.q_max[0] = Q_MAX_PAN - MARGEN_LIMITE;
    c.q_min[1] = Q_MIN_TILT + MARGEN_LIMITE; // recorrido de tilt
    c.q_max[1] = Q_MAX_TILT - MARGEN_LIMITE;
    c.qd_max = QD_MAX;
    c.u_max = U_MAX;
    c.frenado = FRENADO;
    c.Ts = TS_PLAN_US * 1e-6; // mpc_iniciar verifica que sea el del solver generado
    c.latencia = 0.020;
    return c;
}
// -------------------------------------------------------------
// Inicia el MPC, el supervisor del EKF, el reloj y el lector de tramas. Devuelve 0 si la latencia
// no es un número entero de ms o si el MPC no se pudo crear.
int torreta_iniciar(Torreta *t, const MpcConfig *cfg_mpc, const ConfigEKF *cfg_ekf,
                    const ConfigSeguimiento *cfg_seg)
{
    memset(t, 0, sizeof(*t));
    // Latencia en ms enteros (la grilla de la ESP32):
    const double L_ms = cfg_mpc->latencia * 1e3;
    if (!(fabs(L_ms - round(L_ms)) < 1e-6))
        return 0;
    t->latencia_us = (int64_t)llround(L_ms) * 1000;
    t->t_llegada = t->t_m = t->q_m[0] = t->q_m[1] = t->nis = t->sigma_ultima = NAN; // "sin dato" para el dashboard
    // Módulos:
    if (!mpc_iniciar(&t->mpc, cfg_mpc))
        return 0;
    t->cfg_ekf = *cfg_ekf;
    t->cfg_seg = *cfg_seg;
    seguimiento_iniciar(&t->seg, cfg_seg, cfg_ekf, &t->mpc.cfg.geo);
    reloj_iniciar(&t->reloj, 2.0, (5 + PROTOCOLO_DATOS_ESTADO) * 10.0 / TORRETA_BAUDIOS); // retardo_min: la trama en el cable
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
// Procesa los bytes leídos de la UART: guarda cada reporte de estado en la historia y alimenta el
// reloj. Si la ESP32 se reinició, empieza de cero.
void torreta_recibir(Torreta *t, const uint8_t *bytes, int n, double t_llegada)
{
    for (int byte = 0; byte < n; ++byte) {
        if (protocolo_leer(&t->lector, bytes[byte]) != PROTOCOLO_ESTADO) // aún no se completa un reporte
            continue;
        Estado e;
        protocolo_decodificar_estado(&t->lector, &e);
        // La ESP32 se reinició (su reloj volvió atrás): el EKF y los planes del MPC están en el
        // reloj viejo. Se reinician (el reloj se reinicia solo en reloj_agregar).
        if (t->hist_n > 0 && e.t_estado <= ultimo(t)->t_estado) {
            t->hist_n = t->hist_pos = 0;
            t->hay_plan = 0;
            seguimiento_iniciar(&t->seg, &t->cfg_seg, &t->cfg_ekf, &t->mpc.cfg.geo);
            t->mpc.hist_n = t->mpc.hist_pos = 0;
            mpc_reiniciar(&t->mpc);
        }
        t->hist[t->hist_pos] = e; // guarda en el buffer circular
        t->hist_pos = (t->hist_pos + 1) % TORRETA_HISTORIA;
        if (t->hist_n < TORRETA_HISTORIA)
            t->hist_n++;
        t->t_llegada = t_llegada;
        // Varios reportes en la misma lectura parecen demorados, pero el reloj se queda con el de
        // menor retardo, así que no molestan.
        reloj_agregar(&t->reloj, e.t_estado * 1e-6, t_llegada);
    }
}
// -------------------------------------------------------------
// Pose del encoder en el instante s (s, reloj de la ESP32).
//   Recordemos:
//   - Entre dos reportes: interpolación lineal entre sus poses.
//   - Después del último: se extrapola con la velocidad comandada.
//   - Antes del primero guardado: la pose de ese reporte.
static void pose_en(const Torreta *t, double s, double q[2])
{
    const Estado *despues = ultimo(t);
    if (s >= despues->t_estado * 1e-6) { // después del último: extrapolar
        for (int eje = 0; eje < 2; ++eje)
            q[eje] = despues->q_enc[eje] + despues->qd[eje] * (s - despues->t_estado * 1e-6);
        return;
    }
    // Recorre la historia hacia atrás hasta el par de reportes que rodea a s:
    for (int atras = 2; atras <= t->hist_n; ++atras) {
        const Estado *antes = &t->hist[(t->hist_pos + TORRETA_HISTORIA - atras) % TORRETA_HISTORIA];
        const double t_antes = antes->t_estado * 1e-6, t_despues = despues->t_estado * 1e-6;
        if (t_antes <= s) {
            const double peso = (s - t_antes) / (t_despues - t_antes); // 0 en "antes", 1 en "despues"
            for (int eje = 0; eje < 2; ++eje)
                q[eje] = antes->q_enc[eje] + peso * (despues->q_enc[eje] - antes->q_enc[eje]);
            return;
        }
        despues = antes;
    }
    q[0] = despues->q_enc[0]; // antes del primero guardado
    q[1] = despues->q_enc[1];
}
// -------------------------------------------------------------
// Píxel y covarianza donde el EKF espera ver el blanco en el cuadro (para la percepción).
int torreta_puerta(const Torreta *t, double t_captura, double sigma, double s[2], double S[4])
{
    if (t->hist_n == 0)
        return 0;
    const double t_m = reloj_a_esp32(&t->reloj, t_captura);
    double q[2];
    pose_en(t, t_m, q);
    return ekf_umbral_imagen(&t->seg.ekf, &t->mpc.cfg.geo, q, t_m, sigma, s, S);
}
// -------------------------------------------------------------
// Un cuadro de la cámara.
//   Recordemos el flujo (torreta.h):
//   1-2. Detección al reloj de la ESP32, con la pose de ese instante, y supervisor del EKF.
//   3. MPC desde el último estado de la ESP32; el plan empieza en t_estado + L.
//   4. Trama del plan con su t_inicio.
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

    // 1-2. Detección y supervisor:
    const double t_m = reloj_a_esp32(&t->reloj, t_captura); // captura en el reloj de la ESP32
    t->t_m = t_m;
    pose_en(t, t_m, t->q_m);
    MedicionEKF m = {t_m, {0.0, 0.0}, sigma, {t->q_m[0], t->q_m[1]}};
    if (z) {
        m.z[0] = z[0];
        m.z[1] = z[1];
    }
    t->aceptada = seguimiento_cuadro(&t->seg, z ? &m : NULL, t_m);
    t->nis = t->seg.nis;

    // Otro cuadro con el mismo último reporte (cuadros que terminan casi juntos): su plan empieza
    // 1 ms después que el anterior. Así la ESP32 lo toma en vez de descartarlo, y el MPC lo modela
    // exacto (son dos planes recordados con inicios distintos).
    t->repetidos = t->hay_plan && e->t_estado == t->t_estado_plan ? t->repetidos + 1 : 0;
    const int64_t L = t->latencia_us + 1000 * (int64_t)t->repetidos; // us
    if (L > (MPC_HISTORIA - 2) * t->mpc.cfg.Ts * 1e6) // más de lo que el MPC puede compensar
        return TORRETA_SIN_ESTADO_NUEVO;
    t->hay_plan = 1;
    t->t_estado_plan = e->t_estado;

    // 3. MPC desde el último estado de la ESP32:
    const double x0[4] = {e->q[0], e->q[1], e->qd[0], e->qd[1]};
    const MpcBlanco blanco = {seguimiento_predecir_blanco, &t->seg};
    double U[MPC_HORIZONTE][2];
    t->mpc.cfg.latencia = L * 1e-6; // el MPC adelanta x0 hasta t_a + latencia
    const int estado = mpc_resolver(&t->mpc, &blanco, e->t_estado * 1e-6, x0, U);
    t->mpc.cfg.latencia = t->latencia_us * 1e-6; // devuelve la nominal

    // 4. Trama del plan, con su t_inicio en el reloj de la ESP32:
    Plan p;
    p.id = t->id++;
    p.t_inicio = e->t_estado + L;
    for (int etapa = 0; etapa < HORIZONTE_MPC; ++etapa)
        for (int eje = 0; eje < 2; ++eje)
            p.U[etapa][eje] = (float)U[etapa][eje];
    *largo = protocolo_codificar_plan(&p, t->mpc.cfg.u_max, trama);
    return estado;
}
