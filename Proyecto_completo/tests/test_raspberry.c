// Lado de la Raspberry (pi/4_torreta/torreta.h) en lazo cerrado con una ESP32 simulada con el codigo
// del firmware (esp32/src: ejecutor de planes y protocolo).
//
// Simulacion a 1 kHz en el reloj de la Raspberry. El reloj de la ESP32 esta desfasado 3,7 s (mas
// una fraccion de ms). La ESP32 ejecuta los planes y reporta su estado cada 10 ms, con 0,5 a 2 ms
// de viaje; los planes tardan 1 a 3 ms en llegar. La camara captura a 50 fps, con la torreta en la
// pose real de ese instante, y cada cuadro tarda 10 a 60 ms en procesarse (en orden). El lazo
// interno sigue la referencia sin error (q del encoder = q comandada).
#include <string.h>

#include "plan.h"
#include "prueba.h"
#include "protocolo.h"
#include "torreta.h"

static Torreta rpi;
static unsigned sem;

static double azar(void) // uniforme en [0, 1)
{
    sem = sem * 1103515245u + 12345u;
    return ((sem >> 8) & 0xffff) / 65536.0;
}

// Mensajes en viaje (en un sentido): llegan cuando la hora de la Raspberry alcanza t_llega.
typedef struct {
    int64_t t_llega[64];
    uint8_t b[64][PROTOCOLO_LARGO_MAX];
    int n[64], cuantos;
} Cable;

static void cable_poner(Cable *c, int64_t t_llega, const uint8_t *b, int n)
{
    CHECK(c->cuantos < 64);
    c->t_llega[c->cuantos] = t_llega;
    memcpy(c->b[c->cuantos], b, n);
    c->n[c->cuantos++] = n;
}

// Saca (en orden de llegada) los mensajes que ya llegaron y los junta en buf. Devuelve los bytes.
static int cable_sacar(Cable *c, int64_t ahora, uint8_t *buf)
{
    int total = 0, k = 0;
    for (int i = 0; i < c->cuantos; ++i)
        if (c->t_llega[i] <= ahora) {
            memcpy(buf + total, c->b[i], c->n[i]);
            total += c->n[i];
        } else {
            c->t_llega[k] = c->t_llega[i];
            memcpy(c->b[k], c->b[i], c->n[i]);
            c->n[k++] = c->n[i];
        }
    c->cuantos = k;
    return total;
}

typedef struct {
    double err_rms;   // error de imagen rms (px) desde t_desde, sin el ruido de la deteccion
    int fallos_qp;    // mpc_resolver con fallo del QP
    int planes;       // planes enviados
    int tardios;      // planes que llegaron despues de su t_inicio
    double err_reloj; // |desfase estimado - real| al final (s)
    double q_ext[2][2]; // minimo y maximo de cada eje en toda la corrida (rad)
} Resultado;

// Corre dur s con L = latencia. Si reinicio > 0, la ESP32 se reinicia en ese instante (su reloj
// vuelve cerca de 0 y la referencia arranca quieta donde esta la torreta).
// Blanco: psi = psi0 + v t (rad, rad/s).
static double psi0[2] = {-0.6, 0.1}, v_psi[2] = {0.3, 0.02};

static Resultado correr(double latencia, double dur, double reinicio, double t_desde)
{
    static Cable a_esp, a_rpi;
    static struct {
        int64_t t_cap, t_listo;
        double z[2];
    } cuadros[16];
    Resultado res = {0};
    memset(&a_esp, 0, sizeof(a_esp));
    memset(&a_rpi, 0, sizeof(a_rpi));
    int n_cuadros = 0;
    sem = 99u;

    MpcConfig cm = torreta_config_mpc(); // limites reales de la torreta
    cm.latencia = latencia;
    const ConfigEKF ce = ekf_config_por_defecto();
    const ConfigSeguimiento cs = seguimiento_config_por_defecto();
    CHECK(torreta_iniciar(&rpi, &cm, &ce, &cs));

    int64_t desfase = 3700437; // reloj ESP32 = reloj Raspberry + desfase (us)
    Ejecutor ej;
    Lector lector_esp;
    ejecutor_iniciar(&ej, 20000, cm.frenado * cm.u_max);
    protocolo_iniciar(&lector_esp);
    double x[4] = {0, 0, 0, 0}; // torreta: q, qd (la referencia y la real coinciden)
    double q_min_vista[2] = {INFINITY, INFINITY}, q_max_vista[2] = {-INFINITY, -INFINITY};
    double e2 = 0.0;
    int ne = 0, reiniciada = 0;
    uint8_t buf[64 * PROTOCOLO_LARGO_MAX], trama[PROTOCOLO_LARGO_MAX];
    const int64_t fin = (int64_t)(dur * 1e6);

    for (int64_t T = 0; T < fin; T += 1000) {
        const double t = T * 1e-6;
        // Blanco: se mueve a velocidad constante.
        const double psi[2] = {psi0[0] + v_psi[0] * t, psi0[1] + v_psi[1] * t};

        if (reinicio > 0.0 && !reiniciada && t >= reinicio) { // la ESP32 se reinicia
            reiniciada = 1;
            desfase = -T + 123000;
            ejecutor_iniciar(&ej, 20000, cm.frenado * cm.u_max);
            protocolo_iniciar(&lector_esp);
            x[2] = x[3] = 0.0;
        }

        // --- ESP32, en su reloj ---
        const int64_t te = T + desfase;
        int n = cable_sacar(&a_esp, T, buf);
        for (int i = 0; i < n; ++i)
            if (protocolo_leer(&lector_esp, buf[i]) == PROTOCOLO_PLAN) {
                Plan p;
                protocolo_decodificar_plan(&lector_esp, cm.u_max, &p);
                res.tardios += p.t_inicio < te;
                ejecutor_recibir(&ej, &p, te);
            }
        double u[2];
        const int banderas = ejecutor_aceleracion(&ej, te, x + 2, 1e-3, u);
        if (T % 10000 == 0) { // estado cada 10 ms
            Estado e = {te, ej.hay_plan_actual ? ej.plan_actual.id : 0, (uint8_t)banderas,
                        {(float)x[0], (float)x[1]}, {(float)x[2], (float)x[3]}, {(float)x[0], (float)x[1]}};
            const int m = protocolo_codificar_estado(&e, trama);
            cable_poner(&a_rpi, T + 500 + (int64_t)(1500 * azar()), trama, m);
        }

        // --- Raspberry ---
        n = cable_sacar(&a_rpi, T, buf);
        if (n > 0)
            torreta_recibir(&rpi, buf, n, t);
        if (T % 20000 == 7000) { // captura (50 fps), con la pose real de este instante
            CHECK(n_cuadros < 16);
            const int64_t listo = T + 10000 + (int64_t)(50000 * azar());
            cuadros[n_cuadros].t_cap = T;
            cuadros[n_cuadros].t_listo = n_cuadros > 0 && cuadros[n_cuadros - 1].t_listo > listo
                                             ? cuadros[n_cuadros - 1].t_listo : listo; // en orden
            geo_h(&cm.geo, x, psi, cuadros[n_cuadros].z);
            if (t >= t_desde && !(reiniciada && t < reinicio + 1.5)) {
                const double ex = cuadros[n_cuadros].z[0] - cm.geo.cu, ey = cuadros[n_cuadros].z[1] - cm.geo.cv;
                e2 += ex * ex + ey * ey;
                ++ne;
            }
            for (int j = 0; j < 2; ++j) // ruido de deteccion, desviacion 1 px
                cuadros[n_cuadros].z[j] += sqrt(12.0) * (azar() - 0.5);
            ++n_cuadros;
        }
        while (n_cuadros > 0 && cuadros[0].t_listo <= T) { // cuadros procesados: EKF + MPC + plan
            int largo;
            const int r = torreta_cuadro(&rpi, cuadros[0].t_cap * 1e-6, cuadros[0].z, 1.0, trama, &largo);
            res.fallos_qp += r != 0 && r != MPC_SIN_BLANCO && r != TORRETA_SIN_ESTADO && r != TORRETA_SIN_ESTADO_NUEVO;
            if (largo > 0) {
                cable_poner(&a_esp, T + 1000 + (int64_t)(2000 * azar()), trama, largo);
                ++res.planes;
            }
            memmove(cuadros, cuadros + 1, (size_t)(--n_cuadros) * sizeof(cuadros[0]));
        }

        for (int j = 0; j < 2; ++j) {
            q_min_vista[j] = fmin(q_min_vista[j], x[j]);
            q_max_vista[j] = fmax(q_max_vista[j], x[j]);
        }
        for (int j = 0; j < 2; ++j) { // la torreta durante el tick, con la aceleracion del plan
            x[j] += 1e-3 * x[2 + j] + 0.5e-6 * u[j];
            x[2 + j] += 1e-3 * u[j];
        }
    }
    res.err_rms = ne > 0 ? sqrt(e2 / ne) : INFINITY;
    res.err_reloj = fabs(rpi.reloj.desfase - desfase * 1e-6);
    for (int j = 0; j < 2; ++j)
        res.q_ext[j][0] = q_min_vista[j], res.q_ext[j][1] = q_max_vista[j];
    torreta_liberar(&rpi);
    return res;
}
//---------------------------------------------------------------------------
// Con L = 20 ms (cubre la edad del reporte, 10 ms, mas los viajes): ningun plan tardio, sin fallos
// del QP, un plan por cuadro, el reloj estimado a menos de 1 ms y el blanco centrado mientras se
// mueve a 0,3 rad/s (de -0,6 a 1,2 rad de pan, dentro del recorrido real). Medido: 3,5 px rms; con el cuadro procesado siempre a los 20 ms, 1,8 px (el
// resto lo cuestan los cuadros que se atrasan y retienen a los siguientes).
static void lazo_completo_centra_el_blanco(void)
{
    const Resultado r = correr(0.020, 6.0, -1.0, 2.0);
    CHECK(r.tardios == 0);
    CHECK(r.fallos_qp == 0);
    CHECK(r.planes >= 298); // 300 cuadros: un plan por cuadro (salvo los primeros, sin estado)
    CHECK(r.err_reloj < 1e-3);
    CHECK(r.err_rms < 5.0);
}
//---------------------------------------------------------------------------
// La ESP32 se reinicia a los 3 s: la Raspberry empieza de cero en el reloj nuevo y 1,5 s despues
// vuelve a tener el blanco centrado (medido: 3,6 px rms, igual que sin reinicio).
static void reinicio_de_la_esp32(void)
{
    const Resultado r = correr(0.020, 7.0, 3.0, 2.0);
    CHECK(r.fallos_qp == 0);
    CHECK(r.err_reloj < 1e-3);
    CHECK(r.err_rms < 5.0);
}
//---------------------------------------------------------------------------
// La latencia tiene que ser un numero entero de ms (la ESP32 trabaja en una grilla de 1 ms).
static void latencia_en_ms_enteros(void)
{
    MpcConfig cm = torreta_config_mpc();
    const ConfigEKF ce = ekf_config_por_defecto();
    const ConfigSeguimiento cs = seguimiento_config_por_defecto();
    cm.latencia = 0.0205;
    CHECK(torreta_iniciar(&rpi, &cm, &ce, &cs) == 0);
    torreta_liberar(&rpi);
    cm.latencia = 0.021;
    CHECK(torreta_iniciar(&rpi, &cm, &ce, &cs) == 1);
    CHECK(rpi.latencia_us == 21000);
    torreta_liberar(&rpi);
}
//---------------------------------------------------------------------------
// Configuracion con los limites reales (esp32/src/parametros.h): un blanco que se va mas alla
// del tope del pan y por debajo del tilt no saca a la torreta de limite -+ MARGEN_LIMITE (lo que la
// ESP32 permite), y el MPC no falla.
static void blanco_fuera_del_recorrido(void)
{
    const MpcConfig cm = torreta_config_mpc();
    CHECK(cm.q_max[0] == Q_MAX_PAN - MARGEN_LIMITE && cm.q_min[1] == Q_MIN_TILT + MARGEN_LIMITE);
    CHECK(cm.u_max == U_MAX && cm.frenado * cm.u_max == A_FIN && cm.qd_max == QD_MAX);
    const double p0[2] = {psi0[0], psi0[1]}, v0[2] = {v_psi[0], v_psi[1]};
    psi0[0] = 1.0; // llega al tope del pan (1,83) en ~2 s y sigue hasta 3,4 rad
    psi0[1] = 0.0;
    v_psi[0] = 0.4;
    v_psi[1] = -0.1; // baja del tope del tilt (-0,31) a los ~3 s
    const Resultado r = correr(0.020, 6.0, -1.0, 99.0);
    CHECK(r.fallos_qp == 0);
    CHECK(r.q_ext[0][1] <= Q_MAX_PAN - MARGEN_LIMITE + 1e-3);
    CHECK(r.q_ext[0][1] > Q_MAX_PAN - MARGEN_LIMITE - 0.02); // llego hasta el tope
    CHECK(r.q_ext[1][0] >= Q_MIN_TILT + MARGEN_LIMITE - 1e-3);
    psi0[0] = p0[0];
    psi0[1] = p0[1];
    v_psi[0] = v0[0];
    v_psi[1] = v0[1];
}
//---------------------------------------------------------------------------
int main(void)
{
    PRUEBA(lazo_completo_centra_el_blanco);
    PRUEBA(reinicio_de_la_esp32);
    PRUEBA(latencia_en_ms_enteros);
    PRUEBA(blanco_fuera_del_recorrido);
    FIN_PRUEBAS();
}
