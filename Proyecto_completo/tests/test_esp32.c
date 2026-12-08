// Codigo portable del firmware de la ESP32 (esp32/src): ejecutor de planes (plan.h), mensajes
// por la UART (protocolo.h) y generador de pasos (pasos.h).
#include <stdlib.h>
#include <string.h>

#include "pasos.h"
#include "plan.h"
#include "prueba.h"
#include "protocolo.h"

#define TS 20000 // us
#define A_FIN 25.0

// Plan con id y t_inicio dados y U[k] = (base + k, -(base + k)), para reconocer el nodo aplicado.
static Plan plan(uint16_t id, int64_t t_inicio, float base)
{
    Plan p;
    p.id = id;
    p.t_inicio = t_inicio;
    for (int k = 0; k < HORIZONTE_MPC; ++k) {
        p.U[k][0] = base + k;
        p.U[k][1] = -(base + k);
    }
    return p;
}

static const double quieto[2] = {0.0, 0.0};
//---------------------------------------------------------------------------
// Un plan que llega antes de su t_inicio espera; despues se recorren sus nodos cada Ts.
static void pendiente_espera_su_inicio(void)
{
    Ejecutor e;
    double u[2];
    ejecutor_iniciar(&e, TS, A_FIN);
    CHECK(ejecutor_aceleracion(&e, 0, quieto, 1e-3, u) == FLAG_SIN_PLAN && u[0] == 0.0);
    const Plan a = plan(1, 100000, 10.0f);
    CHECK(ejecutor_recibir(&e, &a, 0));
    CHECK(ejecutor_aceleracion(&e, 99000, quieto, 1e-3, u) == FLAG_SIN_PLAN && u[0] == 0.0);
    CHECK(ejecutor_aceleracion(&e, 100000, quieto, 1e-3, u) == 0 && u[0] == 10.0 && u[1] == -10.0);
    CHECK(ejecutor_aceleracion(&e, 119000, quieto, 1e-3, u) == 0 && u[0] == 10.0);
    CHECK(ejecutor_aceleracion(&e, 120000, quieto, 1e-3, u) == 0 && u[0] == 11.0);
    CHECK(ejecutor_aceleracion(&e, 100000 + HORIZONTE_MPC * TS - 1000, quieto, 1e-3, u) == 0 && u[0] == 10.0 + HORIZONTE_MPC - 1);
}
//---------------------------------------------------------------------------
// Uno que llega tarde entra en el nodo que le toca, no en el 0.
static void tardio_entra_en_su_nodo(void)
{
    Ejecutor e;
    double u[2];
    ejecutor_iniciar(&e, TS, A_FIN);
    const Plan a = plan(1, 0, 10.0f), b = plan(2, 20000, 50.0f);
    ejecutor_recibir(&e, &a, 0);
    CHECK(ejecutor_aceleracion(&e, 30000, quieto, 1e-3, u) == 0 && u[0] == 11.0); // b todavia no llega
    ejecutor_recibir(&e, &b, 55000);
    CHECK(ejecutor_aceleracion(&e, 55000, quieto, 1e-3, u) == 0 && u[0] == 51.0); // (55 - 20) / 20 = 1
    CHECK(e.plan_actual.id == 2);
}
//---------------------------------------------------------------------------
// Un plan no posterior al vigente, o que empieza demasiado en el futuro, se descarta; los pendientes que quedan atras del nuevo vigente
// se borran (nunca van a valer).
static void viejos_se_descartan(void)
{
    Ejecutor e;
    double u[2];
    ejecutor_iniciar(&e, TS, A_FIN);
    const Plan a = plan(1, 40000, 10.0f), b = plan(2, 60000, 50.0f), c = plan(3, 50000, 90.0f);
    ejecutor_recibir(&e, &a, 0);
    ejecutor_recibir(&e, &b, 0);
    CHECK(ejecutor_aceleracion(&e, 70000, quieto, 1e-3, u) == 0 && u[0] == 50.0); // b, no a
    CHECK(e.n_pendientes == 0);
    CHECK(ejecutor_recibir(&e, &c, 70000) == 0); // empieza antes que el vigente
    CHECK(ejecutor_recibir(&e, &b, 70000) == 0); // repetido
    const Plan d = plan(4, 70000 + MAX_FUTURO_US + 1000, 0.0f); // de otro reloj (reinicio)
    CHECK(ejecutor_recibir(&e, &d, 70000) == 0);
}
//---------------------------------------------------------------------------
// Agotado el plan: cada eje frena con A_FIN hasta v = 0 sin pasarse y queda quieto.
static void fin_de_plan_frena(void)
{
    Ejecutor e;
    double u[2], qd[2] = {1.0, -0.01};
    const double dt = 1e-3;
    ejecutor_iniciar(&e, TS, A_FIN);
    const Plan a = plan(1, 0, 0.0f);
    ejecutor_recibir(&e, &a, 0);
    CHECK(ejecutor_aceleracion(&e, HORIZONTE_MPC * TS, qd, dt, u) == FLAG_FRENANDO);
    CHECK_CERCA(u[0], -A_FIN, 1e-12);
    CHECK_CERCA(u[1], 10.0, 1e-12); // solo lo que anula 0,01 rad/s en un tick
    for (int m = 0; m < 100; ++m) {
        ejecutor_aceleracion(&e, HORIZONTE_MPC * TS + 1000 * m, qd, dt, u);
        qd[0] += u[0] * dt;
        qd[1] += u[1] * dt;
        if (m == 38)
            CHECK(qd[0] > 0.0); // 1 rad/s a 25 rad/s^2 40 ms
    }
    CHECK(fabs(qd[0]) < 1e-12 && fabs(qd[1]) < 1e-12);
}
//---------------------------------------------------------------------------
// Ida y vuelta de los dos mensajes, con basura y una trama corrupta en el flujo.
static void protocolo_ida_y_vuelta(void)
{
    const double u_max = 100.0;
    Plan p = plan(65000, 5000000000000LL, -3.0f), q; // t_inicio de mas de 32 bits
    p.U[0][0] = 250.0f; // se satura a u_max
    Estado e = {123456789012LL, 7, FLAG_FRENANDO, {0.1f, -0.2f}, {1.5f, -1.5f}, {0.11f, -0.19f}}, f;
    uint8_t flujo[3 * PROTOCOLO_LARGO_MAX + 8], buf[PROTOCOLO_LARGO_MAX];
    int n = 0;
    const uint8_t basura[4] = {0xA5, 0x00, 0xA5, 0xA5};
    memcpy(flujo, basura, 4);
    n += 4;
    int m = protocolo_codificar_plan(&p, u_max, buf);
    CHECK(m == 5 + PROTOCOLO_DATOS_PLAN);
    memcpy(flujo + n, buf, m);
    flujo[n + 10] ^= 0x01; // corrupta: se descarta
    n += m;
    memcpy(flujo + n, buf, m);
    n += m;
    m = protocolo_codificar_estado(&e, buf);
    CHECK(m == 5 + PROTOCOLO_DATOS_ESTADO);
    memcpy(flujo + n, buf, m);
    n += m;

    Lector l;
    protocolo_iniciar(&l);
    int planes = 0, estados = 0;
    for (int i = 0; i < n; ++i) {
        const int tipo = protocolo_leer(&l, flujo[i]);
        if (tipo == PROTOCOLO_PLAN) {
            protocolo_decodificar_plan(&l, u_max, &q);
            ++planes;
        } else if (tipo == PROTOCOLO_ESTADO) {
            protocolo_decodificar_estado(&l, &f);
            ++estados;
        }
    }
    CHECK(planes == 1 && estados == 1);
    CHECK(q.id == p.id && q.t_inicio == p.t_inicio);
    CHECK_CERCA(q.U[0][0], u_max, 1e-4);
    for (int k = 1; k < HORIZONTE_MPC; ++k)
        for (int j = 0; j < 2; ++j)
            CHECK_CERCA(q.U[k][j], p.U[k][j], 0.5 * u_max / 32767.0 + 1e-6);
    CHECK(f.t_estado == e.t_estado && f.id == e.id && f.flags == e.flags);
    CHECK(memcmp(f.q, e.q, sizeof(e.q)) == 0 && memcmp(f.qd, e.qd, sizeof(e.qd)) == 0);
    CHECK(memcmp(f.q_enc, e.q_enc, sizeof(e.q_enc)) == 0);
}
//---------------------------------------------------------------------------
//---------------------------------------------------------------------------
// Generador de pasos (pasos.h), con la misma logica de pines que la ISR de main.cpp: un paso
// ocupa dos ticks (STEP alto y bajo) y un cambio de sentido uno mas (DIR).
#define TICKS 50 // ticks por ms (tick de 20 us)
#define MAX_PASOS 20000

typedef struct {
    Pasos p;
    int step_alto, dir; // dir: ultimo sentido puesto en DIR (0 al inicio)
    long tick;          // ticks simulados
    int n;              // pasos dados
    long t[MAX_PASOS];  // tick de cada paso
    int s[MAX_PASOS];   // sentido de cada paso
} Sim;

static void sim_iniciar(Sim *m, int32_t pos)
{
    memset(m, 0, sizeof *m);
    pasos_iniciar(&m->p, pos, 0.25);
}

// Un ms: el lazo pide x_fin (si pedir) y la ISR corre sus TICKS ticks; el borde es el primero.
static void sim_ms(Sim *m, int pedir, double x_fin)
{
    if (pedir) pasos_pedir(&m->p, x_fin);
    for (int k = 0; k < TICKS; ++k, ++m->tick) {
        const int bajar = m->step_alto;
        m->step_alto = 0;
        if (k == 0) pasos_tramo(&m->p, TICKS);
        const int s = pasos_tick(&m->p);
        if (bajar || s == 0) continue;
        if (m->dir != s) {
            m->dir = s;
            continue;
        }
        m->step_alto = 1;
        pasos_dado(&m->p, s);
        if (m->n < MAX_PASOS) {
            m->t[m->n] = m->tick;
            m->s[m->n] = s;
            m->n++;
        }
    }
}

// A velocidad constante, los pasos salen espaciados de forma pareja (a lo mas un tick de
// diferencia entre intervalos) y sin ir y volver. Velocidades en micropasos/ms: 2.04 es el tilt
// a QD_MAX; 0.03, uno lento.
static void velocidad_constante_pasos_parejos(void)
{
    static Sim m;
    const double v[] = {2.04, 1.0, 0.37, 0.03};
    for (int j = 0; j < 4; ++j) {
        sim_iniciar(&m, 0);
        for (int k = 0; k < 400; ++k) sim_ms(&m, 1, v[j] * (k + 1));
        long d_min = 1000000, d_max = 0;
        int vueltas = 0;
        for (int n = 3; n < m.n; ++n) { // desde el 3ro: el primero espera el cambio de DIR
            const long d = m.t[n] - m.t[n - 1];
            if (d < d_min) d_min = d;
            if (d > d_max) d_max = d;
            if (m.s[n] != 1) vueltas++;
        }
        CHECK(m.n > 0.9 * v[j] * 400);
        CHECK(d_max - d_min <= 1);
        CHECK(vueltas == 0);
        CHECK_CERCA(TICKS / v[j], (double)(m.t[m.n - 1] - m.t[2]) / (m.n - 3), 0.02 * TICKS / v[j]);
    }
}

// La rafaga de antes: avanzar 2 micropasos en un ms ya no los da seguidos al inicio del ms.
static void tramo_reparte_los_pasos(void)
{
    static Sim m;
    sim_iniciar(&m, 0);
    sim_ms(&m, 1, 0.0);
    sim_ms(&m, 1, 0.0);
    sim_ms(&m, 1, 2.0);     // se toma en el borde del ms siguiente
    sim_ms(&m, 1, 2.0);
    sim_ms(&m, 1, 2.0);
    CHECK(m.n == 2);
    CHECK(m.p.pos == 2);
    CHECK(m.t[1] - m.t[0] >= TICKS / 2 - 1); // separados medio ms, no 2 ticks
}

// Llega exacto al pedido (redondeado) y se queda ahi, tambien con pedidos negativos.
static void llega_al_pedido(void)
{
    static Sim m;
    const double fin[] = {37.4, -12.6, 0.49, -0.51};
    for (int j = 0; j < 4; ++j) {
        sim_iniciar(&m, 5);
        for (int k = 0; k < 100; ++k) sim_ms(&m, 1, 5 + (fin[j] - 5) * (k < 50 ? (k + 1) / 50.0 : 1.0));
        const int n = m.n;
        for (int k = 0; k < 50; ++k) sim_ms(&m, 1, fin[j]);
        CHECK(m.p.pos == (int32_t)lround(fin[j]));
        CHECK(m.n == n); // ya quieto: sin pasos de mas
    }
}

// Quieto con ruido de +-0.2 micropasos (menos que 2 * hist pico a pico) alrededor del limite
// entre dos micropasos: la histeresis evita que vibre de ida y vuelta (sin ella daria cientos de
// pasos).
static void quieto_no_vibra(void)
{
    static Sim m;
    sim_iniciar(&m, 0);
    srand(1);
    for (int k = 0; k < 1000; ++k) sim_ms(&m, 1, 0.5 + 0.4 * ((double)rand() / RAND_MAX - 0.5));
    CHECK(m.n <= 2);
}

// Ida y vuelta: sigue al pedido en los dos sentidos, con un solo cambio de DIR en la vuelta.
static void ida_y_vuelta(void)
{
    static Sim m;
    sim_iniciar(&m, 0);
    for (int k = 0; k < 200; ++k) sim_ms(&m, 1, 20.0 * sin(M_PI * (k + 1) / 200.0));
    int cambios = 0;
    for (int n = 1; n < m.n; ++n) cambios += m.s[n] != m.s[n - 1];
    CHECK(cambios == 1);
    CHECK(m.p.pos == 0);
    CHECK(m.n == 40);
}

// Si el lazo deja de pedir, la referencia sigue a la misma velocidad PASOS_TRAMOS_SIN_LAZO ms y
// luego se detiene; con el siguiente pedido retoma.
static void sin_lazo_se_detiene(void)
{
    static Sim m;
    sim_iniciar(&m, 0);
    for (int k = 0; k < 100; ++k) sim_ms(&m, 1, 1.0 * (k + 1));
    const int32_t pos = m.p.pos;
    for (int k = 0; k < 20; ++k) sim_ms(&m, 0, 0.0);
    CHECK(m.p.pos >= pos + PASOS_TRAMOS_SIN_LAZO - 1 && m.p.pos <= pos + PASOS_TRAMOS_SIN_LAZO + 1);
    const int n = m.n;
    for (int k = 0; k < 20; ++k) sim_ms(&m, 0, 0.0);
    CHECK(m.n == n);
    sim_ms(&m, 1, 130.0);
    sim_ms(&m, 1, 130.0);
    CHECK(m.p.pos == 130);
}

int main(void)
{
    PRUEBA(pendiente_espera_su_inicio);
    PRUEBA(tardio_entra_en_su_nodo);
    PRUEBA(viejos_se_descartan);
    PRUEBA(fin_de_plan_frena);
    PRUEBA(protocolo_ida_y_vuelta);
    PRUEBA(velocidad_constante_pasos_parejos);
    PRUEBA(tramo_reparte_los_pasos);
    PRUEBA(llega_al_pedido);
    PRUEBA(quieto_no_vibra);
    PRUEBA(ida_y_vuelta);
    PRUEBA(sin_lazo_se_detiene);
    FIN_PRUEBAS();
}
