// Codigo portable del firmware de la ESP32 (esp32/src): ejecutor de planes (plan.h) y
// mensajes por la UART (protocolo.h).
#include <string.h>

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
    for (int k = 0; k < PLAN_N; ++k) {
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
    ej_iniciar(&e, TS, A_FIN);
    CHECK(ej_aceleracion(&e, 0, quieto, 1e-3, u) == EJ_SIN_PLAN && u[0] == 0.0);
    const Plan a = plan(1, 100000, 10.0f);
    CHECK(ej_recibir(&e, &a, 0));
    CHECK(ej_aceleracion(&e, 99000, quieto, 1e-3, u) == EJ_SIN_PLAN && u[0] == 0.0);
    CHECK(ej_aceleracion(&e, 100000, quieto, 1e-3, u) == 0 && u[0] == 10.0 && u[1] == -10.0);
    CHECK(ej_aceleracion(&e, 119000, quieto, 1e-3, u) == 0 && u[0] == 10.0);
    CHECK(ej_aceleracion(&e, 120000, quieto, 1e-3, u) == 0 && u[0] == 11.0);
    CHECK(ej_aceleracion(&e, 100000 + PLAN_N * TS - 1000, quieto, 1e-3, u) == 0 && u[0] == 10.0 + PLAN_N - 1);
}
//---------------------------------------------------------------------------
// Uno que llega tarde entra en el nodo que le toca, no en el 0.
static void tardio_entra_en_su_nodo(void)
{
    Ejecutor e;
    double u[2];
    ej_iniciar(&e, TS, A_FIN);
    const Plan a = plan(1, 0, 10.0f), b = plan(2, 20000, 50.0f);
    ej_recibir(&e, &a, 0);
    CHECK(ej_aceleracion(&e, 30000, quieto, 1e-3, u) == 0 && u[0] == 11.0); // b todavia no llega
    ej_recibir(&e, &b, 55000);
    CHECK(ej_aceleracion(&e, 55000, quieto, 1e-3, u) == 0 && u[0] == 51.0); // (55 - 20) / 20 = 1
    CHECK(e.vigente.id == 2);
}
//---------------------------------------------------------------------------
// Un plan no posterior al vigente, o que empieza demasiado en el futuro, se descarta; los pendientes que quedan atras del nuevo vigente
// se borran (nunca van a valer).
static void viejos_se_descartan(void)
{
    Ejecutor e;
    double u[2];
    ej_iniciar(&e, TS, A_FIN);
    const Plan a = plan(1, 40000, 10.0f), b = plan(2, 60000, 50.0f), c = plan(3, 50000, 90.0f);
    ej_recibir(&e, &a, 0);
    ej_recibir(&e, &b, 0);
    CHECK(ej_aceleracion(&e, 70000, quieto, 1e-3, u) == 0 && u[0] == 50.0); // b, no a
    CHECK(e.n == 0);
    CHECK(ej_recibir(&e, &c, 70000) == 0); // empieza antes que el vigente
    CHECK(ej_recibir(&e, &b, 70000) == 0); // repetido
    const Plan d = plan(4, 70000 + EJ_FUTURO_MAX + 1000, 0.0f); // de otro reloj (reinicio)
    CHECK(ej_recibir(&e, &d, 70000) == 0);
}
//---------------------------------------------------------------------------
// Agotado el plan: cada eje frena con A_FIN hasta v = 0 sin pasarse y queda quieto.
static void fin_de_plan_frena(void)
{
    Ejecutor e;
    double u[2], qd[2] = {1.0, -0.01};
    const double dt = 1e-3;
    ej_iniciar(&e, TS, A_FIN);
    const Plan a = plan(1, 0, 0.0f);
    ej_recibir(&e, &a, 0);
    CHECK(ej_aceleracion(&e, PLAN_N * TS, qd, dt, u) == EJ_FRENANDO);
    CHECK_CERCA(u[0], -A_FIN, 1e-12);
    CHECK_CERCA(u[1], 10.0, 1e-12); // solo lo que anula 0,01 rad/s en un tick
    for (int m = 0; m < 100; ++m) {
        ej_aceleracion(&e, PLAN_N * TS + 1000 * m, qd, dt, u);
        qd[0] += u[0] * dt;
        qd[1] += u[1] * dt;
        if (m == 38)
            CHECK(qd[0] > 0.0); // 1 rad/s a 25 rad/s^2: 40 ms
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
    Estado e = {123456789012LL, 7, EJ_FRENANDO, {0.1f, -0.2f}, {1.5f, -1.5f}, {0.11f, -0.19f}}, f;
    uint8_t flujo[3 * PROTO_MAX + 8], buf[PROTO_MAX];
    int n = 0;
    const uint8_t basura[4] = {0xA5, 0x00, 0xA5, 0xA5};
    memcpy(flujo, basura, 4);
    n += 4;
    int m = proto_plan_codificar(&p, u_max, buf);
    CHECK(m == 5 + PROTO_CARGA_PLAN);
    memcpy(flujo + n, buf, m);
    flujo[n + 10] ^= 0x01; // corrupta: se descarta
    n += m;
    memcpy(flujo + n, buf, m);
    n += m;
    m = proto_estado_codificar(&e, buf);
    CHECK(m == 5 + PROTO_CARGA_ESTADO);
    memcpy(flujo + n, buf, m);
    n += m;

    Lector l;
    proto_iniciar(&l);
    int planes = 0, estados = 0;
    for (int i = 0; i < n; ++i) {
        const int tipo = proto_leer(&l, flujo[i]);
        if (tipo == PROTO_PLAN) {
            proto_plan_de(&l, u_max, &q);
            ++planes;
        } else if (tipo == PROTO_ESTADO) {
            proto_estado_de(&l, &f);
            ++estados;
        }
    }
    CHECK(planes == 1 && estados == 1);
    CHECK(q.id == p.id && q.t_inicio == p.t_inicio);
    CHECK_CERCA(q.U[0][0], u_max, 1e-4);
    for (int k = 1; k < PLAN_N; ++k)
        for (int j = 0; j < 2; ++j)
            CHECK_CERCA(q.U[k][j], p.U[k][j], 0.5 * u_max / 32767.0 + 1e-6);
    CHECK(f.t_estado == e.t_estado && f.id == e.id && f.banderas == e.banderas);
    CHECK(memcmp(f.q, e.q, sizeof(e.q)) == 0 && memcmp(f.qd, e.qd, sizeof(e.qd)) == 0);
    CHECK(memcmp(f.q_enc, e.q_enc, sizeof(e.q_enc)) == 0);
}
//---------------------------------------------------------------------------
int main(void)
{
    PRUEBA(pendiente_espera_su_inicio);
    PRUEBA(tardio_entra_en_su_nodo);
    PRUEBA(viejos_se_descartan);
    PRUEBA(fin_de_plan_frena);
    PRUEBA(protocolo_ida_y_vuelta);
    FIN_PRUEBAS();
}
