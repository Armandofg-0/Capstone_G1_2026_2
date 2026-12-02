// Ejecutor de planes de aceleración (ver plan.h).
//
// Recibe los planes del MPC (ej_recibir) y en cada tick de 1 ms decide qué aceleración aplicar
// (ej_aceleracion). Es la regla que el MPC de la Raspberry modela al adelantar x0: si se cambia
// algo acá, hay que cambiarlo también en pi/3_control/mpc.c.
// Tiempos en us del reloj de la ESP32.
#include "plan.h"

// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Deja el ejecutor vacío, sin planes (hasta el primero, u = 0):
void ej_iniciar(Ejecutor *e, int64_t Ts_us, double a_fin)
{
    e->Ts = Ts_us; // separación entre nodos del plan (us)
    e->a_fin = a_fin; // aceleración de frenado al agotarse el plan (rad/s^2)
    e->n = 0; // ningún plan pendiente
    e->hay_vigente = 0; // ningún plan en ejecución
}
// -------------------------------------------------------------
// Un plan que llegó por la UART en el instante ahora (us).
// Lo guarda entre los pendientes hasta su t_inicio. Devuelve 0 si se descarta.
int ej_recibir(Ejecutor *e, const Plan *p, int64_t ahora)
{
    // Descartes:
    if (e->hay_vigente && p->t_inicio <= e->vigente.t_inicio)
        return 0; // viejo o repetido: empieza antes que el vigente, nunca va a valer
    if (p->t_inicio > ahora + EJ_FUTURO_MAX)
        return 0; // demasiado en el futuro: es de otro reloj (antes de un reinicio de la ESP32)

    // Reenvío del mismo ciclo (mismo t_inicio): reemplaza al que ya estaba.
    for (int i = 0; i < e->n; ++i)
        if (e->pendientes[i].t_inicio == p->t_inicio) {
            e->pendientes[i] = *p;
            return 1;
        }

    // Hay lugar: se agrega al final.
    if (e->n < PLAN_PENDIENTES) {
        e->pendientes[e->n++] = *p;
        return 1;
    }

    // Lleno (no debería pasar): se pierde el de menor t_inicio, el primero que quedaría obsoleto.
    int v = 0; // índice del pendiente de menor t_inicio
    for (int i = 1; i < e->n; ++i)
        if (e->pendientes[i].t_inicio < e->pendientes[v].t_inicio)
            v = i;
    if (p->t_inicio < e->pendientes[v].t_inicio)
        return 0; // el nuevo es todavía más viejo: se descarta él
    e->pendientes[v] = *p; // si no, ocupa el lugar del más viejo
    return 1;
}
// -------------------------------------------------------------
// Aceleración u (rad/s^2) de cada eje para el tick en ahora (us).
// qd = velocidad comandada de cada eje (rad/s) y dt = duración del tick (s): solo para el frenado.
// Devuelve las banderas EJ_* (0 si se ejecuta un nodo del plan vigente).
int ej_aceleracion(Ejecutor *e, int64_t ahora, const double qd[2], double dt, double u[2])
{
    // 1. Busca el pendiente de mayor t_inicio que ya empezó (t_inicio <= ahora):
    int m = -1; // índice del elegido (-1 = ninguno empezó todavía)
    for (int i = 0; i < e->n; ++i)
        if (e->pendientes[i].t_inicio <= ahora && (m < 0 || e->pendientes[i].t_inicio > e->pendientes[m].t_inicio))
            m = i;

    // 2. Si hay uno, pasa a vigente y se borran los pendientes anteriores a él (ya no valen):
    if (m >= 0) {
        e->vigente = e->pendientes[m];
        e->hay_vigente = 1;
        int k = 0; // pendientes que quedan (compactados al principio del arreglo)
        for (int i = 0; i < e->n; ++i)
            if (e->pendientes[i].t_inicio > e->vigente.t_inicio)
                e->pendientes[k++] = e->pendientes[i];
        e->n = k;
    }

    // Antes del primer plan: quieto.
    if (!e->hay_vigente) {
        u[0] = u[1] = 0.0;
        return EJ_SIN_PLAN;
    }

    // 3. Nodo del plan vigente que corresponde a este instante.
    // Si el plan llegó tarde, entra directamente en el nodo que le toca (no en k = 0).
    const int64_t k = (ahora - e->vigente.t_inicio) / e->Ts;
    if (k < PLAN_N) {
        u[0] = e->vigente.U[k][0]; // pan
        u[1] = e->vigente.U[k][1]; // tilt
        return 0;
    }

    // 4. Plan agotado (sin otro): cada eje frena con a_fin hasta v = 0 y queda quieto.
    for (int j = 0; j < 2; ++j) {
        const double a = -qd[j] / dt; // aceleración que deja la velocidad en 0 en este tick
        u[j] = a > e->a_fin ? e->a_fin : (a < -e->a_fin ? -e->a_fin : a); // limitada a ±a_fin (el último tick no se pasa de 0)
    }
    return EJ_FRENANDO;
}
