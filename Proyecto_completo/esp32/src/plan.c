// Ejecutor de planes de aceleración (ver plan.h).
//
// Recibe los planes del MPC (ejecutor_recibir) y en cada tick de 1 ms decide qué aceleración aplicar
// (ejecutor_aceleracion). Es la regla que el MPC de la Raspberry modela al adelantar x0: si se cambia
// algo acá, hay que cambiarlo también en pi/3_control/mpc.c.
// Tiempos en us del reloj de la ESP32.
#include "plan.h"

// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Deja el ejecutor vacío, sin planes (hasta el primero, u = 0):
void ejecutor_iniciar(Ejecutor *e, int64_t Ts_us, double aceleracion_final)
{
    e -> Ts = Ts_us; // Separación entre los "nodos" del plan (us)
    e -> aceleracion_final = aceleracion_final; // aceleración de frenado al acabarse el plan
    e -> n_pendientes = 0; // ningún plan pendiente
    e -> hay_plan_actual = 0; // no hay plan actual hasta que llegue el primero
}
// -------------------------------------------------------------
// Función encargada de la recepción de planes. Devuelve 0 si se descarta el plan (viejo o demasiado en el futuro), 1 si se acepta.
int ejecutor_recibir(Ejecutor *e, const Plan *p, int64_t ahora)
{   
    // Descartes:
    // Si ya hay un plan actual, descarta los que llegan con t_inicio <= al del plan actual (viejos o repetidos).
    if (e->hay_plan_actual && p->t_inicio <= e->plan_actual.t_inicio)
        return 0;
    // Si el plan llega demasiado en el futuro, se descarta.
    if (p->t_inicio > ahora + MAX_FUTURO_US)
        return 0;
    
    // Reemplaza al plan que ya estaba en el mismo instante (si lo hay).
    for (int i = 0; i < e -> n_pendientes; i++){
        if (e-> pendientes[i].t_inicio == p->t_inicio){
            e->pendientes[i] = *p; // Reemplaza al plan que ya estaba en el mismo instante.
            return 1;
        }
    }

    // Si hay lugar en el buffer, agrega el plan al final.
    if (e->n_pendientes < TAMANO_BUFFER){
        e->pendientes[e->n_pendientes++] = *p; // Agrega el plan al final del buffer.
        return 1;
    }

    // Si el buffer está lleno, se reemplaza al plan pendiente de menor t_inicio (el más viejo) si el nuevo es más reciente:
    int j = 0; // índice del plan pendiente de menor t_inicio
    // Encuentra el índice del plan pendiente de menor t_inicio
    for (int i = 1; i < e->n_pendientes; ++i)
        if (e->pendientes[i].t_inicio < e->pendientes[j].t_inicio)
            j = i;
    // Si el nuevo plan es más viejo que el más viejo de los pendientes, se descarta.
    if (p->t_inicio < e->pendientes[j].t_inicio)
        return 0;
    e -> pendientes[j] = *p; // Reemplaza al plan pendiente de menor t_inicio.
    return 1;
}
// -------------------------------------------------------------
// Función encargada de decidir qué aceleración aplicar en cada tick. Devuelve FLAG_SIN_PLAN si no hay plan, FLAG_FRENANDO si el plan se acabó y se está frenando, 0 si hay plan vigente.
// Además, gestiona el orden de las aceleraciones a ejecutar según el tiempo actual y el plan vigente.
int ejecutor_aceleracion(Ejecutor *e, int64_t ahora, const double qd[2], double dt, double u[2])
{
    // 1. Se busca el plan pendiente de mayor t_inicio (el más reciente)que ya empezó (t_inicio <= ahora):
    int j = -1; // índice del plan vigente (-1 = ninguno empezó todavía)
    // i es el índice del candidato a plan vigente: 
    for (int i = 0; i<e->n_pendientes; ++i){
        // Si el plan pendiente "i" ya empezó (t_inicio <= ahora) y es más reciente que el más vigente actual (j), "i" reemplaza a "j":
        if (e->pendientes[i].t_inicio <= ahora && (j<0 || e->pendientes[i].t_inicio > e->pendientes[j].t_inicio))
            j=i;
    }

    // 2. Si hay uno, pasa a plan actual y se borran los pendientes anteriores a él (ya no valen):
    if (j >= 0){
        e -> plan_actual = e->pendientes[j]; // pasa a plan actual
        e -> hay_plan_actual = 1;
        int m = 0; // índice de los pendientes que quedan 
        // Se recorre el buffer de pendientes y se copian al principio los que tienen t_inicio > al del plan actual (los que quedan):
        for (int i = 0; i<e->n_pendientes; ++i){
            // solo los que tienen t_inicio > al plan actual:
            if (e->pendientes[i].t_inicio > e->plan_actual.t_inicio){
                e->pendientes[m++] = e->pendientes[i]; // se copian al principio del buffer
            }
        }
        e->n_pendientes = m; // se actualiza el número de pendientes que quedan
    }

    // 3. Antes del primer plan: quieto.
    if (!(e->hay_plan_actual)){
        u[0] = u[1] = 0.0;
        return FLAG_SIN_PLAN;
    }

    // 4. Nodo (0, 1,... 9) del plan actual que corresponde a este instante.
    const int64_t k = (ahora - e->plan_actual.t_inicio) / e->Ts;
    if (k  < HORIZONTE_MPC){
        u[0] = e->plan_actual.U[k][0]; // pan
        u[1] = e->plan_actual.U[k][1]; // tilt
        return 0;
    }

    // 5. Plan agotado (sin otro): cada eje frena con a_fin hasta v = 0 y queda quieto.
    for (int eje = 0; eje < 2; ++eje){
        const double acel = -qd[eje]/dt; // aceleración que deja la velocidad en 0 en este tick
        u[eje] = acel > e->aceleracion_final ? e->aceleracion_final : (acel < -e->aceleracion_final ? -e->aceleracion_final : acel); // limitada a +-a_fin (el último tick no se pasa de 0)
    }
    return FLAG_FRENANDO; // Si no se salió antes de la función 
}
