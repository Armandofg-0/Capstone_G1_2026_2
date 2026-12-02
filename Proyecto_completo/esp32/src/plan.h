// Ejecutor de planes de aceleracion de la ESP32: decide que aceleracion aplicar en cada tick.
// Es la regla del contrato de pi/3_control/mpc.h (docs/LATENCIA_VARIABLE.md 3.1.4); el MPC la modela al adelantar
// x0, asi que cualquier cambio aca tiene que hacerse tambien alla.
//  - Un plan recibido espera hasta su t_inicio. Entre los que ya empezaron, vale el de mayor
//    t_inicio; los pendientes mas viejos que el vigente ya no se ejecutan nunca.
//  - Uno que llega tarde entra en el nodo que le toca, k = (ahora - t_inicio) / Ts, no en k = 0.
//  - Uno con t_inicio no posterior al del vigente se descarta al recibirlo, y tambien uno que
//    empieza a mas de EJ_FUTURO_MAX (calculado con el reloj de antes de un reinicio de la ESP32:
//    esperaria segundos y despues bloquearia a los planes nuevos).
//  - Agotado el vigente (k >= PLAN_N) sin otro: cada eje frena con a_fin hasta v = 0 y queda quieto.
//  - Antes del primer plan: u = 0.
// C portable, sin memoria dinamica: lo compilan la ESP32 y las pruebas del PC. Tiempos en us del
// reloj de la ESP32 (esp_timer_get_time).
#ifndef PLAN_H
#define PLAN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// --------------------------------------------------------------
// Tamaños y topes:
#define PLAN_N 10          // nodos del plan: debe ser MPC_HORIZONTE
#define PLAN_PENDIENTES 16 // planes en espera: con L = 0,2 s y 50 fps hay hasta 10 en camino
#define EJ_FUTURO_MAX 500000 // us: un plan valido empieza a lo mas L (<= 0,2 s) despues de llegar
// --------------------------------------------------------------
// Un plan del MPC (lo que viaja en la trama PROTO_PLAN):
typedef struct {
    uint16_t id;           // numero del plan (la ESP32 lo devuelve en el estado)
    int64_t t_inicio;      // us, reloj de la ESP32: cuando empieza a valer
    float U[PLAN_N][2];    // aceleraciones (rad/s^2) en [t_inicio + k Ts, t_inicio + (k+1) Ts); [k][0] pan, [k][1] tilt
} Plan;
// --------------------------------------------------------------
// Estado del ejecutor (sin memoria dinamica):
typedef struct {
    int64_t Ts;            // us entre nodos (periodo del lazo de la Raspberry)
    double a_fin;          // frenado de fin de plan (rad/s^2): el cfg.frenado * u_max del MPC
    Plan pendientes[PLAN_PENDIENTES]; // recibidos que todavia no empezaron
    int n;                 // cuantos pendientes hay
    Plan vigente;          // el que se esta ejecutando
    int hay_vigente;       // 0 hasta que empieza el primer plan
} Ejecutor;
// --------------------------------------------------------------
// Banderas que devuelve ej_aceleracion (y que viajan en el estado).
#define EJ_SIN_PLAN 0x01   // todavia no empezo ningun plan
#define EJ_FRENANDO 0x02   // el vigente se agoto: frenado de fin de plan
// ==========================================================================================
// Funciones:
// Deja el ejecutor vacio: Ts_us = separacion de los nodos (us), a_fin = frenado de fin de plan.
void ej_iniciar(Ejecutor *e, int64_t Ts_us, double a_fin);

// Un plan que llego por la UART en ahora (us). Devuelve 0 si se descarta.
int ej_recibir(Ejecutor *e, const Plan *p, int64_t ahora);

// Aceleracion u para el tick en ahora (us), con dt (s) y la velocidad comandada qd de cada eje.
// Devuelve las banderas EJ_*.
int ej_aceleracion(Ejecutor *e, int64_t ahora, const double qd[2], double dt, double u[2]);

#ifdef __cplusplus
}
#endif

#endif /* PLAN_H */
