// plan.h: básicamente es un buffer de planes con timestamps, que mantiene 
// sincronizados al mpc con la acción de la ESP32. 

// Ideas clave: Un plan es un horizonte completo del MPC (N nodos, Ts entre nodos).
// Cada plan tiene un t_inicio (us que sale del clock de la ESP32) y un id (para que el MPC sepa cual es el vigente).
// Ej: plan #1: t_inicio = 1000000, Ts = 20000, N = 10, U[0] = {1, 2}, U[1] = {3, 4}, ... U[9] = {5, 6}

#ifndef PLAN_H
#define PLAN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {

#endif

// --------------------------------------------------------------
// Tamaños y límites:
#define HORIZONTE_MPC 10 
#define TAMANO_BUFFER 16
#define MAX_FUTURO_US 400000 // un plan válido empieza a lo más 0.4 s (2 horizontes) después de llegar
// --------------------------------------------------------------
// Estructura de un plan del MPC:
typedef struct {
    uint16_t id;
    int64_t t_inicio;
    float U[HORIZONTE_MPC][2];
} Plan;
// --------------------------------------------------------------
// Estructura del ejecutor (quien recibe los planes y los ejecuta):
typedef struct {
    int64_t Ts; 
    double aceleracion_final;
    Plan pendientes[TAMANO_BUFFER];
    int n_pendientes;
    Plan plan_actual;
    int hay_plan_actual; // flag: 0 hasta que empieza el primer plan
} Ejecutor;
// Flags que devuelve el ejecutor:
#define FLAG_SIN_PLAN 0x01 // todavía no hay ningún plan en ejecución
#define FLAG_FRENANDO 0X02 // el plan actual se acabó: empieza el frenado
//========================================================================
// Funciones del ejecutor:
// Inicializa el ejecutor, dejándolo vacío, sin planes (hasta el primero, u = 0):
void ejecutor_iniciar(Ejecutor *e, int64_t Ts_us, double aceleracion_final);

// Recibe un plan que llegó por UART en el instante "ahora" (us). Devuelve 0 si se descarta.
int ejecutor_recibir(Ejecutor *e, const Plan *p, int64_t ahora);

// Devuelve la aceleración u para el tick en "ahora" (us), con dt (s) y la velocidad comandada qd de cada eje.
int ejecutor_aceleracion(Ejecutor *e, int64_t ahora, const double qd[2], double dt, double u[2]);

#ifdef __cplusplus
}
#endif

#endif /* PLAN_H */