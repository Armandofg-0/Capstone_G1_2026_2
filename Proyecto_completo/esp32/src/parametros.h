// Parametros de la torreta que comparten la ESP32 (config.h) y la Raspberry (torreta_config_mpc en
// pi/4_torreta/torreta.c, que arma con ellos la configuracion del MPC). Estan en un solo lugar para
// que los dos lados no puedan quedar distintos. Solo macros: lo incluyen C y C++.
#ifndef PARAMETROS_H
#define PARAMETROS_H

// Limites de recorrido (rad). La ESP32 frena para no pasar de limite - MARGEN_LIMITE (se queda
// ahi y vuelve cuando el plan lo pide); el MPC usa el mismo recorrido, limite - MARGEN_LIMITE.
#define Q_MIN_PAN (-1.7257)
#define Q_MAX_PAN (1.8791)
#define Q_MIN_TILT (-0.3612)
#define Q_MAX_TILT (0.7567)
#define MARGEN_LIMITE 0.05

#define QD_MAX 2.0           // tope de velocidad por eje (rad/s): cfg.qd_max del MPC
#define U_MAX 100.0          // tope de aceleracion (rad/s^2): cfg.u_max y escala de la trama del plan
#define FRENADO 0.25         // fraccion de U_MAX del frenado de fin de plan: cfg.frenado
#define A_FIN (FRENADO * U_MAX)
#define TS_PLAN_US 20000     // separacion de los nodos del plan (us): cfg.Ts (50 fps)
#define BAUDIOS 921600

#endif /* PARAMETROS_H */
