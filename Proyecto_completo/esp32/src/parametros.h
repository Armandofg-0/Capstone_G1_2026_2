// parametros.h: parámetros de la torreta que comparten la ESP32 (config.h) y la Raspberry
// (torreta_config_mpc en pi/4_torreta/torreta.c, que arma con ellos la configuración del MPC).

// Ideas clave: están en un solo lugar para que los dos lados no puedan quedar distintos.
// Solo macros: lo incluyen C y C++.

#ifndef PARAMETROS_H
#define PARAMETROS_H

// --------------------------------------------------------------
// Límites de recorrido (rad):
// La ESP32 frena para no pasar de limite - MARGEN_LIMITE (se queda ahí y vuelve cuando el plan lo
// pide). El MPC usa el mismo recorrido: limite - MARGEN_LIMITE.
#define Q_MIN_PAN (-1.5892) // topes medidos el 2026-12-07 con CERO_ENC 2198 (0 = frente) y RELACION
#define Q_MAX_PAN (1.5727)  // 4,0: -1,0117 y +1,0012 vueltas del motor (~ +-90 grados)
#define Q_MIN_TILT (-0.7887) // topes medidos el 2026-12-07 con CERO_ENC 3609 (0 = horizontal):
#define Q_MAX_TILT (0.9044)  // 0,8623 vueltas del motor entre topes = 97 grados con RELACION 3,2
#define MARGEN_LIMITE 0.05
// --------------------------------------------------------------
// Velocidad y aceleración por eje:
#define QD_MAX 2.0           // tope de velocidad (rad/s): cfg.qd_max del MPC
#define U_MAX 100.0          // tope de aceleración (rad/s^2): cfg.u_max y escala de la trama del plan
#define FRENADO 0.25         // fracción de U_MAX del frenado de fin de plan: cfg.frenado
#define A_FIN (FRENADO * U_MAX) // aceleración de frenado cuando se acaba el plan (rad/s^2)
// --------------------------------------------------------------
// Plan y comunicación:
#define TS_PLAN_US 20000     // separación de los nodos del plan (us): cfg.Ts (50 fps)
#define BAUDIOS 921600       // UART entre la ESP32 y la Raspberry

#endif /* PARAMETROS_H */
