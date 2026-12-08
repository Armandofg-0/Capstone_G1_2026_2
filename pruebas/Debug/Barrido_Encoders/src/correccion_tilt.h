// Corrección del encoder (AS5600) del TILT: error periódico en cada vuelta del motor.
// Generado por pruebas/Debug/Barrido_Encoders/generar_correccion.py con
//   20261204_213950_continuo_tilt.csv (tabla) y 20261204_213806_barrido_tilt.csv (validación).
// Con CERO_ENC[1] = 2091. Si se mueve el imán o se cambia CERO_ENC, hay que volver a medir.
//
// ERROR_TILT[k]: error en centésimas de cuenta para raw = k * 64, interpolar linealmente (con vuelta).
//   cuentas = 4096 * vueltas + raw - CERO_ENC - error_tilt(raw)
// Validación (barrido grado a grado): de 122.1 a 4.1 cuentas pico a pico
//   (2.683° -> 0.091° del eje).
// Nodos medidos (M) y rellenados con los armónicos 1-2 (a), que el recorrido del tilt no alcanza:
//   aaaaaaMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMaaaaaaaa
#pragma once
#include <stdint.h>

#define ERROR_TILT_NODOS 64
static const int16_t ERROR_TILT[ERROR_TILT_NODOS] = {
     -2192,  -2482,  -2940,  -3551,  -4289,  -5125,  -5430,  -6320,
     -7477,  -8613,  -9647, -10507, -11148, -11553, -11695, -11577,
    -11248, -10711, -10001,  -9148,  -8179,  -7149,  -6070,  -4996,
     -3935,  -2921,  -2007,  -1218,   -552,    -60,    227,    336,
       213,   -104,   -613,  -1294,  -2119,  -3055,  -4078,  -5128,
     -6186,  -7194,  -8112,  -8910,  -9563, -10079, -10421, -10613,
    -10643, -10529, -10264,  -9855,  -9327,  -8721,  -8017,  -7433,
     -5820,  -4945,  -4136,  -3427,  -2846,  -2418,  -2161,  -2084,
};

// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Error (cuentas del motor) para una lectura cruda 0-4095, interpolando la tabla ERROR_TILT:
static inline float error_tilt(int raw)
{
    const int paso = 4096 / ERROR_TILT_NODOS; // cuentas entre dos nodos de la tabla

    // 1. Nodo de la tabla justo antes de raw (k) y fracción del tramo ya recorrida (a, de 0 a 1):
    const int k = raw / paso;
    const float a = (float)(raw - k * paso) / paso;

    // 2. Nodos que encierran a raw (después del último se vuelve al primero: el error es periódico):
    const int16_t e0 = ERROR_TILT[k % ERROR_TILT_NODOS];
    const int16_t e1 = ERROR_TILT[(k + 1) % ERROR_TILT_NODOS];

    // 3. Interpolación lineal entre ambos y paso de centésimas a cuentas:
    return 0.01f * (e0 + a * (e1 - e0));
}
