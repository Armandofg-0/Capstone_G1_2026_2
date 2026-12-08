// Corrección del encoder (AS5600) del TILT.
//
// Problema: el AS5600 mide el ángulo del imán. Si el imán está descentrado o inclinado respecto del
// chip, el ángulo leído sale deformado. Esa deformación depende solo de en qué punto de la vuelta del
// motor está el imán (la lectura cruda raw, 0-4095), así que se repite igual en cada vuelta: es un
// error periódico, y se puede restar con una tabla en función de raw.
//
// Cómo se obtuvo la tabla (pruebas/Debug/Barrido_Encoders/generar_correccion.py):
//   1. Se movió el tilt a velocidad baja y constante, y se comparó el encoder con la posición que
//      dan los pasos del motor (que avanza de forma lineal). La diferencia es el error del encoder.
//      Esto supone que el motor no pierde pasos durante la prueba.
//   2. Esas diferencias se agruparon según raw en 64 nodos, uno cada 64 cuentas.
//   3. El tilt no recorre toda la vuelta del motor, así que algunos nodos quedan sin datos. Esos se
//      rellenan con el ajuste de dos ondas senoidales, una que se repite 1 vez por vuelta y otra 2
//      (armónicos 1 y 2), calculado sobre los nodos medidos.
//   4. A toda la tabla se le resta su valor en CERO_ENC, para que el error valga 0 ahí y el cero
//      del eje no cambie.
//
// Cómo se usa (angulo() en main.cpp): error_tilt(raw) da el error en cuentas del motor, y se resta:
//   cuentas = 4096 * vueltas + raw - CERO_ENC - error_tilt(raw)
//
// ERROR_TILT[k] guarda ese error en centésimas de cuenta para raw = k * 64. Entre nodos,
// error_tilt interpola linealmente, y después del último nodo vuelve al primero (periódico).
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
