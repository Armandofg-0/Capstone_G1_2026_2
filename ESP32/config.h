#pragma once

// Pines por eje (0 = pan, 1 = tilt), cada uno con su bus I2C
static const int PIN_SDA[2] = {21, 33};
static const int PIN_SCL[2] = {22, 32};
static const int PIN_EN[2] = {19, 12};
static const int PIN_M0[2] = {23, 14};
static const int PIN_M1[2] = {18, 27};
static const int PIN_STEP[2] = {17, 26};
static const int PIN_DIR[2] = {16, 25};

// Ejes: sentido, cero del encoder (cuentas del motor), micropasos y relacion de transmision
static const int SIGNO_DIR[2] = {-1, -1};
static const int SIGNO_ENC[2] = {-1, -1};
static const int CERO_ENC[2] = {2454, 2844};
static const int MICROPASOS[2] = {8, 8};
static const double RELACION[2] = {3.2, 4.0}; // Relación dadas las poleas impresas
#define PASOS_VUELTA 200.0

// Limites de recorrido (rad)
#define Q_MIN_PAN (-1.7257)
#define Q_MAX_PAN (1.8791)
#define Q_MIN_TILT (-0.3612)
#define Q_MAX_TILT (0.7567)
#define MARGEN_LIMITE 0.05

// Lazo
#define DT_EJECUTOR 0.001
#define QD_MAX 2.0
#define A_LIM 120.0
#define A_FRENADO 10.0
#define TAU_CORRECCION 0.05
#define KP 0.1
#define KI 2
#define ALFA 0.2
#define BETA 0.02
