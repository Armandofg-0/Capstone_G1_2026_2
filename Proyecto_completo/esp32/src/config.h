#pragma once

// Limites, QD_MAX, U_MAX, A_FIN, TS_PLAN_US y BAUDIOS: compartidos con la Raspberry.
#include "parametros.h"

// Pines por eje (0 = pan, 1 = tilt), cada uno con su bus I2C
static const int PIN_SDA[2] = {21, 33};
static const int PIN_SCL[2] = {22, 32};
static const int PIN_EN[2] = {19, 12};
static const int PIN_M0[2] = {23, 14};
static const int PIN_M1[2] = {18, 27};
static const int PIN_STEP[2] = {17, 26};
static const int PIN_DIR[2] = {16, 25};

// UART2 hacia la Raspberry (RX = GPIO4 <- TXD Pi GPIO14, TX = GPIO15 -> RXD Pi GPIO15). La UART0
// (GPIO1/3) queda para el USB: grabar y consola. GPIO15 es pin de arranque: con la Pi como
// entrada no interfiere, y lo que la ESP32 emita al arrancar lo descarta el lector de tramas.
#define PIN_UART_RX 4
#define PIN_UART_TX 15
#define BAUDIOS_CONSOLA 115200   // consola por USB (Serial)

// Ejes: sentido, cero del encoder (cuentas del motor), micropasos y relacion de transmision
static const int SIGNO_DIR[2] = {-1, -1};
static const int SIGNO_ENC[2] = {-1, -1};
static const int CERO_ENC[2] = {2454, 2844};
static const int MICROPASOS[2] = {8, 8};
static const double RELACION[2] = {3.2, 4.0}; // Relación dadas las poleas impresas
#define PASOS_VUELTA 200.0

// Lazo interno
#define DT_EJECUTOR 0.001
#define A_LIM 120.0     // limitador de aceleracion: >= U_MAX, para no recortar los planes
// Frenado ante los limites de recorrido: = U_MAX, para que sea solo una red de seguridad. El MPC
// ya planifica frenar antes del tope con hasta U_MAX; con un valor menor, la ESP32 empezaba a
// frenar antes que el plan y el MPC dejaba de predecir bien la torreta cerca de los topes.
#define A_FRENADO U_MAX
#define TAU_CORRECCION 0.05
#define KP 0.1
#define KI 2

#define N_FALLA_ENC 10 // lecturas fallidas seguidas (1 ms c/u) para dar un AS5600 por perdido

#define PERIODO_ESTADO_MS 10    // reporte de estado a la Raspberry (más seguido que los cuadros)
