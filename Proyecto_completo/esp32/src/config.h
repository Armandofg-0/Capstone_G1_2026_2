// config.h: pines, mecánica y constantes del lazo de la ESP32.
//
// Ideas clave: todo lo que se ajusta del hardware o del lazo está acá, y main.cpp solo lo usa.
// Los índices de los arreglos de dos elementos son siempre 0 = PAN, 1 = TILT.

#pragma once

// Límites, QD_MAX, U_MAX, A_FIN, TS_PLAN_US y BAUDIOS: compartidos con la Raspberry.
#include "parametros.h"

// --------------------------------------------------------------
// Pines por eje (cada uno con su bus I2C hacia el AS5600):
static const int PIN_SDA[2] = {21, 33};
static const int PIN_SCL[2] = {22, 32};
// --------------------------------------------------------------
// Pines del DRV8825 de cada eje (en la PCB, M1 = pan y M2 = tilt):
// Los MODE van fijos a 1/8 de paso en la PCB (ver MICROPASOS). nFAULT es de drenador abierto y
// activo en bajo.
static const int PIN_STEP[2] = {17, 26};
static const int PIN_DIR[2] = {16, 25};
static const int PIN_EN[2] = {18, 13};
static const int PIN_FAULT[2] = {23, 27};
// --------------------------------------------------------------
// UART2 hacia la Raspberry (RX = GPIO34 <- TXD Pi GPIO14, TX = GPIO15 -> RXD Pi GPIO15):
// La UART0 (GPIO1/3) queda solo para grabar por USB: el firmware no usa consola. GPIO15 es pin de
// arranque: con la Pi como entrada no interfiere, y lo que la ESP32 emita al arrancar lo descarta
// el lector de tramas.
// RX en GPIO34 desde el 2026-12-07: la red de la PCB del GPIO4 (pin 8 de la Pi) quedó en corto a
// bajo (la Pi sola mide bien). GPIO34 es solo entrada y sin pull-up interno, cableado aparte del pin 8
// de la Pi; la Pi lo mantiene en alto en reposo.
#define PIN_UART_RX 34
#define PIN_UART_TX 15
// --------------------------------------------------------------
// Ejes: sentido, cero del encoder (cuentas del motor), micropasos y relación de transmisión:
static const int SIGNO_DIR[2] = {-1, -1};
static const int SIGNO_ENC[2] = {-1, -1};
// Tilt recalibrado el 2026-12-07 (pruebas/Debug/Test_movimiento, modo manual, de corrido entre los
// topes): con 2091 la horizontal leía 1,236 rad. 3609 = 2091 - 2578 + 4096 deja q = 0 en la horizontal
// (la vuelta la absorbe vuelta_inicial). Pan recalibrado el mismo día: con 762 el frente leía
// -0,69 rad; 2198 = 762 + 1436 deja q = 0 mirando al frente.
static const int CERO_ENC[2] = {2198, 3609};
#define MICROPASOS 8 // fijo a 1/8 de paso en la PCB: no se configura por software
// Pan 4,0 y tilt 3,2, como el diseño original de jjrobots (M1_REDUCTION 4, M2_REDUCTION 3.2; en la
// PCB M1 = pan). Medidas el 2026-12-07 girando cada eje a mano con pruebas/Debug/Test_movimiento:
// pan 0,9946 vueltas del motor por 90 grados (3,98); tilt: la cámara medía 1,25 veces el encoder
// con 4,0. Hasta ese día estaban al revés ({3.2, 4.0}).
static const double RELACION[2] = {4.0, 3.2}; // relación dadas las poleas impresas
#define PASOS_VUELTA 200.0
// --------------------------------------------------------------
// Generación de pasos (ISR de pasos, ver pasos.h):
// Tick del timer de pasos (us; divide a 1000). Un paso ocupa dos ticks (subida y bajada de STEP),
// así que el tope es 1e6 / (2 * TICK_PASOS_US) pasos/s (25 kHz), y cada paso sale con un error de
// a lo más un tick: a QD_MAX (~1,6 kHz de micropasos por eje) es ~4 % del periodo.
#define TICK_PASOS_US 20
// Histéresis para cambiar de sentido (micropasos): quieto, el ruido del encoder que pasa por el
// PI no alcanza para dar pasos de ida y vuelta. No agrega retardo en movimiento.
#define HIST_PASOS 0.25
// --------------------------------------------------------------
// Lazo interno (el lazo corre cada DT_EJECUTOR, despertado por el timer de pasos en cada ms):
#define DT_EJECUTOR 0.001 // periodo del lazo (s): 1 kHz
#define A_LIM 120.0       // limitador de aceleración: >= U_MAX, para no recortar los planes
// Frenado ante los límites de recorrido: = U_MAX, para que sea solo una red de seguridad. El MPC
// ya planifica frenar antes del tope con hasta U_MAX; con un valor menor, la ESP32 empezaba a
// frenar antes que el plan y el MPC dejaba de predecir bien la torreta cerca de los topes.
#define A_FRENADO U_MAX
// Corrección desde el encoder (PI sobre el error filtrado, ver ciclo_eje en main.cpp):
#define TAU_CORRECCION 0.05 // constante de tiempo del filtro pasabajos del error (s)
// Calibradas con pruebas/Debug/Calibracion_PI (pan, 2026-12-07): KI = 5 baja el costo a ~0.78 del
// de sin PI (KI = 2: ~0.84). Más KI sigue bajando el costo (KI = 20: ~0.61) pero con el eje
// quieto el integrador corrige la cuantización del encoder con micropasos de ida y vuelta
// (KI = 10: ~27 pasos/s, que se oyen como clicks; KI = 5: ~4/s).
#define KP 0.1              // ganancia proporcional
#define KI 5                // ganancia integral (1/s)
// --------------------------------------------------------------
// Fallas y recuperación:
#define N_FALLA_ENC 10 // lecturas fallidas seguidas (1 ms c/u) para dar un AS5600 por perdido
// Salto máximo creíble entre dos lecturas seguidas del AS5600 (cuentas del motor, 1 ms): a QD_MAX
// el eje avanza ~2 micropasos/ms = ~5 cuentas, y el resbalón del tilt al encender llegó a ~100/ms. Una
// lectura que salta más se descarta como falla: si no, un valor basura puede sumar una vuelta falsa.
#define SALTO_MAX_ENC 400
// Si un tick del lazo se atrasa más que esto (us; p. ej., el bus I2C se trabó), la referencia de
// cada eje se retoma quieta desde el encoder en vez de recuperar de golpe lo atrasado.
#define ATRASO_MAX_US 5000
#define N_FALLA_DRV 3       // ms seguidos con nFAULT en bajo para dar el driver por fallado
#define REARME_DRV_MS 1000  // ms seguidos con nFAULT en alto para volver a encender el driver
// Encendido de los drivers: la ESP32 arranca con EN en alto (sin corriente en los motores) y los
// enciende al recibir el primer plan del MPC (nivel 4). Si pasan estos ms sin planes nuevos (Parar,
// reinicio de la Pi, nivel < 4), los vuelve a apagar: el plan vigente ya se agotó y el eje frenó
// (frenado de fin de plan: ~0,1 s desde QD_MAX). Con el driver apagado el tilt queda libre.
#define APAGADO_SIN_PLAN_MS 2000
// --------------------------------------------------------------
// Reporte a la Raspberry:
#define PERIODO_ESTADO_MS 10 // cada cuántos ms se envía el estado (más seguido que los cuadros)
