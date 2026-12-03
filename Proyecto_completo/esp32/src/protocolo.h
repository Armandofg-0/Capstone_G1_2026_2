// Mensajes por la UART entre la Raspberry y la ESP32. C portable: lo usan la ESP32 y la Raspberry.
//
// Trama: A5 5A | tipo (1) | carga (largo fijo segun el tipo) | CRC16 (2) sobre tipo y carga.
// Todo en little-endian. El largo fijo por tipo evita un campo de largo; el CRC y la marca A5 5A
// bastan para resincronizarse tras bytes perdidos o basura.
//
// Plan (Raspberry -> ESP32), carga de 50 bytes:
//   id (2) | t_inicio en us del reloj de la ESP32 (8) | U[PLAN_N][2] en int16 escalados por u_max (40)
// Estado (ESP32 -> Raspberry), cada 10 ms, carga de 35 bytes:
//   t_estado (8) | id del plan vigente (2) | banderas (1) | q, qd comandados (4 x float32) |
//   q del encoder (2 x float32)
// q y qd comandados son el estado del doble integrador que sigue los planes: el x0 del MPC (con
// t_a = t_estado). q del encoder es la pose real: la que necesita el EKF.
#ifndef PROTOCOLO_H
#define PROTOCOLO_H

#include <stdint.h>

#include "plan.h"

#ifdef __cplusplus
extern "C" {
#endif

// --------------------------------------------------------------
// Tipos de trama y largos:
enum { PROTO_PLAN = 1, PROTO_ESTADO = 2 };

#define PROTO_CARGA_PLAN 50   // bytes de carga del plan: 2 + 8 + PLAN_N * 4
#define PROTO_CARGA_ESTADO 35 // bytes de carga del estado: 8 + 2 + 1 + 6 * 4
#define PROTO_MAX (5 + PROTO_CARGA_PLAN) // trama mas larga, en bytes
// --------------------------------------------------------------
// Estado que la ESP32 reporta a la Raspberry ([0] pan, [1] tilt):
typedef struct {
    int64_t t_estado; // us, reloj de la ESP32
    uint16_t id;      // plan vigente
    uint8_t banderas; // EJ_* y ESTADO_*
    float q[2], qd[2]; // posicion (rad) y velocidad (rad/s) comandadas: x0 del MPC
    float q_enc[2];    // posicion medida por el encoder (rad): pose para el EKF
} Estado;

// Encoder (AS5600) del eje sin respuesta: su driver queda apagado y su q_enc es la ultima lectura.
// La ESP32 reintenta cada 1 s.
#define ESTADO_SIN_ENC_PAN 0x08
#define ESTADO_SIN_ENC_TILT 0x10
// ==========================================================================================
// Funciones:
// Codifican la trama completa en buf (PROTO_MAX bytes) y devuelven su largo.
// u_max (rad/s^2) es la escala de las aceleraciones del plan: tiene que ser la misma en los dos lados.
int proto_plan_codificar(const Plan *p, double u_max, uint8_t *buf);
int proto_estado_codificar(const Estado *e, uint8_t *buf);
// --------------------------------------------------------------
// Lector de tramas, byte a byte.
typedef struct {
    uint8_t buf[PROTO_MAX]; // trama en curso (marca, tipo, carga y CRC)
    int n;                  // bytes ya guardados en buf
} Lector;

void proto_iniciar(Lector *l);
// Agrega un byte. Al completar una trama valida devuelve su tipo (y deja la carga en l->buf + 3);
// si no, 0.
int proto_leer(Lector *l, uint8_t byte);
// Decodifican la carga de la ultima trama valida.
void proto_plan_de(const Lector *l, double u_max, Plan *p);
void proto_estado_de(const Lector *l, Estado *e);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOLO_H */
