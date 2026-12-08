// protocolo.h: básicamente define la trama de bytes mediante la cual se van a comunicar la ESP32
// y la Raspberry Pi 4 en UART. La trama es:
// Header (A5 5A) | Tipo   | dato   | CRC16 |
// 2 Bytes        | 1 byte | depende| 2 bytes 

// El mensaje Raspberry -> ESP32 usa 50 bytes, que tiene todo el plan (ver plan.h)
// El mensaje ESP32 -> Raspberry usa 35 bytes, que informa del Estado del lazo interno. 
// El mensaje Raspberry -> ESP32 de CERO usa 1 byte (ejes): la torreta está a mano cerca de (0, 0) y
// la ESP32 fija la vuelta del motor de esos ejes (ver PROTOCOLO_CERO).
#ifndef PROTOCOLO_H
#define PROTOCOLO_H

#include <stdint.h>

#include "plan.h"

#ifdef __cplusplus
extern "C" {
#endif
// Qué tipo de tramas hay: 
// PROTOCOLO_CERO: con los motores apagados, la torreta puesta a mano cerca de (0, 0); la ESP32 elige
// para cada eje pedido la vuelta del motor que deja su pose más cerca de 0 (no cambia CERO_ENC, solo
// la vuelta: el pan, con RELACION 4, la pierde si se gira más de 45 grados con la ESP32 apagada).
enum {PROTOCOLO_PLAN = 1, PROTOCOLO_ESTADO = 2, PROTOCOLO_CERO = 3};

#define PROTOCOLO_DATOS_PLAN 50
#define PROTOCOLO_DATOS_ESTADO 35
#define PROTOCOLO_DATOS_CERO 1 // ejes: bit 0 = pan, bit 1 = tilt
#define CERO_PAN 0x01
#define CERO_TILT 0x02
#define PROTOCOLO_LARGO_MAX (5 + PROTOCOLO_DATOS_PLAN) // La trama más larga: sirve para dimensionar buffer de recepción
// --------------------------------------------------------------
// Estado de la ESP32:
typedef struct{
    int64_t t_estado; // en us, reloj de la ESP32
    uint16_t id; // plan actual 
    uint8_t flags;
    float q[2], qd[2]; // posición (rad) y velocidad (rad/s) comandadas
    float q_enc[2]; // posición medida por el encoder
} Estado;
// lector de tramas byte a byte:
typedef struct{
    uint8_t buf[PROTOCOLO_LARGO_MAX];
    int n; // bytes ya guardados
} Lector;
// --------------------------------------------------------------
// Fallas del encoder: q_enc es la última lectura y cada 1 s se reintenta conectar
#define ESTADO_SIN_ENC_PAN 0x08
#define ESTADO_SIN_ENC_TILT 0x10
// Si nFAULT = 0 mantiene la referencia quieta y se reintenta cada 1 s después la falla pasó. 
#define ESTADO_FALLA_DRV_PAN 0x20
#define ESTADO_FALLA_DRV_TILT 0x40
// Drivers apagados (EN en alto) porque no llegan planes: así arranca la ESP32, para no consumir
// corriente sin control. Se encienden con el primer plan (ver APAGADO_SIN_PLAN_MS en config.h).
#define ESTADO_MOTORES_APAGADOS 0x80
// ==========================================================================================
// Funciones:
// Codifican las tramas completas en un buffer y retornan el largo de la trama:
int protocolo_codificar_plan(const Plan *p, double u_max, uint8_t *buf);
int protocolo_codificar_estado(const Estado *e, uint8_t *buf);
int protocolo_codificar_cero(uint8_t ejes, uint8_t *buf);

// Inicio de la comunicación
void protocolo_iniciar(Lector *l);
// Agrega un byte. Al completar una trama válida, devuelve su tipo. 
int protocolo_leer(Lector *l, uint8_t byte);
// Decodifican el mensaje de la última trama válida: 
void protocolo_decodificar_plan(const Lector *l, double u_max, Plan *p);
void protocolo_decodificar_estado(const Lector *l, Estado *e);
uint8_t protocolo_decodificar_cero(const Lector *l); // ejes (CERO_PAN | CERO_TILT)
#ifdef __cplusplus
}
#endif

#endif /* PROTOCOLO_H */
