// torreta.h: lado de la Raspberry de la torreta. Une la estimación (EKF y su supervisor,
// seguimiento.h), el control (MPC) y el enlace serie con la ESP32. C99, sin memoria dinámica.
// Ideas clave:
// Hay dos relojes: el de la Raspberry (timestamps de la cámara y llegada de bytes) y el de la ESP32
// (reportes de estado y planes). El lazo trabaja en el de la ESP32; este módulo hace la conversión.
//
// Uso (la percepción y el puerto serie son de quien llama):
//     torreta_iniciar(&t, &cfg_mpc, &cfg_ekf, &cfg_seg);
//     por cada lectura del puerto:  torreta_recibir(&t, bytes, n, hora_de_lectura);
//     por cada cuadro:              torreta_cuadro(&t, t_captura, z o NULL, sigma, trama, &largo);
//                                   y se envían los largo bytes de trama por el puerto.
// hora_de_lectura y t_captura deben estar en el MISMO reloj de la Raspberry (CLOCK_BOOTTIME, el de
// los timestamps de libcamera).
//
// Flujo de torreta_cuadro:
//  1. Lleva t_captura al reloj de la ESP32 e interpola la pose del encoder en ese instante.
//  2. Pasa la detección (o su falta) al supervisor, que decide la referencia del blanco
//  3. Resuelve el MPC desde el último estado de la ESP32: t_a = t_estado, x0 = (q, qd) comandados.
//  4. Arma la trama del plan con t_inicio = t_estado + latencia.
//
// Latencia (L): debe cubrir el p99 de lo que tarda un plan desde su t_estado hasta llegar a la ESP32
// (edad del reporte, hasta 10 ms, + cálculo + UART). Se redondea al ms (la ESP32 usa una grilla de
// 1 ms). El retardo de la cámara no entra en L: lo absorbe el EKF, que predice desde la captura.
#ifndef TORRETA_H
#define TORRETA_H

#include <stdint.h>
#include "ekf.h"
#include "seguimiento.h"
#include "mpc.h"
#include "parametros.h"
#include "protocolo.h"

#ifdef __cplusplus
extern "C" {
#endif

// ==========================================================================================
// 1. Reloj de la ESP32 visto desde la Raspberry:
//   Recordemos:
//   - Cada reporte trae su t_estado (reloj de la ESP32) y la Raspberry anota su t_llegada.
//   - t_estado - t_llegada = desfase - retardo del reporte, y el retardo nunca baja del tiempo de
//     transmisión de la trama (retardo_min).
//   - El reporte con la mayor diferencia en la ventana es el menos demorado:
//     desfase = max(t_estado - t_llegada) + retardo_min.
//   Error que queda: la parte del USB-UART que no se conoce y la deriva de los relojes (con 40 ppm
//   y 2 s de ventana, a lo más 0,08 ms). Basta: hace falta ~1 ms (1 px con la torreta a 2 rad/s).
// -------------------------------------------------------------
#define RELOJ_MUESTRAS 512 // reportes que caben en la ventana (2 s a 250 Hz)
// -------------------------------------------------------------
// Estado del estimador del reloj (instantes en s):
typedef struct {
    double ventana;     // s de reportes que se miran
    double retardo_min; // retardo mínimo de un reporte (s): bytes de la trama * 10 / baudios
    double t_llegada[RELOJ_MUESTRAS], dif[RELOJ_MUESTRAS]; // buffer circular: llegada y t_estado - llegada
    int n, pos;         // cuántas muestras hay y dónde va la próxima
    double t_estado_ultimo; // para detectar un reinicio de la ESP32 (su reloj vuelve atrás)
    double desfase;     // reloj ESP32 = reloj Raspberry + desfase
    int valido;         // 1 desde el primer reporte
} Reloj;
// -------------------------------------------------------------
// Deja el reloj sin muestras.
void reloj_iniciar(Reloj *r, double ventana, double retardo_min);
// Agrega un reporte: t_estado en el reloj de la ESP32, t_llegada en el de la Raspberry.
void reloj_agregar(Reloj *r, double t_estado, double t_llegada);
// Lleva un instante del reloj de la Raspberry (p. ej., la captura de un cuadro) al de la ESP32.
double reloj_a_esp32(const Reloj *r, double t);

// ==========================================================================================
// 2. Puerto serie hacia la ESP32 y hora de la Raspberry (Linux):
// Fuera de Linux no hay puerto (uart_abrir devuelve -1) y la hora es la de C: así compila en un PC.
// -------------------------------------------------------------
// Abre el puerto (p. ej. "/dev/serial0") en modo crudo, 8N1, sin bloqueo, a TORRETA_BAUDIOS.
// Devuelve el descriptor o -1.
int uart_abrir(const char *puerto);
// Lee lo que haya sin esperar: bytes leídos (0 si no hay nada, -1 si falló).
int uart_leer(int fd, uint8_t *buf, int max);
// Escribe los n bytes (espera a que entren todos). Devuelve 1 si se escribieron.
int uart_escribir(int fd, const uint8_t *buf, int n);
// Hora de la Raspberry en s (CLOCK_BOOTTIME, el de libcamera).
double uart_ahora(void);

// ==========================================================================================
// 3. La torreta (EKF + MPC + enlace):
// -------------------------------------------------------------
#define TORRETA_BAUDIOS BAUDIOS   // de esp32/src/parametros.h, compartido con la ESP32
#define TORRETA_HISTORIA 64       // reportes de estado guardados para interpolar la pose (0,64 s a 100 Hz)
// Lo que devuelve torreta_cuadro cuando no hay plan (*largo = 0):
#define TORRETA_SIN_ESTADO (-10)       // todavía no llega ningún estado de la ESP32
#define TORRETA_SIN_ESTADO_NUEVO (-11) // demasiados planes con el mismo estado (la ESP32 no reporta);
                                       // el EKF sí se corrigió
// -------------------------------------------------------------
// Estado completo de la torreta:
typedef struct {
    Mpc mpc;
    Seguimiento seg;               // supervisor y su EKF (seg.ekf)
    ConfigEKF cfg_ekf;             // copias, para reiniciar el supervisor
    ConfigSeguimiento cfg_seg;
    Reloj reloj;
    Lector lector;                 // arma las tramas que llegan byte a byte
    Estado hist[TORRETA_HISTORIA]; // buffer circular de reportes de estado
    int hist_n, hist_pos;
    int64_t latencia_us;           // L, en us enteros
    uint16_t id;                   // del próximo plan
    int hay_plan;                  // 1 si ya se envió algún plan
    int64_t t_estado_plan;         // t_estado con que se calculó el último plan
    int repetidos;                 // planes anteriores con ese mismo t_estado
    // Del último cuadro, para el dashboard (el lazo no los usa):
    double t_llegada;              // hora (reloj de la Raspberry) del último reporte de estado
    double t_m, q_m[2];            // captura en el reloj de la ESP32 (s) y pose del encoder en ese instante
    int hay_z, aceptada;           // si hubo detección y si se usó (aceptada o confirmando un arranque)
    double nis;                    // su NIS (NaN sin detección o en el arranque de dos puntos)
    double sigma_ultima;           // sigma de la última detección (px): para dibujar el umbral de aceptación sin ella
} Torreta;
// -------------------------------------------------------------
// Configuración del MPC con los valores de la ESP32 (esp32/src/parametros.h): recorrido = límites
// - MARGEN_LIMITE, qd_max, u_max, frenado, Ts y latencia = 20 ms. Quien llama completa geo
// (intrínsecos de la cámara) y ajusta lo demás.
MpcConfig torreta_config_mpc(void);
// -------------------------------------------------------------
// Devuelve 0 si el MPC no se pudo crear o si cfg_mpc->latencia no es un número entero de ms.
int torreta_iniciar(Torreta *t, const MpcConfig *cfg_mpc, const ConfigEKF *cfg_ekf,
                    const ConfigSeguimiento *cfg_seg);
// Libera el solver del MPC.
void torreta_liberar(Torreta *t);
// -------------------------------------------------------------
// Bytes leídos del puerto serie a la hora t_llegada (s, reloj de la Raspberry).
void torreta_recibir(Torreta *t, const uint8_t *bytes, int n, double t_llegada);
// -------------------------------------------------------------
// Un cuadro capturado en t_captura (s, reloj de la Raspberry), con la detección z (px) de
// desviación sigma, o z = NULL si no hubo. Escribe en trama el plan a enviar y su largo en *largo
// (0 si no hay plan). Devuelve lo que devuelve mpc_resolver, o TORRETA_SIN_ESTADO(_NUEVO).
int torreta_cuadro(Torreta *t, double t_captura, const double z[2], double sigma, uint8_t trama[PROTOCOLO_LARGO_MAX],
                   int *largo);
// -------------------------------------------------------------
// Dónde espera el EKF ver el blanco en el cuadro capturado en t_captura: píxel s y covarianza S
// (como ekf_umbral_imagen), para que la percepción lo busque ahí antes de llamar a torreta_cuadro.
// No modifica nada. Devuelve 0 sin estado de la ESP32, con el EKF sin iniciar o con el blanco detrás.
int torreta_puerta(const Torreta *t, double t_captura, double sigma, double s[2], double S[4]);

#ifdef __cplusplus
}
#endif

#endif /* TORRETA_H */
