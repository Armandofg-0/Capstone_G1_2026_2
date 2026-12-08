// torreta.h: lado de la Raspberry: une el EKF (con su supervisor, seguimiento.h), el MPC y el enlace
// con la ESP32 (esp32). C99, sin memoria dinamica.

// Ideas clave:
// Uso (la percepcion y el puerto serie son de quien llama; uart_* abajo, lo minimo para Linux):
//     torreta_iniciar(&t, &cfg_mpc, &cfg_ekf, &cfg_seg);
//     por cada lectura del puerto:  torreta_recibir(&t, bytes, n, hora_de_lectura);
//     por cada cuadro:              torreta_cuadro(&t, t_captura, z o NULL, sigma, trama, &largo);
//                                   y se envian los largo bytes de trama por el puerto.
// hora_de_lectura y t_captura deben estar en el MISMO reloj de la Raspberry (el de los timestamps
// de la camara: CLOCK_BOOTTIME con libcamera).
//
// Que hace torreta_cuadro (docs/LATENCIA_VARIABLE.md 3.1 a 3.4):
//  1. Lleva t_captura al reloj de la ESP32 (reloj_*, abajo) e interpola la pose del encoder en ese
//     instante con los ultimos reportes de estado.
//  2. Pasa la deteccion (o su falta) al supervisor del EKF, que decide la referencia del blanco:
//     la del EKF, la prediccion acotada o volver a la ultima posicion con certeza
//     (docs/PREDICCION_PLAN.md).
//  3. Resuelve el MPC desde el ultimo estado de la ESP32: t_a = t_estado, x0 = (q, qd) comandados.
//  4. Arma la trama del plan con t_inicio = t_estado + cfg.latencia.
// Si el ultimo reporte ya se uso para un plan (dos cuadros que terminan casi juntos), el nuevo
// plan empieza 1 ms despues del anterior: asi cada cuadro da un plan con su deteccion.
// cfg.latencia (L) debe cubrir el p99 de lo que tarda un plan desde el t_estado con que se calculo
// hasta llegar a la ESP32: la edad del ultimo reporte (hasta 10 ms) + el calculo + la UART. El
// retardo de la camara no entra en L: lo absorbe el EKF, que predice desde el instante de captura.
// L se redondea al ms (la ESP32 trabaja en una grilla de 1 ms).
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
// Reloj de la ESP32 visto desde la Raspberry (docs/LATENCIA_VARIABLE.md, 3.3 y 3.4):
//
// El lazo usa una sola base de tiempo: el reloj de la ESP32. Los planes no necesitan conversion
// (t_a es el t_estado del reporte de la ESP32 y t_inicio = t_a + latencia), pero el instante de
// captura de cada cuadro lo da la camara en el reloj de la Raspberry, y el EKF y la interpolacion
// de la pose lo necesitan en el de la ESP32. Este modulo hace esa conversion.
//
// Como: cada reporte de estado trae su t_estado (reloj de la ESP32) y la Raspberry anota cuando
// llego (su reloj). La diferencia t_estado - t_llegada es el desfase menos el retardo del reporte,
// que nunca baja del tiempo de transmision de la trama. El reporte con la mayor diferencia en una
// ventana corta es el de menor retardo: desfase = max(t_estado - t_llegada) + retardo_min.
//
// Por que no el intercambio de ida y vuelta con ajuste de recta: hace falta ~1 ms (con la torreta a
// 2 rad/s, 1 ms de error en la pose es ~1 px), y esto ya lo da sin cambiar el protocolo. Lo que
// queda:
//  - sesgo = (retardo minimo real) - retardo_min: la parte del USB-UART que no se conoce (se puede
//    medir una vez y sumar a retardo_min);
//  - deriva: con 40 ppm y una ventana de 2 s, a lo mas 0,08 ms (por eso la ventana es corta).
// Si la ESP32 se reinicia (t_estado vuelve atras), se olvidan las muestras.
//
// Sin dependencias del MPC ni del EKF. C99, sin memoria dinamica. Instantes en s.
// -------------------------------------------------------------
#define RELOJ_MUESTRAS 512 // reportes que caben en la ventana (2 s a 250 Hz)
// -------------------------------------------------------------
// Estado del estimador del reloj:
typedef struct {
    double ventana;     // s de reportes que se miran (2 s recomendado)
    double retardo_min; // retardo minimo conocido de un reporte (s): bytes en el cable * 10 / baudios
    double t_llegada[RELOJ_MUESTRAS], dif[RELOJ_MUESTRAS]; // buffer circular: llegada y t_estado - llegada
    int n, pos;
    double t_estado_ultimo;
    double desfase;     // reloj ESP32 = reloj Raspberry + desfase
    int valido;         // 1 desde el primer reporte
} Reloj;
// -------------------------------------------------------------
// Deja el reloj sin muestras (ventana en s, retardo_min en s).
void reloj_iniciar(Reloj *r, double ventana, double retardo_min);
// -------------------------------------------------------------
// Un reporte de estado: t_estado en el reloj de la ESP32, t_llegada en el de la Raspberry (lo mas
// cerca posible de la recepcion de la trama).
void reloj_agregar(Reloj *r, double t_estado, double t_llegada);
// -------------------------------------------------------------
// Un instante del reloj de la Raspberry (por ejemplo, la captura de un cuadro) en el de la ESP32.
double reloj_a_esp32(const Reloj *r, double t);

// ==========================================================================================
// Puerto serie hacia la ESP32 y hora de la Raspberry (Linux). Lo minimo para torreta.h:
// Fuera de Linux: sin puerto (uart_abrir devuelve -1) y uart_ahora con el reloj de C, para
// compilar y probar en un PC.
// -------------------------------------------------------------
// Abre el puerto (por ejemplo "/dev/serial0") en modo crudo, 8N1, sin bloqueo, a TORRETA_BAUDIOS.
// Devuelve el descriptor o -1.
int uart_abrir(const char *puerto);
// -------------------------------------------------------------
// Lee lo que haya (sin esperar): devuelve los bytes leidos (0 si no hay nada, -1 si fallo).
int uart_leer(int fd, uint8_t *buf, int max);
// -------------------------------------------------------------
// Escribe n bytes (espera a que entren todos). Devuelve 1 si se escribieron.
int uart_escribir(int fd, const uint8_t *buf, int n);
// -------------------------------------------------------------
// Hora de la Raspberry en s: CLOCK_BOOTTIME, el de los timestamps de libcamera. La de llegada de
// los bytes y la de captura de los cuadros tienen que estar en este mismo reloj.
double uart_ahora(void);

// ==========================================================================================
// La torreta (EKF + MPC + enlace):
// -------------------------------------------------------------
#define TORRETA_BAUDIOS BAUDIOS   // de esp32/src/parametros.h, compartido con la ESP32
#define TORRETA_HISTORIA 64       // reportes de estado guardados (0,64 s a 100 Hz) para interpolar la pose
// Lo que devuelve torreta_cuadro cuando no hay plan (*largo = 0):
#define TORRETA_SIN_ESTADO (-10)       // todavia no llego ningun estado de la ESP32
#define TORRETA_SIN_ESTADO_NUEVO (-11) // demasiados planes con el mismo estado (la ESP32 no reporta);
                                       // el EKF si se corrigio
// -------------------------------------------------------------
// Estado completo de la torreta:
typedef struct {
    Mpc mpc;
    Seguimiento seg;               // supervisor y su EKF (seg.ekf)
    ConfigEKF cfg_ekf;
    ConfigSeguimiento cfg_seg;
    Reloj reloj;
    Lector lector;
    Estado hist[TORRETA_HISTORIA]; // buffer circular de reportes
    int hist_n, hist_pos;
    int64_t latencia_us;
    uint16_t id;                   // del proximo plan
    int hay_plan;
    int64_t t_estado_plan;         // t_estado con que se calculo el ultimo plan
    int repetidos;                 // planes anteriores con ese mismo t_estado
    // Del ultimo cuadro, para el dashboard (no los usa el lazo):
    double t_llegada;              // hora (reloj de la Raspberry) del ultimo reporte de estado
    double t_m, q_m[2];            // captura en el reloj de la ESP32 (s) y pose del encoder en ese instante
    int hay_z, aceptada;           // si hubo deteccion y si se uso (aceptada o confirmando un arranque)
    double nis;                    // su NIS (NaN sin deteccion o en el arranque de dos puntos)
    double sigma_ultima;           // sigma de la ultima deteccion (px): para dibujar la puerta sin ella
} Torreta;
// -------------------------------------------------------------
// Configuracion del MPC para esta torreta: la por defecto con los valores de la ESP32
// (esp32/src/parametros.h): recorrido = limites - MARGEN_LIMITE, qd_max, u_max, frenado y Ts,
// y latencia = 20 ms (la de la simulacion de lazo completo: medirla en el sistema real). Quien
// llama completa geo (intrinsecos de la camara) y ajusta lo demas.
MpcConfig torreta_config_mpc(void);
// -------------------------------------------------------------
// Devuelve 0 si el MPC no se pudo crear o si cfg_mpc->latencia no es un numero entero de ms.
int torreta_iniciar(Torreta *t, const MpcConfig *cfg_mpc, const ConfigEKF *cfg_ekf,
                    const ConfigSeguimiento *cfg_seg);
// Libera el solver del MPC.
void torreta_liberar(Torreta *t);
// -------------------------------------------------------------
// Bytes leidos del puerto serie a la hora t_llegada (s, reloj de la Raspberry).
void torreta_recibir(Torreta *t, const uint8_t *bytes, int n, double t_llegada);
// -------------------------------------------------------------
// Un cuadro capturado en t_captura (s, reloj de la Raspberry), con la deteccion z (px) de
// desviacion sigma, o z = NULL si no hubo. Escribe en trama el plan a enviar y su largo en *largo
// (0 si no hay plan). Devuelve lo que devuelve mpc_resolver, o TORRETA_SIN_ESTADO.
int torreta_cuadro(Torreta *t, double t_captura, const double z[2], double sigma, uint8_t trama[PROTOCOLO_LARGO_MAX],
                   int *largo);
// -------------------------------------------------------------
// Donde espera el EKF ver el blanco en el cuadro capturado en t_captura (s, reloj de la Raspberry),
// con la pose del encoder en ese instante: pixel s y covarianza S (con sigma de la deteccion), como
// ekf_puerta_imagen. Para que la percepcion lo busque ahi antes de llamar a torreta_cuadro. No
// modifica nada. Devuelve 0 sin estado de la ESP32, con el EKF sin iniciar o con el blanco detras.
int torreta_puerta(const Torreta *t, double t_captura, double sigma, double s[2], double S[4]);

#ifdef __cplusplus
}
#endif

#endif /* TORRETA_H */
