// ekf.h: filtro de Kalman extendido (EKF) que estima hacia dónde está el blanco y cómo se mueve, a
// partir de las detecciones de la cámara (informe_control.tex, "Filtro de Kalman en el marco de
// la pieza").

// Ideas clave:
// Estado xi = [lambda, mu, lambda_dot, mu_dot, lambda_ddot, mu_ddot]: azimut y elevación del
// blanco vistos desde p0 (la intersección de los ejes de la torreta) y sus dos primeras
// derivadas. Se miden respecto de la base, así que no cambian cuando la torreta gira. Como la
// cámara está sobre p0 (rotación pura), la distancia al blanco no influye en la imagen y no forma
// parte del estado.
//
// Modelo:
//  - Predicción (lineal): modelo de Singer por eje para el intervalo real entre instantes,
//    F = F1(Delta t) (x) I2 y Q = phi_k Q1(Delta t) (x) I2. La cámara no aparece aquí: lo que
//    hace el blanco está en la dinámica.
//  - Medición (no lineal, por eso es "extendido"): z = h(q_hat(t_m), psi) + nu, el píxel en que
//    se ve el blanco con la pose de la torreta en el instante de captura. El movimiento de la
//    torreta entra solo por aquí y nunca se resta de z (sin doble conteo). El error de la pose
//    entra a R: R = sigma^2 I + H_q Sigma_q H_q^T.
//
// Por cada detección:
//  1. Si el filtro no está iniciado: arranque con dos puntos (posición y velocidad por
//     diferencias).
//  2. Predicción hasta el instante de la medición.
//  3. Puerta chi^2: si la medición no es creíble, se rechaza (P se infla y phi_k sube).
//  4. Si pasa: corrección de Kalman (P = (I - K H) P, simetrizada) y ajuste de phi_k con el NIS.
// Sin detección: solo predicción y cuenta de fallos (tras demasiados, el filtro se reinicia).
//
// Sin memoria dinámica: todo vive en EKFPieza.
#ifndef EKF_H
#define EKF_H

#include "geometria.h"

#ifdef __cplusplus
extern "C" {
#endif

// ==========================================================================================
// Tamaños y constantes:
// -------------------------------------------------------------
#define EKF_N 6           // tamaño del estado: [lambda, mu, lambda_dot, mu_dot, lambda_ddot, mu_ddot]
#define EKF_VENTANA_MAX 32 // tope de mediciones promediadas para adaptar phi_k
// -------------------------------------------------------------
// Puerta chi^2 de 2 grados de libertad al 99 %: un NIS mayor se considera medición no creíble.
#define EKF_CHI2_2 9.21
// Media de la chi^2_2 truncada por esa puerta: el NIS medio esperado de las mediciones aceptadas
// si el filtro está bien calibrado (referencia para adaptar phi_k).
#define EKF_NIS_REF_2 1.91
// ==========================================================================================
// Tipos:
// -------------------------------------------------------------
// Configuración del filtro:
typedef struct {
    double tau_m;                // modelo de Singer: tiempo de correlación de la aceleración (s)
    double sigma_m;              // modelo de Singer: desviación de la aceleración (rad/s^2)
    double sigma_q;              // incertidumbre de la pose q_hat de la torreta (rad), entra a R
    int adaptativo;              // 1: phi_k se ajusta según el NIS; 0: Q fija (phi_k = 1)
    int ventana;                 // mediciones aceptadas cuyo NIS se promedia para ajustar phi_k
    double phi_max;              // tope de phi_k
    double inflacion_fallo;      // factor de P de psi_dot y psi_ddot al rechazar una medición
    double tope_inflacion;       // tope de esa inflación, en múltiplos de la varianza del prior de Singer
    int max_fallos;              // fallos seguidos antes de reiniciar el filtro
    double sigma_perdido;        // sigma de psi (rad) por sobre la cual el blanco se da por perdido (0: no)
    int reiniciar_tras_fallos;   // con al menos estos cuadros sin corregir, una medición fuera de la
                                 //   puerta reinicia el filtro y arranca desde ella (0: no)
} ConfigEKF;
// -------------------------------------------------------------
// Una medición: instante, píxel, su sigma y la pose de la torreta en ese instante.
typedef struct {
    double t;      // instante de medición t_m (s)
    double z[2];   // píxel detectado [u, v] (px)
    double sigma;  // desviación de la detección (px)
    double q[2];   // pose de la torreta q_hat(t_m) = [pan, tilt] (rad)
} MedicionEKF;
// -------------------------------------------------------------
// Estado completo del filtro:
typedef struct {
    ConfigEKF cfg;                          // copia de la configuración
    Geometria geo;                          // intrínsecos de la cámara (para h y sus jacobianos)
    double xi[EKF_N];                       // estado estimado
    double P[EKF_N * EKF_N];                // su covarianza (6x6, por filas)
    double t;                               // instante al que corresponde el estado (s)
    int inicializado;                       // 1 si ya hubo arranque de dos puntos
    int hay_pendiente;                      // 1 si se guardó la primera medición del arranque
    int fallos;                             // cuadros seguidos sin corregir (rechazos o sin detección)
    double pend_psi[2], pend_t, pend_P[4];  // primera medición del arranque: psi, instante y covarianza
    double phi_k;                           // escala de Q (1 = Singer nominal; sube con maniobras)
    double hist_nis[EKF_VENTANA_MAX];       // NIS normalizados de las últimas aceptadas (buffer circular)
    int hist_n, hist_pos;                   // cuántos hay en el buffer y dónde va el próximo
} EKFPieza;
// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Configuración por defecto, calibrada para 50 fps (ver docs/DISENO.md, "Calibración del EKF a 50 fps").
// max_fallos, reiniciar_tras_fallos y ventana cuentan CUADROS: a otra tasa hay que escalarlos para
// conservar los mismos tiempos. sigma_m y tau_m describen al blanco: conviene ajustarlos a las
// maniobras del blanco real.
ConfigEKF ekf_config_por_defecto(void);
// -------------------------------------------------------------
// Copia la configuración y deja el filtro sin inicializar: arranca con las dos primeras detecciones.
void ekf_iniciar(EKFPieza *f, const ConfigEKF *cfg, const Geometria *geo);
// -------------------------------------------------------------
// Olvida el blanco: el próximo arranque necesita otras dos detecciones.
void ekf_reiniciar(EKFPieza *f);
// -------------------------------------------------------------
// Lleva el estado y la covarianza hasta el instante t (t >= f->t).
void ekf_predecir(EKFPieza *f, double t);
// -------------------------------------------------------------
// Corrige con una medición (antes predice hasta m->t). Devuelve 1 si se aceptó (las dos
// primeras del arranque también cuentan como aceptadas, con NIS = NaN). nis_out puede ser NULL.
int ekf_corregir(EKFPieza *f, const MedicionEKF *m, double *nis_out);
// -------------------------------------------------------------
// Sin detección en el instante t: predice y cuenta el fallo (reinicia el filtro tras max_fallos).
void ekf_sin_medicion(EKFPieza *f, double t);
// -------------------------------------------------------------
// Estado predicho en t sin modificar el filtro (para el controlador): xi(t) y P(t).
void ekf_prediccion(const EKFPieza *f, double t, double xi[EKF_N], double P[EKF_N * EKF_N]);
// -------------------------------------------------------------
// Conexión con el MPC: predicción de todo el horizonte con la firma de MpcPredecir (pi/3_control/mpc.h),
// sin incluir mpc.h, para que esta carpeta no dependa del controlador. ctx es un const EKFPieza *.
// Escribe xi[i] = xi(t0 + i Ts) para i = 0..n-1 (los mismos valores que ekf_prediccion en cada
// nodo) y P0 = P(t0); la covarianza de los demás nodos no se calcula. Uso:
//     MpcBlanco b = {.predecir = ekf_predecir_blanco, .ctx = &ekf};
// Si el filtro no está inicializado, P0 sale con varianza infinita en la diagonal: el MPC lo ve
// como blanco no ubicado (MPC_SIN_BLANCO) y frena, en vez de perseguir un blanco en psi = 0.
void ekf_predecir_blanco(const void *ctx, double t0, double Ts, int n, double xi[][EKF_N],
                         double P0[EKF_N * EKF_N]);
// -------------------------------------------------------------
// Predicción del EKF en la imagen en el instante t con la pose q: s_hat = h(q, psi_hat(t)) y
// S = H P H^T + sigma^2 I, con H = [H_psi 0 0] (geo_jacobianos; psi en las componentes 0-1). No
// modifica el filtro. La percepción la usa para buscar el blanco solo en la zona probable.
// Devuelve 0 si el EKF no está inicializado o si el blanco queda detrás de la cámara.
int ekf_puerta_imagen(const EKFPieza *f, const Geometria *g, const double q[2], double t, double sigma,
                      double s[2], double S[4]);

#ifdef __cplusplus
}
#endif

#endif /* EKF_H */
