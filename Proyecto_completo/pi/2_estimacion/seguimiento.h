// seguimiento.h: supervisor del EKF. Decide qué referencia recibe el MPC cuando las detecciones
// faltan o no calzan. No cambia la matemática del EKF: la envuelve.
//
// Flujo (cada cuadro):
//   1. seguimiento_cuadro: si el EKF acepta la detección hay certeza (SIGUIENDO); si no, la
//      detección es candidata y, con `confirmar` seguidas que calzan, el EKF arranca desde ellas.
//   2. Sin corregir, el modo avanza con el tiempo desde la última certeza:
//      PREDICIENDO -> VOLVIENDO -> EN_CERO.
//   3. seguimiento_predecir_blanco: entrega al MPC la referencia que corresponde al modo.
//
// Modos (referencia para el MPC):
//  - SIN_BLANCO: nunca hubo certeza. El MPC frena.
//  - SIGUIENDO: el EKF acepta las detecciones. Referencia = predicción del EKF.
//  - PREDICIENDO: detección ausente o rechazada, hasta t_prediccion. Referencia = predicción de la
//    copia del EKF en la última certeza, recortada a deriva_max de psi_cert (para cruzar oclusiones).
//  - VOLVIENDO: hasta t_cero. Referencia = blanco quieto en psi_cert.
//  - EN_CERO: después de t_cero. Referencia = blanco quieto en psi = (0, 0) (rotación pura: apuntar
//    a psi es llevar los ejes a q = psi).
#ifndef SEGUIMIENTO_H
#define SEGUIMIENTO_H

#include "ekf.h"

#ifdef __cplusplus
extern "C" {
#endif

// ==========================================================================================
// Tamaños:
#define SEG_CONFIRMAR_MAX 8 // tope de candidatas para confirmar
// ==========================================================================================
// Tipos:
// -------------------------------------------------------------
typedef enum {
    SEG_SIN_BLANCO = 0,
    SEG_SIGUIENDO,
    SEG_PREDICIENDO,
    SEG_VOLVIENDO,
    SEG_EN_CERO,
} ModoSeguimiento;
// -------------------------------------------------------------
// Configuración (cambia por perfil):
typedef struct {
    double t_prediccion;    // s desde t_cert que se sigue la predicción
    double deriva_max;      // rad que la referencia puede alejarse de psi_cert al predecir
    double t_cero;          // s desde t_cert tras los cuales se va a (0, 0); > t_prediccion
    int confirmar;          // candidatas seguidas para (re)arrancar el EKF (2..SEG_CONFIRMAR_MAX)
    double radio_confirmar; // px: distancia máxima entre candidatas seguidas
} ConfigSeguimiento;
// -------------------------------------------------------------
// Estado completo:
typedef struct {
    ConfigSeguimiento cfg;
    EKFPieza ekf; // el estimador
    EKFPieza ekf_cert; // copia del EKF en la última certeza (para predecir)
    ModoSeguimiento modo;
    int hay_cert; // 1 si alguna vez hubo certeza
    double psi_cert[2], t_cert; // última dirección con certeza (rad) y su instante (s)
    double nis; // NIS de la detección del último cuadro (NaN si el EKF no la evaluó)
    MedicionEKF cand[SEG_CONFIRMAR_MAX];   // candidatas seguidas, en orden
    double cand_psi[SEG_CONFIRMAR_MAX][2]; // su dirección (rad, marco de la base)
    int n_cand;
} Seguimiento;
// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Configuración por defecto (perfil laser, 50 fps).
ConfigSeguimiento seguimiento_config_por_defecto(void);
// -------------------------------------------------------------
// Inicia el supervisor y su EKF (SIN_BLANCO).
void seguimiento_iniciar(Seguimiento *s, const ConfigSeguimiento *cfg, const ConfigEKF *cfg_ekf, const Geometria *geo);
// -------------------------------------------------------------
// Un cuadro en el instante t con la detección m (m->t = t), o m = NULL si no hubo.
// Devuelve 1 si la detección se usó (aceptada o confirmando un arranque), 0 si no.
int seguimiento_cuadro(Seguimiento *s, const MedicionEKF *m, double t);
// -------------------------------------------------------------
// Predicción del horizonte para el MPC.
void seguimiento_predecir_blanco(const void *ctx, double t0, double Ts, int n, double xi[][EKF_N],
                                 double P0[EKF_N * EKF_N]);

#ifdef __cplusplus
}
#endif

#endif /* SEGUIMIENTO_H */
