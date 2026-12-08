// seguimiento.h: supervisor del EKF. Decide qué referencia recibe el MPC cuando las detecciones
// fallan o no calzan (docs/PREDICCION_PLAN.md). No cambia la matemática del EKF: la envuelve.

// Ideas clave:
// Cuatro modos:
//  - SIN_BLANCO: nunca se vio el blanco. El MPC frena (como con el EKF sin iniciar).
//  - SIGUIENDO: el EKF acepta las detecciones. Referencia = predicción del EKF.
//  - PREDICIENDO: detección ausente o rechazada. Referencia = predicción del EKF, recortada a
//    deriva_max de psi_cert (la última dirección con certeza), durante t_prediccion como mucho.
//  - VOLVIENDO: se acabó la predicción. Referencia = blanco quieto en psi_cert: la torreta vuelve
//    ahí y espera.
// Confirmación: una detección que el EKF no acepta es una candidata. Con `confirmar` candidatas
// seguidas a menos de radio_confirmar una de otra, el EKF arranca de nuevo desde ellas (así el
// ruido aislado no hace saltar a la torreta). Reemplaza a reiniciar_tras_fallos del EKF.
//
// Uso (cada cuadro):
//     seguimiento_cuadro(&s, &m, t);   // o (&s, NULL, t) sin detección
//     MpcBlanco b = {seguimiento_predecir_blanco, &s};
//
// Sin memoria dinámica: todo vive en Seguimiento.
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
} ModoSeguimiento;
// -------------------------------------------------------------
// Configuración (lo que cambia por perfil):
typedef struct {
    double t_prediccion;    // s que se sigue la predicción sin corregir, desde t_cert
    double deriva_max;      // rad que la referencia puede alejarse de psi_cert al predecir
    int confirmar;          // candidatas seguidas para (re)arrancar el EKF (1..SEG_CONFIRMAR_MAX)
    double radio_confirmar; // px: distancia máxima entre candidatas seguidas (a rad con la focal)
} ConfigSeguimiento;
// -------------------------------------------------------------
// Estado completo:
typedef struct {
    ConfigSeguimiento cfg;
    EKFPieza ekf;                          // el estimador (reiniciar_tras_fallos forzado a 0)
    ModoSeguimiento modo;
    int hay_cert;                          // 1 si alguna vez hubo certeza
    double psi_cert[2], t_cert;            // última dirección con certeza (rad) y su instante (s)
    double nis;                            // NIS de la detección del último cuadro (NaN si el EKF
                                           //   no la evaluó: sin detección, o arranque)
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
void seguimiento_iniciar(Seguimiento *s, const ConfigSeguimiento *cfg, const ConfigEKF *cfg_ekf,
                         const Geometria *geo);
// -------------------------------------------------------------
// Un cuadro en el instante t con la detección m, o m = NULL si no hubo (si m no es NULL, m->t = t).
// Devuelve 1 si la detección se usó (aceptada por el EKF o confirmando un arranque), 0 si no.
int seguimiento_cuadro(Seguimiento *s, const MedicionEKF *m, double t);
// -------------------------------------------------------------
// Predicción del horizonte para el MPC (firma de MpcPredecir); ctx es un const Seguimiento *.
// Según el modo: la del EKF, la del EKF recortada, o el blanco quieto en psi_cert.
void seguimiento_predecir_blanco(const void *ctx, double t0, double Ts, int n, double xi[][EKF_N],
                                 double P0[EKF_N * EKF_N]);

#ifdef __cplusplus
}
#endif

#endif /* SEGUIMIENTO_H */
