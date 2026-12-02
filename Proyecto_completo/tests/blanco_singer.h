// Predicción del blanco con el modelo de Singer, lista para conectar al MPC (MpcBlanco).
//
// Cada ángulo de psi = [lambda; mu] sigue un modelo de Singer independiente: la aceleración del
// blanco es un proceso aleatorio que tiende a volver a cero (Ornstein-Uhlenbeck) con constante de
// tiempo tau_m y desviación estacionaria sigma_m. Intuitivamente: el blanco mantiene su
// aceleración un rato (del orden de tau_m) y después la va olvidando.
//
// La transición es exacta para un intervalo cualquiera (singer_gen.h):
//     xi(t) = F(t - t0) xi(t0),   P(t) = F P F^T + phi Q(t - t0),
// con F = F1 (x) I2 y Q = Q1 (x) I2 sobre xi = [lambda, mu, lambda_dot, mu_dot, lambda_ddot, mu_ddot].
// F1 y Q1 son las matrices 3x3 de un solo eje; el producto de Kronecker (x) I2 las repite para
// los dos ejes, que no se acoplan.
//
// Uso:
//     BlancoSinger s = {t0, {...xi...}, {...P...}, tau_m, sigma_m, 1.0};
//     MpcBlanco b = {blanco_singer_predecir, &s};
// Es el blanco ideal de las pruebas del MPC (una estimación fija, sin estimador). Con el EKF de
// pi/2_estimacion/ se usa ekf_predecir_blanco en su lugar.
#ifndef BLANCO_SINGER_H
#define BLANCO_SINGER_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double t0;               // instante de la estimación (s)
    double xi[6], P[36];     // estimación y su covarianza en t0 (P es 6x6, por filas)
    double tau_m, sigma_m;   // Singer: constante de tiempo (s) y desviación de la aceleración (rad/s^2)
    double phi;              // factor que escala el ruido Q (1 = el modelo tal cual)
} BlancoSinger;

// Predice el blanco en el instante t. P puede ser NULL (solo el estado). Para t <= t0 devuelve la
// estimación sin propagar.
void blanco_singer_en(const BlancoSinger *s, double t, double xi[6], double P[36]);

// Predicción del horizonte con la firma de MpcPredecir (pi/3_control/mpc.h); ctx es un const BlancoSinger *.
// xi[i] = xi(t0 + i Ts) para i = 0..n-1 y P0 = P(t0).
void blanco_singer_predecir(const void *ctx, double t0, double Ts, int n, double xi[][6], double P0[36]);

#ifdef __cplusplus
}
#endif

#endif /* BLANCO_SINGER_H */
