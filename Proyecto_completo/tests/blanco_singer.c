// Predicción de Singer del blanco (ver blanco_singer.h).
#include "blanco_singer.h"

#include <string.h>

#include "singer_gen.h" // singer_FQ: matrices de transición y ruido de un eje (generado)

#define N 6 // largo del estado del blanco

//---------------------------------------------------------------------------
// Lleva la estimación del instante t0 al instante t: xi(t) = F xi(t0) y, si P no es NULL,
// P(t) = F P F^T + phi Q.
void blanco_singer_en(const BlancoSinger *s, double t, double xi[N], double P[N * N])
{
    // Si t no es posterior a la estimación (o es NaN), no hay nada que propagar:
    if (!(t > s->t0)) {
        memcpy(xi, s->xi, sizeof(s->xi));
        if (P)
            memcpy(P, s->P, sizeof(s->P));
        return;
    }

    // Matrices de los dos ejes a partir de las de un eje. El estado intercala los ejes:
    // la variable a (0 = psi, 1 = psi_dot, 2 = psi_ddot) del eje j está en la posición 2a + j.
    // Así, F = F1 (x) I2 y Q = phi Q1 (x) I2.
    double F1[9], Q1[9], F[N * N] = {0}, Q[N * N] = {0};
    singer_FQ(t - s->t0, s->tau_m, s->sigma_m, F1, Q1); // transición y ruido de un eje en t - t0
    for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
            for (int j = 0; j < 2; ++j) {
                F[(2 * a + j) * N + 2 * b + j] = F1[3 * a + b];
                Q[(2 * a + j) * N + 2 * b + j] = s->phi * Q1[3 * a + b];
            }

    // Estado predicho: xi = F x0.
    for (int i = 0; i < N; ++i) {
        double v = 0.0;
        for (int k = 0; k < N; ++k)
            v += F[i * N + k] * s->xi[k];
        xi[i] = v;
    }
    if (!P)
        return;
    // Covarianza predicha: P = F P0 F^T + Q (FP = F P0 es auxiliar).
    double FP[N * N];
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j) {
            double v = 0.0;
            for (int k = 0; k < N; ++k)
                v += F[i * N + k] * s->P[k * N + j];
            FP[i * N + j] = v;
        }
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j) {
            double v = 0.0;
            for (int k = 0; k < N; ++k)
                v += FP[i * N + k] * F[j * N + k];
            P[i * N + j] = v + Q[i * N + j];
        }
}
//---------------------------------------------------------------------------
// Horizonte para el MPC: el nodo 0 con covarianza y los demás solo el estado.
void blanco_singer_predecir(const void *ctx, double t0, double Ts, int n, double xi[][N], double P0[N * N])
{
    const BlancoSinger *s = ctx;
    blanco_singer_en(s, t0, xi[0], P0);
    for (int i = 1; i < n; ++i)
        blanco_singer_en(s, t0 + i * Ts, xi[i], NULL);
}
