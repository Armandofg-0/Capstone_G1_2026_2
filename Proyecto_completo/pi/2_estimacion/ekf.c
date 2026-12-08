// ekf.c: EKF en la pieza (ver ekf.h).

// Ideas clave (en palabras simples): el EKF (filtro de Kalman extendido) es el "estimador" del blanco. Con
// cada detección de la cámara corrige su idea de hacia dónde está el blanco y cómo se mueve, y
// entre detecciones la extrapola con un modelo de movimiento (Singer). También sabe cuánto
// confía en su estimación (la matriz P) y rechaza detecciones que no calzan (la "puerta"). La
// dirección se guarda vista desde la base de la torreta, así que no cambia cuando la torreta
// gira; el giro solo entra al comparar con la imagen.
//
// Orden del archivo: álgebra auxiliar, configuración e inicio, predicción, arranque de dos puntos,
// rechazos y adaptación de phi_k, y corrección (ekf_corregir, el punto de entrada principal).
#include "ekf.h"

#include <math.h>
#include <string.h>

#include "singer_gen.h" // singer_FQ: F y Q de Singer de un eje (generado con sympy)

#define N EKF_N
#define IDX(r, c) ((r) * N + (c)) // elemento (fila r, columna c) de una matriz N x N por filas

// ==========================================================================================
// Funciones auxiliares (álgebra):
// -------------------------------------------------------------
// Producto C = A B con A (n x m) y B (m x p), matrices planas por filas.
static void mult(const double *A, const double *B, double *C, int n, int m, int p)
{
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < p; ++j) {
            double s = 0.0;
            for (int k = 0; k < m; ++k)
                s += A[i * m + k] * B[k * p + j];
            C[i * p + j] = s;
        }
}
// -------------------------------------------------------------
// Inversa de una simétrica definida positiva de 2x2.
// Devuelve 1 si se pudo invertir, 0 si es singular (o no es definida positiva).
static int invertir(const double S[4], double Si[4])
{
    const double det = S[0] * S[3] - S[1] * S[2];
    if (!(det > 0.0)) // también descarta NaN
        return 0;
    Si[0] = S[3] / det;
    Si[1] = -S[1] / det;
    Si[2] = -S[2] / det;
    Si[3] = S[0] / det;
    return 1;
}
// -------------------------------------------------------------
// Fuerza que P sea simétrica (promedia P con su transpuesta): los redondeos de la aritmética la
// van desarmando de a poco y una P no simétrica puede volver inestable al filtro.
static void simetrizar(double *P)
{
    for (int i = 0; i < N; ++i)
        for (int j = i + 1; j < N; ++j) // solo el triángulo superior; el inferior se copia
            P[IDX(i, j)] = P[IDX(j, i)] = 0.5 * (P[IDX(i, j)] + P[IDX(j, i)]);
}
// -------------------------------------------------------------
// Predicción de Kalman para un intervalo dt: x = F x y P = F P F^T + Q, con F y Q de Singer (6x6).
// Q se multiplica por phi_k: con phi_k > 1 el filtro admite maniobras más bruscas.
static void propagar(const EKFPieza *f, double dt, double xi[N], double P[N * N])
{
    // F y Q de un eje (3x3, estado [psi, psi_dot, psi_ddot]):
    double F1[9], Q1[9];
    singer_FQ(dt, f->cfg.tau_m, f->cfg.sigma_m, F1, Q1);

    // Los dos ejes son iguales e independientes: F = F1 (x) I2 y Q = phi_k Q1 (x) I2. La variable
    // a (0 = psi, 1 = psi_dot, 2 = psi_ddot) del eje j (0 = lambda, 1 = mu) está en la posición 2a + j.
    double F[N * N] = {0}, Q[N * N] = {0};
    for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
            for (int j = 0; j < 2; ++j) {
                F[IDX(2 * a + j, 2 * b + j)] = F1[3 * a + b];
                Q[IDX(2 * a + j, 2 * b + j)] = f->phi_k * Q1[3 * a + b];
            }

    double x[N], FP[N * N], Ft[N * N];
    mult(F, xi, x, N, N, 1); // x = F xi
    memcpy(xi, x, sizeof(x));
    mult(F, P, FP, N, N, N); // FP = F P
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j)
            Ft[IDX(i, j)] = F[IDX(j, i)]; // F^T
    mult(FP, Ft, P, N, N, N); // P = F P F^T
    for (int i = 0; i < N * N; ++i)
        P[i] += Q[i]; // + Q
}
// ==========================================================================================
// Configuración e inicio:
// -------------------------------------------------------------
// Configuración por defecto para 50 fps (banco de estrés del 2026-12-02: lazo EKF + MPC con
// blancos quietos, a velocidad constante, con maniobras de 1 a 12 rad/s^2, giros bruscos,
// saltos, oclusiones, detecciones perdidas y falsas; ver docs/DISENO.md, "Calibración del EKF a 50 fps").
ConfigEKF ekf_config_por_defecto(void)
{
    ConfigEKF c;
    memset(&c, 0, sizeof(c));
    // Modelo del blanco. Con sigma_m = 0,5 (el valor anterior), un blanco que maniobra a 5 rad/s^2
    // hacía rechazar detecciones y reiniciar el filtro una y otra vez (~20 reinicios en 6 s, cada
    // uno un frenado del MPC); con 4 y tau_m = 0,5 casi no se reinicia y sigue la maniobra a ~5 px.
    // A cambio, con el blanco quieto la estimación tiembla ~20 % más (1,4 px rms con 1 px de ruido).
    // Para un blanco que se sabe lento, bajar sigma_m (1 o 2).
    c.tau_m = 0.5;   // s
    c.sigma_m = 4.0; // rad/s^2
    c.sigma_q = 1e-3; // rad: incertidumbre de la pose medida (encoder)
    // Adaptación de Q (phi_k): con este sigma_m casi no actúa; phi_max de 16 a 256 no cambió nada.
    c.adaptativo = 1;
    c.ventana = 8; // cuadros (0,16 s a 50 fps)
    c.phi_max = 16.0;
    c.inflacion_fallo = 2.0;
    c.tope_inflacion = 4.0;
    // Lo que cuenta cuadros, escalado de 30 a 50 fps para conservar los tiempos:
    c.max_fallos = 17; // cuadros sin corregir antes de reiniciar (0,34 s; eran 10 a 30 fps)
    c.sigma_perdido = 0.5; // rad
    // Tras 3 cuadros sin corregir (60 ms), una detección fuera de la puerta reinicia el filtro desde
    // ella: con 2 el filtro se reengancha antes tras un giro brusco, pero se reinicia el doble de
    // veces sobre detecciones falsas; con 1, una sola detección falsa tras un cuadro perdido basta.
    c.reiniciar_tras_fallos = 3;
    return c;
}
// -------------------------------------------------------------
// Deja el filtro listo pero sin inicializar: arranca con las dos primeras detecciones.
void ekf_iniciar(EKFPieza *f, const ConfigEKF *cfg, const Geometria *geo)
{
    memset(f, 0, sizeof(*f)); // parte de cero
    f->cfg = *cfg; // copia de la configuración
    // La ventana del NIS tiene que caber en el buffer y tener al menos un elemento:
    if (f->cfg.ventana > EKF_VENTANA_MAX)
        f->cfg.ventana = EKF_VENTANA_MAX;
    if (f->cfg.ventana < 1)
        f->cfg.ventana = 1;
    f->geo = *geo;
    f->phi_k = 1.0; // Q nominal de Singer
}
// -------------------------------------------------------------
// Olvida el blanco (informe, "Sin detección"). La configuración se conserva.
void ekf_reiniciar(EKFPieza *f)
{
    memset(f->xi, 0, sizeof(f->xi));
    memset(f->P, 0, sizeof(f->P));
    f->inicializado = f->hay_pendiente = f->fallos = 0; // el próximo arranque pide dos detecciones
    f->phi_k = 1.0; // vuelve a la Q nominal
    f->hist_n = f->hist_pos = 0; // vacía la ventana del NIS
}
// ==========================================================================================
// Predicción:
// -------------------------------------------------------------
// Avanza el estado y su covarianza hasta el instante t con el modelo de Singer. Nunca retrocede:
// si t es anterior al estado, no hace nada.
void ekf_predecir(EKFPieza *f, double t)
{
    if (f->inicializado && t > f->t)
        propagar(f, t - f->t, f->xi, f->P);
    if (t > f->t || !f->inicializado) // sin inicializar solo se lleva la cuenta del tiempo
        f->t = t;
}
// -------------------------------------------------------------
// Estado predicho en t sin modificar el filtro (trabaja sobre copias de xi y P). Es lo que usa
// el controlador para predecir el blanco en cada nodo del horizonte.
void ekf_prediccion(const EKFPieza *f, double t, double xi[N], double P[N * N])
{
    memcpy(xi, f->xi, sizeof(f->xi)); // copias: el filtro no cambia
    memcpy(P, f->P, sizeof(f->P));
    if (f->inicializado && t > f->t)
        propagar(f, t - f->t, xi, P);
}
// -------------------------------------------------------------
// Avanza solo el estado: x = (F1 (x) I2) x, con F1 la transición de un eje (3x3). Sin covarianza.
static void avanzar_estado(const double F1[9], double x[N])
{
    double y[N];
    for (int a = 0; a < 3; ++a) // a = 0 psi, 1 psi_dot, 2 psi_ddot
        for (int j = 0; j < 2; ++j) // j = 0 lambda, 1 mu
            y[2 * a + j] = F1[3 * a] * x[j] + F1[3 * a + 1] * x[2 + j] + F1[3 * a + 2] * x[4 + j];
    memcpy(x, y, sizeof(y));
}
// -------------------------------------------------------------
// Predicción del horizonte para el MPC (firma de MpcPredecir). El nodo 0 se predice con su
// covarianza; los siguientes, solo el estado, con un paso fijo F(Ts) que se calcula una vez (la
// transición de Singer es exacta: F(a + b) = F(b) F(a), así que avanzar de a Ts da lo mismo que
// predecir cada nodo desde la estimación). Nodos anteriores a la estimación: la estimación.
// Sin inicializar, el blanco no está ubicado: P0 infinita, que el MPC traduce en MPC_SIN_BLANCO.
void ekf_predecir_blanco(const void *ctx, double t0, double Ts, int n, double xi[][N], double P0[N * N])
{
    const EKFPieza *f = ctx;
    if (!f->inicializado) {
        memset(xi, 0, (size_t)n * N * sizeof(double));
        memset(P0, 0, N * N * sizeof(double));
        for (int i = 0; i < N; ++i)
            P0[IDX(i, i)] = INFINITY; // sin estimación: incertidumbre infinita
        return;
    }
    ekf_prediccion(f, t0, xi[0], P0); // nodo 0, con covarianza
    double Fp[9], Qp[9]; // transición de un paso Ts (se calcula la primera vez que hace falta)
    int hay_Fp = 0;
    for (int i = 1; i < n; ++i) {
        const double t = t0 + i * Ts, t_ant = t0 + (i - 1) * Ts;
        if (!(t > f->t)) { // todavía antes de la estimación: la estimación
            memcpy(xi[i], f->xi, sizeof(f->xi));
        } else if (t_ant > f->t) { // el nodo anterior ya está predicho: un paso Ts
            if (!hay_Fp) {
                singer_FQ(Ts, f->cfg.tau_m, f->cfg.sigma_m, Fp, Qp);
                hay_Fp = 1;
            }
            memcpy(xi[i], xi[i - 1], sizeof(f->xi));
            avanzar_estado(Fp, xi[i]);
        } else { // primer nodo después de la estimación: desde ella, con su propio intervalo
            double F1[9], Q1[9];
            singer_FQ(t - f->t, f->cfg.tau_m, f->cfg.sigma_m, F1, Q1);
            memcpy(xi[i], f->xi, sizeof(f->xi));
            avanzar_estado(F1, xi[i]);
        }
    }
}
// -------------------------------------------------------------
// Proyecta la predicción del EKF a la imagen: píxel esperado s y su covarianza S (incluida la
// incertidumbre sigma de la detección). La percepción la usa para buscar el blanco solo en la
// zona probable (la "pista").
// Devuelve 1 si hay predicción, 0 si el EKF no está inicializado o el blanco queda detrás de la cámara.
int ekf_puerta_imagen(const EKFPieza *f, const Geometria *g, const double q[2], double t, double sigma,
                      double s[2], double S[4])
{
    if (!f->inicializado)
        return 0;
    double xi[N], P[N * N];
    ekf_prediccion(f, t, xi, P); // estado predicho en t
    if (!(geo_az(q, xi) > 0.0)) // el blanco queda detrás de la cámara: no hay píxel
        return 0;
    double Hq[4], Hpsi[4];
    geo_h(g, q, xi, s); // píxel esperado s = h(q, psi)
    geo_jacobianos(g, q, xi, Hq, Hpsi); // H_psi = dh/dpsi (H_q no se usa aquí)
    // S = H P H^T con H = [Hpsi 0 0]: solo entra el bloque de psi de P (las derivadas no
    // influyen en el píxel).
    for (int i = 0; i < 2; ++i)
        for (int k = 0; k < 2; ++k) {
            double a = 0.0;
            for (int r = 0; r < 2; ++r)
                for (int c = 0; c < 2; ++c)
                    a += Hpsi[2 * i + r] * P[IDX(r, c)] * Hpsi[2 * k + c];
            S[2 * i + k] = a;
        }
    S[0] += sigma * sigma; // + ruido de la detección (sigma^2 I)
    S[3] += sigma * sigma;
    return 1;
}
// ==========================================================================================
// Arranque de dos puntos:
// -------------------------------------------------------------
// Covarianza de psi que implica una sola medición (para el arranque): el error del píxel
// (R, con el término de pose) se lleva a ángulos con la inversa del jacobiano,
// P_psi = H_psi^-1 R H_psi^-T.
static void var_psi(const EKFPieza *f, const MedicionEKF *m, const double psi[2], double Ppsi[4])
{
    double Hq[4], Hp[4], Hi[4], R[4], T[4], Hit[4];
    geo_jacobianos(&f->geo, m->q, psi, Hq, Hp);
    // Inversa de H_psi (2x2; no tiene por qué ser simétrica, así que no se usa invertir):
    const double det = Hp[0] * Hp[3] - Hp[1] * Hp[2];
    Hi[0] = Hp[3] / det;
    Hi[1] = -Hp[1] / det;
    Hi[2] = -Hp[2] / det;
    Hi[3] = Hp[0] / det;
    // R = sigma^2 I + sigma_q^2 H_q H_q^T (ruido del píxel + error de la pose):
    const double s2 = m->sigma * m->sigma, q2 = f->cfg.sigma_q * f->cfg.sigma_q;
    R[0] = s2 + q2 * (Hq[0] * Hq[0] + Hq[1] * Hq[1]);
    R[1] = R[2] = q2 * (Hq[0] * Hq[2] + Hq[1] * Hq[3]);
    R[3] = s2 + q2 * (Hq[2] * Hq[2] + Hq[3] * Hq[3]);
    mult(Hi, R, T, 2, 2, 2); // T = H_psi^-1 R
    Hit[0] = Hi[0]; // H_psi^-T
    Hit[1] = Hi[2];
    Hit[2] = Hi[1];
    Hit[3] = Hi[3];
    mult(T, Hit, Ppsi, 2, 2, 2); // P_psi = T H_psi^-T
}
// -------------------------------------------------------------
// Arranque de dos puntos. La primera medición queda pendiente; con la segunda se fijan psi (la
// última), su velocidad por diferencias y sus covarianzas. La aceleración arranca en cero con la
// varianza estacionaria de Singer.
static void arrancar(EKFPieza *f, const MedicionEKF *m)
{
    // Dirección del blanco que implica esta medición (píxel -> psi) y su covarianza:
    double psi[2], Ppsi[4];
    geo_inversa(&f->geo, m->q, m->z, psi);
    var_psi(f, m, psi, Ppsi);

    // 1. Primera medición (o una segunda en el mismo instante): se guarda y se espera otra.
    const double dt = m->t - f->pend_t;
    if (!f->hay_pendiente || !(dt > 0.0)) {
        f->hay_pendiente = 1;
        f->pend_psi[0] = psi[0];
        f->pend_psi[1] = psi[1];
        f->pend_t = m->t;
        memcpy(f->pend_P, Ppsi, sizeof(Ppsi));
        return;
    }

    // 2. Segunda medición: estado y covarianza iniciales.
    memset(f->xi, 0, sizeof(f->xi)); // aceleración inicial nula
    memset(f->P, 0, sizeof(f->P));
    const double sm = f->cfg.sigma_m;
    for (int a = 0; a < 2; ++a) { // cada eje (lambda, mu)
        f->xi[a] = psi[a]; // posición: la última medición
        f->xi[2 + a] = (psi[a] - f->pend_psi[a]) / dt; // velocidad: diferencia entre las dos
        for (int b = 0; b < 2; ++b) {
            // Var(psi) = P_psi; Var(v) = (P_psi + P_pend)/dt^2; Cov(psi, v) = P_psi/dt.
            f->P[IDX(a, b)] = Ppsi[2 * a + b];
            f->P[IDX(2 + a, 2 + b)] = (Ppsi[2 * a + b] + f->pend_P[2 * a + b]) / (dt * dt);
            f->P[IDX(a, 2 + b)] = f->P[IDX(2 + b, a)] = Ppsi[2 * a + b] / dt;
        }
        f->P[IDX(4 + a, 4 + a)] = sm * sm; // aceleración: varianza estacionaria de Singer
    }
    f->inicializado = 1;
    f->hay_pendiente = 0;
    f->fallos = 0;
    f->t = m->t; // el estado corresponde a la segunda medición
}
// ==========================================================================================
// Rechazos y adaptación de phi_k:
// -------------------------------------------------------------
// Inflación de P de psi_dot y psi_ddot por un rechazo: el filtro confía menos en la velocidad y
// la aceleración que cree conocer. Tiene tope en tope_inflacion veces el prior de Singer
// ((sigma_m tau_m)^2 y sigma_m^2): sin tope, la inflación compuesta llegaba a cientos de
// rad^2/s^2 y la siguiente aceptación fijaba velocidades sin sentido. Todo el bloque se
// multiplica por un único factor en [1, inflacion_fallo], lo que conserva P definida positiva.
static void inflar(EKFPieza *f)
{
    const ConfigEKF *c = &f->cfg;
    const double sv2 = c->tope_inflacion * pow(c->sigma_m * c->tau_m, 2); // tope de Var(velocidad)
    const double sa2 = c->tope_inflacion * pow(c->sigma_m, 2); // tope de Var(aceleración)
    // Factor más grande que no pasa ningún tope:
    double fac = c->inflacion_fallo;
    for (int k = 0; k < 2; ++k) {
        const double pv = f->P[IDX(2 + k, 2 + k)], pa = f->P[IDX(4 + k, 4 + k)];
        if (pv > 0.0)
            fac = fmin(fac, sv2 / pv);
        if (pa > 0.0)
            fac = fmin(fac, sa2 / pa);
    }
    if (fac <= 1.0) // ya está en el tope: no cambia
        return;
    for (int i = 2; i < 6; ++i) // bloque de velocidades y aceleraciones (con sus correlaciones)
        for (int j = 2; j < 6; ++j)
            f->P[IDX(i, j)] *= fac;
}
// -------------------------------------------------------------
// Blanco perdido: la incertidumbre de psi supera la FOV. Con P así, la puerta chi^2 acepta
// cualquier detección y cada aceptación (que pone fallos = 0) fija velocidades sin sentido,
// así que el contador de fallos nunca llega a reiniciar el filtro: mejor volver a arrancar
// con dos puntos.
// Devuelve 1 si el blanco se da por perdido (nunca si sigma_perdido = 0).
static int perdido(const EKFPieza *f)
{
    const double s2 = f->cfg.sigma_perdido * f->cfg.sigma_perdido;
    return s2 > 0.0 && f->P[IDX(0, 0)] + f->P[IDX(1, 1)] > s2; // traza del bloque de psi
}
// -------------------------------------------------------------
// Cuenta un fallo y reinicia el filtro si son demasiados o si el blanco quedó perdido.
static void contar_fallo(EKFPieza *f)
{
    if (++f->fallos > f->cfg.max_fallos || perdido(f))
        ekf_reiniciar(f);
}
// -------------------------------------------------------------
// Rechazo de una medición: P de psi_dot y psi_ddot se infla (con tope) y, si es adaptativo,
// phi_k se duplica (evidencia de maniobra), sin pasar de phi_max.
static void rechazo(EKFPieza *f)
{
    inflar(f);
    if (f->cfg.adaptativo && (f->phi_k *= 2.0) > f->cfg.phi_max)
        f->phi_k = f->cfg.phi_max;
    contar_fallo(f);
}
// -------------------------------------------------------------
// Ajusta phi_k con la media del NIS de las últimas `ventana` mediciones aceptadas, normalizado por
// la media de la chi^2_2 truncada (1 = filtro bien calibrado):
//  - media > 3: el blanco se mueve más de lo que el modelo espera -> phi_k se duplica (hasta phi_max);
//  - media < 1: el modelo es demasiado holgado -> phi_k baja un 33 % (hasta 1).
static void adaptar(EKFPieza *f, double nis)
{
    if (!f->cfg.adaptativo)
        return;
    // Guarda el NIS normalizado en el buffer circular:
    const int v = f->cfg.ventana;
    f->hist_nis[f->hist_pos] = nis / EKF_NIS_REF_2;
    f->hist_pos = (f->hist_pos + 1) % v;
    if (f->hist_n < v)
        f->hist_n++;
    if (f->hist_n < v) // hasta llenar la ventana no se decide nada
        return;
    // Media de la ventana y ajuste:
    double s = 0.0;
    for (int i = 0; i < v; ++i)
        s += f->hist_nis[i];
    const double prom = s / v;
    if (prom > 3.0) {
        if ((f->phi_k *= 2.0) > f->cfg.phi_max)
            f->phi_k = f->cfg.phi_max;
    } else if (prom < 1.0 && (f->phi_k /= 1.5) < 1.0)
        f->phi_k = 1.0;
}
// ==========================================================================================
// Corrección:
// -------------------------------------------------------------
// Evaluación de una medición contra el estado predicho: lo que hace falta para decidir si pasa la
// puerta y, si pasa, para corregir.
typedef struct {
    int ok;          // 1 si S se pudo invertir
    double y[2];     // residuo (innovación) y = z - h(q, psi_hat) (px)
    double PHt[N * 2]; // P H^T (6x2), se reutiliza para la ganancia y la covarianza
    double Si[4];    // S^-1, con S = H P H^T + R
    double nis;      // y^T S^-1 y: qué tan "sorprendente" es la medición (INFINITY si !ok)
} Evaluacion;
// -------------------------------------------------------------
// Evalúa una medición sin aplicarla: predice lo que debería verse (h), calcula el residuo y,
// el jacobiano H, la covarianza de la innovación S y el NIS. Aquí está la parte "extendida" del
// filtro: h es no lineal y se linealiza alrededor del estado predicho.
static void evaluar(const EKFPieza *f, const MedicionEKF *m, Evaluacion *e)
{
    double s[2], Hq[4], Hp[4], H[2 * N], R[4], S[4];
    geo_h(&f->geo, m->q, f->xi, s); // píxel esperado
    geo_jacobianos(&f->geo, m->q, f->xi, Hq, Hp); // H_q = dh/dq y H_psi = dh/dpsi

    // 1. H = [H_psi 0 0] (2 x N), residuo y, y R con el término de pose: R = sigma^2 I + H_q Sigma_q H_q^T.
    const double s2 = m->sigma * m->sigma, q2 = f->cfg.sigma_q * f->cfg.sigma_q;
    memset(H, 0, sizeof(H)); // las derivadas de psi no entran a h
    for (int i = 0; i < 2; ++i) {
        H[i * N + 0] = Hp[2 * i];
        H[i * N + 1] = Hp[2 * i + 1];
        e->y[i] = m->z[i] - s[i];
        for (int j = 0; j < 2; ++j)
            R[2 * i + j] = (i == j ? s2 : 0.0) + q2 * (Hq[2 * i] * Hq[2 * j] + Hq[2 * i + 1] * Hq[2 * j + 1]);
    }

    // 2. P H^T y S = H P H^T + R:
    for (int i = 0; i < N; ++i)
        for (int k = 0; k < 2; ++k) {
            double a = 0.0;
            for (int j = 0; j < N; ++j)
                a += f->P[IDX(i, j)] * H[k * N + j];
            e->PHt[i * 2 + k] = a;
        }
    mult(H, e->PHt, S, 2, N, 2);
    for (int i = 0; i < 4; ++i)
        S[i] += R[i];

    // 3. NIS = y^T S^-1 y (infinito si S no se puede invertir, así nunca pasa la puerta):
    e->ok = invertir(S, e->Si);
    e->nis = INFINITY;
    if (e->ok)
        e->nis = e->y[0] * (e->Si[0] * e->y[0] + e->Si[1] * e->y[1])
                 + e->y[1] * (e->Si[2] * e->y[0] + e->Si[3] * e->y[1]);
}
// -------------------------------------------------------------
// Devuelve 1 si la medición es válida y su NIS no supera la puerta chi^2 al 99 %.
static int pasa_la_puerta(const Evaluacion *e)
{
    return e->ok && e->nis <= EKF_CHI2_2;
}
// -------------------------------------------------------------
// Corrección de Kalman con una medición que pasó la puerta, y ajuste de phi_k con su NIS.
static void aplicar(EKFPieza *f, const Evaluacion *e)
{
    // 1. Ganancia K = P H^T S^-1 (6x2) y estado x = x + K y:
    double K[N * 2];
    mult(e->PHt, e->Si, K, N, 2, 2);
    for (int i = 0; i < N; ++i)
        f->xi[i] += K[i * 2] * e->y[0] + K[i * 2 + 1] * e->y[1];

    // 2. Covarianza en forma estándar: P = (I - K H) P = P - K (P H^T)^T (= P - K S K^T). Con la
    // ganancia óptima es igual a la forma de Joseph, con una fracción de las operaciones (6x6x2 en
    // vez de varios productos 6x6x6). Se simetriza para que el redondeo no la desarme.
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j)
            f->P[IDX(i, j)] -= K[i * 2] * e->PHt[j * 2] + K[i * 2 + 1] * e->PHt[j * 2 + 1];
    simetrizar(f->P);

    // 3. Medición aceptada: se reinicia el contador de fallos y se adapta phi_k.
    f->fallos = 0;
    adaptar(f, e->nis);
}
// -------------------------------------------------------------
// Devuelve 1 si la medición cae fuera de la puerta chi^2_2 de la predicción en su instante (solo
// el píxel; una predicción detrás de la cámara también cuenta como fuera). No modifica el filtro.
static int fuera_de_la_puerta(const EKFPieza *f, const MedicionEKF *m)
{
    double s[2], S[4], Si[4];
    if (!ekf_puerta_imagen(f, &f->geo, m->q, m->t, m->sigma, s, S))
        return 1;
    S[1] = S[2] = 0.5 * (S[1] + S[2]); // simetriza S
    if (!invertir(S, Si))
        return 1;
    const double e0 = m->z[0] - s[0], e1 = m->z[1] - s[1]; // residuo
    const double nis = Si[0] * e0 * e0 + 2.0 * Si[1] * e0 * e1 + Si[3] * e1 * e1;
    return !(nis <= EKF_CHI2_2);
}
// -------------------------------------------------------------
// Corrige el filtro con una medición. Si no pasa la puerta, el rechazo sube phi_k (hipótesis de
// maniobra) y la misma medición se vuelve a evaluar una vez con ese phi_k, predicha desde el
// último posterior: si no, la medición que delató la maniobra se perdería y las siguientes, con
// la predicción cada vez más lejos, también (cascada de rechazos).
// Devuelve 1 si la medición se aceptó (las del arranque también cuentan), 0 si se rechazó.
int ekf_corregir(EKFPieza *f, const MedicionEKF *m, double *nis_out)
{
    if (nis_out)
        *nis_out = NAN; // sin NIS hasta que se evalúe (por ejemplo, en el arranque)

    // 1. Reaparición tras una pérdida (docs/reaparicion_plan.md): si el filtro venía sin corregir y
    // la medición cae fuera de la puerta de la predicción, el blanco no está donde se lo esperaba
    // y se arranca de nuevo desde la medición.
    if (f->inicializado && f->cfg.reiniciar_tras_fallos > 0 && f->fallos >= f->cfg.reiniciar_tras_fallos
        && fuera_de_la_puerta(f, m))
        ekf_reiniciar(f);

    // 2. Sin inicializar: la medición sirve para el arranque de dos puntos.
    if (!f->inicializado) {
        arrancar(f, m);
        return 1;
    }

    // 3. Predicción hasta la medición, evaluación y puerta. Si pasa, se corrige.
    const EKFPieza previo = *f; // copia del posterior anterior, por si hay que reintentar
    ekf_predecir(f, m->t);
    Evaluacion e;
    evaluar(f, m, &e);
    if (nis_out)
        *nis_out = e.nis;
    if (pasa_la_puerta(&e)) {
        aplicar(f, &e);
        return 1;
    }

    // 4. Rechazo. Si phi_k no subió (no es adaptativo o ya está en phi_max) o el filtro se
    // reinició, no hay nada que reintentar.
    rechazo(f);
    if (!f->inicializado || f->phi_k <= previo.phi_k)
        return 0;

    // 5. Reintento con el phi_k nuevo desde el posterior anterior (conserva el conteo de fallos):
    // la predicción con más Q tiene una puerta más ancha.
    const int fallos = f->fallos;
    const double phi = f->phi_k;
    *f = previo;
    f->phi_k = phi;
    f->fallos = fallos;
    ekf_predecir(f, m->t);
    evaluar(f, m, &e);
    if (pasa_la_puerta(&e)) {
        if (nis_out)
            *nis_out = e.nis;
        aplicar(f, &e);
        return 1;
    }
    inflar(f); // tampoco pasa: queda el estado predicho, con P inflada como en un rechazo
    return 0;
}
// -------------------------------------------------------------
// Sin detección: solo predicción (informe: "se predice sin corregir"); tras max_fallos, o si
// el blanco quedó perdido, se reinicia el filtro.
void ekf_sin_medicion(EKFPieza *f, double t)
{
    // Sin inicializar: si había una primera medición del arranque esperando, también caduca.
    if (!f->inicializado) {
        if (f->hay_pendiente && ++f->fallos > f->cfg.max_fallos)
            ekf_reiniciar(f);
        return;
    }
    ekf_predecir(f, t);
    contar_fallo(f);
}
