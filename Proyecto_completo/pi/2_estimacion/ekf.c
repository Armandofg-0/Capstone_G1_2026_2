// ekf.c: EKF en la pieza (ver ekf.h).

// El EKF (filtro de Kalman extendido) es el "estimador" del blanco. Con
// cada detección de la cámara corrige su idea de hacia dónde está el blanco y cómo se mueve, y
// entre detecciones la extrapola con un modelo de movimiento (Singer). También sabe cuánto
// confía en su estimación (la matriz P) y rechaza detecciones que no calzan (umbral de aceptación). La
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
// C[fila][col] = suma de cada elemento "k" del producto fila-columna: A[fila][k] * B[k][col]
static void multiplicar_matrices(const double *A, const double *B, double *C, int n, int m, int p)
{
    for (int fila = 0; fila < n; ++fila)
        for (int col = 0; col < p; ++col) {
            double suma = 0.0;
            for (int k = 0; k < m; ++k)
                suma += A[fila * m + k] * B[k * p + col];
            C[fila * p + col] = suma;
        }
}
// -------------------------------------------------------------
// Inversa de una simétrica definida positiva de 2x2 (Se usa en la covarianza de innovación S).
//   Recordemos: 
//   - Simétrica: M = M^T  (M[1] == M[2]).
//   - Definida positiva en este caso (hay más criterios): det > 0.
//   Toda covarianza válida cumple con esto y eso garantiza que sea invertible.
// Devuelve 1 si se pudo invertir, 0 si es singular (o no es definida positiva).
static int invertir_matriz(const double M[4], double M_inv[4])
{
    const double det = M[0] * M[3] - M[1] * M[2];
    if (!(det > 0.0)) // también descarta NaN
        return 0;
    M_inv[0] = M[3] / det;
    M_inv[1] = -M[1] / det;
    M_inv[2] = -M[2] / det;
    M_inv[3] = M[0] / det;
    return 1;
}
// -------------------------------------------------------------
// Fuerza que una matriz N x N sea simétrica (se usa en la covarianza P).
//   Recordemos:
//   - Simétrica: M = M^T, es decir M[fila][col] == M[col][fila].
//   - Simetrizar: M = (M + M^T) / 2, cada par de elementos "en espejo" se reemplaza por su promedio.
//   La P teórica es simétrica, pero los redondeos de la aritmética la van desarmando de a poco
//   y una P no simétrica puede volver inestable al filtro.
static void simetrizar_matriz(double *M)
{
    for (int fila = 0; fila < N; ++fila)
        for (int col = fila + 1; col < N; ++col) { // Se asegura col > fila (elementos sobre la diagonal)
            const double promedio = 0.5 * (M[IDX(fila, col)] + M[IDX(col, fila)]);
            M[IDX(fila, col)] = promedio; // triángulo superior
            M[IDX(col, fila)] = promedio; // su espejo en el triángulo inferior
        }
}
// -------------------------------------------------------------
// Predicción de Kalman: mueve el estado x y su covarianza P un intervalo dt, sin medición.
//   Recordemos:
//   - F (transición): cómo evoluciona el estado en dt si nada lo perturba -> x = F x.
//   - Q (ruido de proceso): incertidumbre que se agrega en dt porque el blanco puede maniobrar.
//   - P = F P F^T + Q: Incertidumbre de la predicción propia del estado.
//   F y Q salen del modelo de Singer.
static void propagar(const EKFPieza *f, double dt, double x[N], double P[N * N])
{
    // F y Q de un solo eje (3x3, estado del eje [psi, psi_dot, psi_ddot]):
    double F_eje[9], Q_eje[9];
    singer_FQ(dt, f->cfg.tau_m, f->cfg.sigma_m, F_eje, Q_eje); // Genera las matrices con la estructura del paper.

    // Los dos ejes (lambda y mu) son iguales e independientes, así que la F y Q completas (6x6) se
    // arman copiando F_eje y Q_eje en ambos ejes (F = F_eje (x) I2, Q = phi_k Q_eje (x) I2).
    // El estado completo va intercalado: [lambda, mu, lambda_dot, mu_dot, lambda_ddot, mu_ddot],
    // es decir, la variable "var" (0 = psi, 1 = psi_dot, 2 = psi_ddot) del eje "eje"
    // (0 = lambda, 1 = mu) está en la posición 2*var + eje.
    double F[N * N] = {0}, Q[N * N] = {0}; // en 0: así los cruces lambda-mu quedan nulos (independientes)
    for (int var_fila = 0; var_fila < 3; ++var_fila) // recorre cada elemento (var_fila, var_col)
        for (int var_col = 0; var_col < 3; ++var_col)// de las matrices 3x3 de un eje...
            for (int eje = 0; eje < 2; ++eje) {      // y lo copia en ambos ejes (el "(x) I2")
                // Posición en la 6x6 según el intercalado 2*var + eje (fila y columna del mismo eje):
                const int fila = 2 * var_fila + eje, col = 2 * var_col + eje;
                F[IDX(fila, col)] = F_eje[3 * var_fila + var_col];              // F = F_eje (x) I2
                Q[IDX(fila, col)] = f->phi_k * Q_eje[3 * var_fila + var_col];   // Q = phi_k Q_eje (x) I2
            }

    // Estado: x = F x
    double x_nuevo[N];
    multiplicar_matrices(F, x, x_nuevo, N, N, 1);
    // Copia el resultado de vuelta en x:
    memcpy(x, x_nuevo, sizeof(x_nuevo));

    // Covarianza: P = F P F^T + Q.
    double FP[N * N], F_T[N * N];
    multiplicar_matrices(F, P, FP, N, N, N); // FP = F P
    for (int fila = 0; fila < N; ++fila)
        for (int col = 0; col < N; ++col)
            F_T[IDX(fila, col)] = F[IDX(col, fila)]; // F_T = F^T
    multiplicar_matrices(FP, F_T, P, N, N, N); // P = F P F^T
    for (int k = 0; k < N * N; ++k)
        P[k] += Q[k]; // P += Q (suma elemento a elemento)
}
// ==========================================================================================
// Configuración e inicio:
// -------------------------------------------------------------
// Configuración por defecto del EKF para 50 fps (calibración empírica)
//   Recordemos:
//   - Modelo del blanco (Singer): tau_m y sigma_m describen cuán bruscas son sus maniobras.
//   - Adaptación (phi_k): escala Q según qué tan bien calzan las mediciones con la predicción.
//   - Fallos: cuadros sin corregir; al acumular muchos, el filtro se reinicia.
//   Los parámetros que cuentan cuadros dependen de los fps: a otra tasa hay que escalarlos.
ConfigEKF ekf_config_por_defecto(void)
{
    ConfigEKF c;
    memset(&c, 0, sizeof(c)); // todo en 0 antes de asignar

    // Modelo del blanco. sigma_m alto sigue maniobras bruscas sin reiniciar, a cambio de que la
    // estimación tiemble algo más con el blanco quieto. Para un blanco lento, bajarlo (1 o 2).
    c.tau_m = 0.5;    // s: tiempo de correlación de la aceleración
    c.sigma_m = 4.0;  // rad/s^2: desviación de la aceleración
    c.sigma_q = 1e-3; // rad: incertidumbre de la pose medida de la torreta (encoder)

    // Adaptación de Q (con este sigma_m casi no actúa).
    c.adaptativo = 1;        // 1: phi_k se ajusta según el NIS
    c.ventana = 8;           // cuadros promediados para ajustar phi_k (0,16 s)
    c.phi_max = 16.0;        // tope de phi_k
    c.inflacion_fallo = 2.0; // factor de P de psi_dot y psi_ddot al rechazar una medición
    c.tope_inflacion = 4.0;  // tope de esa inflación (múltiplos de la varianza de Singer)

    // Fallos y reinicio.
    c.max_fallos = 17;           // cuadros sin corregir antes de reiniciar (0,34 s)
    c.sigma_perdido = 0.5;       // rad: sigma de psi sobre la cual el blanco se da por perdido
    return c;
}
// -------------------------------------------------------------
// Prepara el filtro para usarse, pero sin estimación todavía (inicializado = 0).
void ekf_iniciar(EKFPieza *f, const ConfigEKF *cfg, const Geometria *geo)
{
    memset(f, 0, sizeof(*f)); // todo en 0: estado, P, contadores, historial del NIS e inicializado
    f->cfg = *cfg;

    // Ventana del NIS acotada a [1, EKF_VENTANA_MAX]: hist_nis es un arreglo fijo de ese tamaño y
    // promediar 0 elementos dividiría por cero.
    if (f->cfg.ventana > EKF_VENTANA_MAX)
        f->cfg.ventana = EKF_VENTANA_MAX;
    if (f->cfg.ventana < 1)
        f->cfg.ventana = 1;

    f->geo = *geo;   // intrínsecos de la cámara, para proyectar la dirección a la imagen (h)
    f->phi_k = 1.0;  // sin adaptación todavía: Q nominal de Singer
}
// -------------------------------------------------------------
// Olvida el blanco ("Sin detección"). La configuración se conserva.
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
// Propaga un paso el estado y su covarianza hasta el instante t con el modelo de Singer. Nunca retrocede:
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
// el controlador para predecir el blanco al inicio del horizonte.
void ekf_prediccion(const EKFPieza *f, double t, double xi[N], double P[N * N])
{   // copias: el filtro no cambia
    memcpy(xi, f->xi, sizeof(f->xi)); 
    memcpy(P, f->P, sizeof(f->P));
    // Se propaga esta copia para el MPC:
    if (f->inicializado && t > f->t)
        propagar(f, t - f->t, xi, P);
}
// -------------------------------------------------------------
// Propaga solo el estado, x = F x, sin covarianza (para los nodos del horizonte del MPC).
// Es el "x = F x" de propagar, pero sin armar la F de 6x6: como F = F_eje (x) I2, cada variable
// solo depende de las tres del mismo eje, así que se multiplica directo con F_eje (3x3).
static void avanzar_estado(const double F_eje[9], double x[N])
{
    double x_nuevo[N];
    for (int var = 0; var < 3; ++var)      // var = 0 psi, 1 psi_dot, 2 psi_ddot
        for (int eje = 0; eje < 2; ++eje)  // eje = 0 lambda, 1 mu
            // Por el intercalado, las 3 variables del eje están en x[eje], x[2 + eje] y x[4 + eje].
            x_nuevo[2 * var + eje] = F_eje[3 * var + 0] * x[0 + eje]   // psi
                                   + F_eje[3 * var + 1] * x[2 + eje]   // psi_dot
                                   + F_eje[3 * var + 2] * x[4 + eje];  // psi_ddot
    memcpy(x, x_nuevo, sizeof(x_nuevo));
}
// -------------------------------------------------------------
// Predicción del horizonte para el MPC: estado del blanco en los n nodos: t0 + nodo*Ts.
//   Recordemos:
//   - Solo el nodo 0 lleva covarianza (P0); los demás, solo estado (avanzar_estado).
//   - Cada nodo se obtiene del anterior con un paso de Ts, porque avanzar a y luego b equivale a avanzar 
//     a + b, es decir: F(a + b) = F(b) F(a), y así F(Ts) se calcula una sola vez.
//   - Sin inicializar, el blanco no está ubicado: P0 infinita, que el MPC traduce en MPC_SIN_BLANCO.
void ekf_predecir_blanco(const void *ctx, double t0, double Ts, int n, double xi[][N], double P0[N * N])
{
    const EKFPieza *f = ctx; // ctx genérico

    if (!f->inicializado) { // sin estimación: estados en 0 e incertidumbre infinita
        memset(xi, 0, (size_t)n * N * sizeof(double));
        memset(P0, 0, N * N * sizeof(double));
        for (int k = 0; k < N; ++k)
            P0[IDX(k, k)] = INFINITY;
        return;
    }

    ekf_prediccion(f, t0, xi[0], P0); // nodo 0, con covarianza

    double F_paso[9], Q_paso[9]; // transición de un paso Ts (Q_paso no se usa pero igual singer_FQ la pide)
    int hay_F_paso = 0;          // se calcula recién cuando un nodo la necesita
    for (int nodo = 1; nodo < n; ++nodo) {
        const double t = t0 + nodo * Ts, t_anterior = t0 + (nodo - 1) * Ts;
        if (!(t > f->t)) {
            // Nodo anterior a la estimación (no se predice hacia atrás): la estimación tal cual.
            memcpy(xi[nodo], f->xi, sizeof(f->xi));
        } else if (t_anterior > f->t) {
            // El nodo anterior ya está predicho: un paso Ts desde él.
            if (!hay_F_paso) {
                singer_FQ(Ts, f->cfg.tau_m, f->cfg.sigma_m, F_paso, Q_paso);
                hay_F_paso = 1;
            }
            memcpy(xi[nodo], xi[nodo - 1], sizeof(f->xi));
            avanzar_estado(F_paso, xi[nodo]);
        } else {
            // Primer nodo después de la estimación: desde ella, con su intervalo t - f->t (<= Ts).
            double F_eje[9], Q_eje[9]; // Q_eje no se usa
            singer_FQ(t - f->t, f->cfg.tau_m, f->cfg.sigma_m, F_eje, Q_eje);
            memcpy(xi[nodo], f->xi, sizeof(f->xi));
            avanzar_estado(F_eje, xi[nodo]);
        }
    }
}
// -------------------------------------------------------------
// Proyecta la predicción del EKF a la imagen: píxel esperado s y su covarianza S. La percepción
// la usa para buscar el blanco solo en la zona probable (elipse centrada en s con forma S).
//   Recordemos:
//   - h(q, psi): proyecta la dirección del blanco psi al píxel, dada la pose q de la torreta.
//   - H_psi = dh/dpsi: linealiza h para llevar la incertidumbre de psi (P) al píxel.
//   - S = H P H^T + sigma^2 I: incertidumbre del píxel predicho más el ruido de la detección.
// Devuelve 1 si hay predicción, 0 si el EKF no está inicializado o el blanco queda detrás de la cámara.
int ekf_umbral_imagen(const EKFPieza *f, const Geometria *g, const double q[2], double t, double sigma,
                      double s[2], double S[4])
{
    if (!f->inicializado)
        return 0;

    double xi[N], P[N * N];
    ekf_prediccion(f, t, xi, P); // estado y covarianza predichos en t (copias)
    if (!(geo_az(q, xi) > 0.0))  // el blanco queda detrás de la cámara: no hay píxel
        return 0;

    double H_q[4], H_psi[4];
    geo_h(g, q, xi, s); // píxel esperado s = h(q, psi)
    geo_jacobianos(g, q, xi, H_q, H_psi); // H_psi = dh/dpsi (H_q no se usa aquí)

    // S = H P H^T con H = [H_psi 0 0]: solo entra el bloque 2x2 de psi de P (posiciones 0-1),
    // porque las derivadas no influyen en el píxel. Por eso basta un producto 2x2 explícito.
    for (int fila = 0; fila < 2; ++fila)
        for (int col = 0; col < 2; ++col) {
            double suma = 0.0;
            for (int k1 = 0; k1 < 2; ++k1)
                for (int k2 = 0; k2 < 2; ++k2)
                    suma += H_psi[2 * fila + k1] * P[IDX(k1, k2)] * H_psi[2 * col + k2];
            S[2 * fila + col] = suma;
        }
    S[0] += sigma * sigma; // + sigma^2 I (solo la diagonal)
    S[3] += sigma * sigma;
    return 1;
}
// ==========================================================================================
// Arranque de dos puntos:
// -------------------------------------------------------------
// Covarianza de psi de una sola medición, para armar la P inicial en el arranque: lleva la
// incertidumbre del píxel (R) a ángulos [2] con la inversa de H_psi[1], P_psi = H_psi^-1 R H_psi^-T [3].
static void var_psi(const EKFPieza *f, const MedicionEKF *m, const double psi[2], double P_psi[4])
{
    double H_q[4], H_psi[4];
    geo_jacobianos(&f->geo, m->q, psi, H_q, H_psi);

    //1) H_psi^-1 (no tiene por qué ser simétrica, así que no se usa invertir_matriz):
    double H_psi_inv[4];
    const double det = H_psi[0] * H_psi[3] - H_psi[1] * H_psi[2];
    H_psi_inv[0] = H_psi[3] / det;
    H_psi_inv[1] = -H_psi[1] / det;
    H_psi_inv[2] = -H_psi[2] / det;
    H_psi_inv[3] = H_psi[0] / det;

    //2) R = sigma^2 I + sigma_q^2 H_q H_q^T (ruido del píxel + error de la pose llevado al píxel):
    double R[4];
    const double sigma2 = m->sigma * m->sigma, sigma_q2 = f->cfg.sigma_q * f->cfg.sigma_q;
    R[0] = sigma2 + sigma_q2 * (H_q[0] * H_q[0] + H_q[1] * H_q[1]);
    R[1] = R[2] = sigma_q2 * (H_q[0] * H_q[2] + H_q[1] * H_q[3]); // simétrica
    R[3] = sigma2 + sigma_q2 * (H_q[2] * H_q[2] + H_q[3] * H_q[3]);

    //3) P_psi = H_psi^-1 R H_psi^-T:
    double T[4], H_psi_inv_T[4];
    multiplicar_matrices(H_psi_inv, R, T, 2, 2, 2); // T = H_psi^-1 R
    H_psi_inv_T[0] = H_psi_inv[0];                  // H_psi^-T (transpuesta: se cruzan [1] y [2])
    H_psi_inv_T[1] = H_psi_inv[2];
    H_psi_inv_T[2] = H_psi_inv[1];
    H_psi_inv_T[3] = H_psi_inv[3];
    multiplicar_matrices(T, H_psi_inv_T, P_psi, 2, 2, 2); // P_psi = T H_psi^-T
}
// -------------------------------------------------------------
// Arranque de dos puntos: inicializa el estado y P con dos mediciones (con una sola se conoce la
// dirección, pero no la velocidad).
//   Recordemos:
//   - Posición: psi de la última medición, con varianza P_psi.
//   - Velocidad: (psi_2 - psi_1) / dt; su varianza suma los errores de ambas, dividido por dt^2.
//   - Aceleración: 0, con la varianza estacionaria de Singer (sigma_m^2).
static void arrancar(EKFPieza *f, const MedicionEKF *m)
{
    double psi[2], P_psi[4];
    geo_inversa(&f->geo, m->q, m->z, psi); // Dirección del blanco que logra esta medición (píxel -> psi)
    var_psi(f, m, psi, P_psi); // y su covarianza

    // 1. Primera medición (o una segunda en el mismo instante): se guarda y se espera otra.
    const double dt = m->t - f->pend_t;
    if (!f->hay_pendiente || !(dt > 0.0)) {
        f->hay_pendiente = 1;
        f->pend_psi[0] = psi[0];
        f->pend_psi[1] = psi[1];
        f->pend_t = m->t;
        memcpy(f->pend_P, P_psi, sizeof(P_psi));
        return;
    }

    // 2. Segunda medición: estado y covarianza iniciales (posiciones 2*var + eje del intercalado).
    memset(f->xi, 0, sizeof(f->xi)); // en 0: la aceleración arranca nula
    memset(f->P, 0, sizeof(f->P));
    const double sigma_m = f->cfg.sigma_m; // desviación de la aceleración de Singer
    for (int eje_fila = 0; eje_fila < 2; ++eje_fila) { // eje = 0 lambda, 1 mu
        f->xi[eje_fila] = psi[eje_fila]; // posición
        f->xi[2 + eje_fila] = (psi[eje_fila] - f->pend_psi[eje_fila]) / dt; // velocidad
        for (int eje_col = 0; eje_col < 2; ++eje_col) { // incluye el cruce lambda-mu de P_psi
            const int k = 2 * eje_fila + eje_col; // elemento (eje_fila, eje_col) de las 2x2
            f->P[IDX(eje_fila, eje_col)] = P_psi[k]; // Var(psi)
            f->P[IDX(2 + eje_fila, 2 + eje_col)] = (P_psi[k] + f->pend_P[k]) / (dt * dt); // Var(v)
            f->P[IDX(eje_fila, 2 + eje_col)] = P_psi[k] / dt; // Cov(psi, v)
            f->P[IDX(2 + eje_col, eje_fila)] = P_psi[k] / dt; // su espejo
        }
        f->P[IDX(4 + eje_fila, 4 + eje_fila)] = sigma_m * sigma_m; // Var(aceleración)
    }
    f->inicializado = 1;
    f->hay_pendiente = 0;
    f->fallos = 0;
    f->t = m->t; // el estado corresponde a la segunda medición
}
// ==========================================================================================
// Rechazos y adaptación de phi_k:
// -------------------------------------------------------------
// Infla P de velocidad y aceleración tras un rechazo: el filtro confía menos en el movimiento que
// cree conocer y acepta mediciones más lejanas, para recuperar al blanco si maniobró.
// Pasos: topes de varianza, mayor factor que los respeta y escalado del bloque.
static void inflar(EKFPieza *f)
{
    const ConfigEKF *cfg = &f->cfg;
    // Topes de varianza: "tope_inflacion" veces la escala que da Singer a cada variable (ver pdf)
    const double tope_var_v = cfg->tope_inflacion * pow(cfg->sigma_m * cfg->tau_m, 2); // velocidad
    const double tope_var_a = cfg->tope_inflacion * pow(cfg->sigma_m, 2); // aceleración

    // Factor más grande que no hace pasar ninguna varianza de su tope:
    double factor = cfg->inflacion_fallo;
    for (int eje = 0; eje < 2; ++eje) {
        const double var_v = f->P[IDX(2 + eje, 2 + eje)], var_a = f->P[IDX(4 + eje, 4 + eje)];
        if (var_v > 0.0)
            factor = fmin(factor, tope_var_v / var_v);
        if (var_a > 0.0)
            factor = fmin(factor, tope_var_a / var_a);
    }
    if (factor <= 1.0) // ya está en el tope: no cambia
        return;

    for (int fila = 2; fila < N; ++fila) // bloque 4x4 de velocidades y aceleraciones (posiciones 2-5)
        for (int col = 2; col < N; ++col)
            f->P[IDX(fila, col)] *= factor;
}
// -------------------------------------------------------------
// Blanco perdido: la incertidumbre de psi supera sigma_perdido (0,5 rad ~ media imagen de ancho).
// Con un P tan grande es mejor volver a arrancar con dos puntos. Devuelve 1 si el blanco se da por 
// perdido (nunca si sigma_perdido = 0).
static int perdido(const EKFPieza *f)
{
    if (f->cfg.sigma_perdido <= 0.0) // criterio desactivado
        return 0;
    const double var_psi = f->P[IDX(0, 0)] + f->P[IDX(1, 1)]; // Var(lambda) + Var(mu)
    return var_psi > f->cfg.sigma_perdido * f->cfg.sigma_perdido; // 1: perdido
}
// -------------------------------------------------------------
// Cuenta un fallo y reinicia el filtro si son demasiados o si el blanco quedó perdido.
static void contar_fallo(EKFPieza *f)
{
    if (++f->fallos > f->cfg.max_fallos || perdido(f))
        ekf_reiniciar(f);
}
// -------------------------------------------------------------
// Rechazo de una medición: P de psi_dot y psi_ddot se infla y, si es adaptativo,
// phi_k se duplica, sin pasarse de phi_max.
static void rechazo(EKFPieza *f)
{
    inflar(f);
    if (f->cfg.adaptativo && (f->phi_k *= 2.0) > f->cfg.phi_max)
        f->phi_k = f->cfg.phi_max;
    contar_fallo(f);
}
// -------------------------------------------------------------
// Ajusta phi_k (escala de Q) con la media del NIS de las últimas "ventana" mediciones aceptadas.
//   Recordemos:
//   - NIS = y^T S^-1 y: qué tan lejos cayó la medición respecto de lo que el filtro esperaba.
//   - Cada NIS se divide por EKF_NIS_REF_2, su media esperada si el filtro está bien calibrado.
//     Así la media de la ventana dice cuántas veces más lejos caen las mediciones de lo esperado:
//     1 = lo esperado, 3 = el triple.
//   - Media > 3: errores mucho mayores que lo previsto (Q chica) -> phi_k x2 (hasta phi_max).
//   - Media < 1: errores menores que lo previsto (Q de más) -> phi_k / 1,5 (hasta 1).
//   - Entre 1 y 3 no se toca: margen para no subir y bajar phi_k por ruido.
static void adaptar(EKFPieza *f, double nis)
{
    if (!f->cfg.adaptativo)
        return;

    // Guarda el NIS normalizado en el buffer circular (sobrescribe el más antiguo):
    const int ventana = f->cfg.ventana;
    f->hist_nis[f->hist_pos] = nis / EKF_NIS_REF_2;
    f->hist_pos = (f->hist_pos + 1) % ventana;
    if (f->hist_n < ventana)
        f->hist_n++;
    if (f->hist_n < ventana) // hasta llenar la ventana no se decide nada
        return;

    // Media de la ventana:
    double suma = 0.0;
    for (int k = 0; k < ventana; ++k)
        suma += f->hist_nis[k];
    const double media = suma / ventana;

    // Ajuste de phi_k:
    if (media > 3.0) {
        f->phi_k = fmin(2.0 * f->phi_k, f->cfg.phi_max); // sube
    } else if (media < 1.0) {
        f->phi_k = fmax(f->phi_k / 1.5, 1.0);            // baja
    }
}
// ==========================================================================================
// Corrección:
// -------------------------------------------------------------
// Evaluación de una medición contra el estado predicho: lo que hace falta para decidir si pasa el
// umbral de aceptación y, si pasa, para corregir.
typedef struct {
    int ok; // 1 si S se pudo invertir
    double y[2]; // residuo (innovación) y = z - h(q, psi_hat) (px)
    double PHt[N * 2]; // P H^T (6x2), se reutiliza para la ganancia y la covarianza
    double Si[4]; // S^-1, con S = H P H^T + R
    double nis; // y^T S^-1 y: qué tan "sorprendente" es la medición (INFINITY si !ok)
} Evaluacion;
// -------------------------------------------------------------
// Evalúa una medición contra el estado predicho, sin aplicarla.
//   Recordemos:
//   - y = z - h(q, psi): residuo (innovación), diferencia entre el píxel medido y el esperado.
//   - H = dh/dx: h es no lineal y se linealiza en el estado predicho (la parte "extendida").
//   - S = H P H^T + R: incertidumbre esperada de y (la de la predicción más la de la medición).
//   - NIS = y^T S^-1 y: qué tan grande es y comparado con S; decide si se acepta la medición.
static void evaluar(const EKFPieza *f, const MedicionEKF *m, Evaluacion *e)
{
    double s_hat[2], H_q[4], H_psi[4];
    geo_h(&f->geo, m->q, f->xi, s_hat); // píxel esperado h(q, psi)
    geo_jacobianos(&f->geo, m->q, f->xi, H_q, H_psi); // H_q = dh/dq y H_psi = dh/dpsi

    // 1. H = [H_psi 0 0] (2 x N), residuo y, y R = sigma^2 I + sigma_q^2 H_q H_q^T
    //    (ruido del píxel + error de la pose llevado al píxel, como en var_psi):
    double H[2 * N], R[4];
    const double sigma2 = m->sigma * m->sigma, sigma_q2 = f->cfg.sigma_q * f->cfg.sigma_q;
    memset(H, 0, sizeof(H)); // en 0: velocidad y aceleración no entran a h
    for (int fila = 0; fila < 2; ++fila) {
        H[fila * N + 0] = H_psi[2 * fila];     // dh/dlambda
        H[fila * N + 1] = H_psi[2 * fila + 1]; // dh/dmu
        e->y[fila] = m->z[fila] - s_hat[fila];
        for (int col = 0; col < 2; ++col)
            R[2 * fila + col] = (fila == col ? sigma2 : 0.0)
                              + sigma_q2 * (H_q[2 * fila] * H_q[2 * col] + H_q[2 * fila + 1] * H_q[2 * col + 1]);
    }

    // 2. P H^T (N x 2; se guarda porque la corrección la reutiliza) y S = H P H^T + R:
    double S[4];
    for (int fila = 0; fila < N; ++fila)
        for (int col = 0; col < 2; ++col) {
            double suma = 0.0;
            for (int k = 0; k < N; ++k)
                suma += f->P[IDX(fila, k)] * H[col * N + k]; // H^T[k][col] = H[col][k]
            e->PHt[fila * 2 + col] = suma;
        }
    multiplicar_matrices(H, e->PHt, S, 2, N, 2); // S = H (P H^T)
    for (int k = 0; k < 4; ++k)
        S[k] += R[k]; // S += R

    // 3. NIS = y^T S^-1 y (infinito si S no se puede invertir, así nunca pasa el umbral):
    e->ok = invertir_matriz(S, e->Si);
    e->nis = INFINITY;
    if (e->ok)
        e->nis = e->y[0] * (e->Si[0] * e->y[0] + e->Si[1] * e->y[1])
                 + e->y[1] * (e->Si[2] * e->y[0] + e->Si[3] * e->y[1]);
}
// -------------------------------------------------------------
// Devuelve 1 si la medición es válida y su NIS no supera el umbral de aceptación (chi^2 al 99 %).
static int pasa_el_umbral(const Evaluacion *e)
{
    return e->ok && e->nis <= EKF_CHI2_2;
}
// -------------------------------------------------------------
// Corrección de Kalman con una medición que pasó el umbral de aceptación, y ajuste de phi_k con su NIS.
static void aplicar(EKFPieza *f, const Evaluacion *e)
{
    // 1. Ganancia K = P H^T S^-1 (6x2) y estado x = x + K y:
    double K[N * 2];
    multiplicar_matrices(e->PHt, e->Si, K, N, 2, 2);
    for (int i = 0; i < N; ++i)
        f->xi[i] += K[i * 2] * e->y[0] + K[i * 2 + 1] * e->y[1];

    // 2. Covarianza en forma estándar: P = (I - K H) P = P - K (P H^T)^T (= P - K S K^T). Con la
    // ganancia óptima es igual a la forma de Joseph, con una fracción de las operaciones (6x6x2 en
    // vez de varios productos 6x6x6). Se simetriza para que el redondeo no la desarme.
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j)
            f->P[IDX(i, j)] -= K[i * 2] * e->PHt[j * 2] + K[i * 2 + 1] * e->PHt[j * 2 + 1];
    simetrizar_matriz(f->P);

    // 3. Medición aceptada: se reinicia el contador de fallos y se adapta phi_k.
    f->fallos = 0;
    adaptar(f, e->nis);
}
// -------------------------------------------------------------
// Corrige el filtro con una medición (punto de entrada principal del EKF).
//   Recordemos el flujo:
//   1. Sin inicializar: la medición va al arranque de dos puntos.
//   2. Predicción hasta la medición y evaluación: si pasa el umbral de aceptación, se corrige.
//   3. Si no pasa: rechazo (P se infla y phi_k sube, hipótesis de maniobra).
//   4. Reintento único con el phi_k nuevo: si no, la medición que reveló la maniobra se perdería y
//      las siguientes también, con la predicción cada vez más lejos (cascada de rechazos).
// Devuelve 1 si la medición se aceptó (las del arranque también cuentan), 0 si se rechazó.
int ekf_corregir(EKFPieza *f, const MedicionEKF *m, double *nis_out)
{
    if (nis_out)
        *nis_out = NAN; // sin NIS hasta que se evalúe (por ejemplo, en el arranque)

    // 1. Sin inicializar: la medición sirve para el arranque de dos puntos.
    if (!f->inicializado) {
        arrancar(f, m);
        return 1;
    }

    // 2. Predicción hasta la medición, evaluación y umbral de aceptación. Si pasa, se corrige.
    const EKFPieza previo = *f; // copia del último estado corregido, por si hay que reintentar
    ekf_predecir(f, m->t);
    Evaluacion e;
    evaluar(f, m, &e);
    if (nis_out)
        *nis_out = e.nis;
    if (pasa_el_umbral(&e)) {
        aplicar(f, &e);
        return 1;
    }

    // 3. Rechazo. Si phi_k no subió (no es adaptativo o ya está en phi_max) o el filtro se
    // reinició, no hay nada que reintentar.
    rechazo(f);
    if (!f->inicializado || f->phi_k <= previo.phi_k)
        return 0;

    // 4. Reintento: vuelve al último estado corregido, pero con el phi_k nuevo y el conteo de fallos
    // del rechazo. Con más Q, la predicción tiene una S más grande y acepta mediciones más lejanas.
    const int fallos_tras_rechazo = f->fallos;
    const double phi_k_nuevo = f->phi_k;
    *f = previo;                      // deshace la predicción y el inflado del rechazo
    f->phi_k = phi_k_nuevo;
    f->fallos = fallos_tras_rechazo;
    ekf_predecir(f, m->t);
    evaluar(f, m, &e);
    if (pasa_el_umbral(&e)) {
        if (nis_out)
            *nis_out = e.nis;
        aplicar(f, &e);
        return 1;
    }
    inflar(f); // tampoco pasa: queda el estado predicho, con P inflada como en un rechazo
    return 0;
}
// -------------------------------------------------------------
// Cuadro sin detección en el instante t: solo se predice y se cuenta un fallo. Tras max_fallos
// seguidos, o si el blanco quedó perdido, el filtro se reinicia.
void ekf_sin_medicion(EKFPieza *f, double t)
{
    // Sin inicializar: no hay estado que predecir, pero si la primera medición del arranque está
    // esperando a la segunda, también caduca tras max_fallos (ya no sirve para la velocidad).
    if (!f->inicializado) {
        if (f->hay_pendiente) {
            f->fallos++;
            if (f->fallos > f->cfg.max_fallos)
                ekf_reiniciar(f);
        }
        return;
    }

    ekf_predecir(f, t); // el estado avanza con el modelo, sin corregir
    contar_fallo(f);    // fallos++ y reinicio si corresponde
}
