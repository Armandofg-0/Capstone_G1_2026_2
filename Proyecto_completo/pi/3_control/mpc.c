// mpc.c: MPC de la torreta sobre el solver de acados (ver mpc.h: modelo, flujo y comunicacion con la ESP32).

// El punto de entrada es mpc_resolver (al final):
//   mpc_resolver -> adelantar_x0 (latencia) -> resolver_desde (referencia, QP y respaldo)
//                -> recuerda el plan enviado (para adelantar x0 en los ciclos siguientes).
//
// Orden del archivo: configuración y ciclo de vida del solver, costo terminal (Riccati), auxiliares
// (frenado, recorrido y recuperación) y el ciclo.
#include "mpc.h"
#include <math.h>
#include <string.h>
#include "acados_c/ocp_nlp_interface.h"
#include "acados_solver_MPC.h" // generado en pi/3_control/codegen (NOMBRE en codegen/mpc.py)

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define N MPC_HORIZONTE
#define NY 4 // salidas del costo de etapa: [q; u]
#define NXI MPC_NXI

#if MPC_N != MPC_HORIZONTE
#error "El horizonte del codigo generado no coincide con MPC_HORIZONTE"
#endif

// ==========================================================================================
// Configuración y ciclo de vida del solver:
// -------------------------------------------------------------
// Configuración por defecto (calibración empírica a 50 fps y N = 10).
MpcConfig mpc_config_por_defecto(void)
{
    MpcConfig c;
    // Cámara, periodo y límites de los ejes:
    c.geo.fu = c.geo.fv = 500.0; // focal (px)
    c.geo.cu = 320.0;            // punto principal (px)
    c.geo.cv = 240.0;
    c.Ts = MPC_GEN_TS;           // periodo (fps = 1/Ts)
    c.q_min[0] = -2.6;           // recorrido de pan (rad)
    c.q_max[0] = 2.6;
    c.q_min[1] = -1.2;           // recorrido de tilt (rad)
    c.q_max[1] = 1.2;
    c.qd_max = 2.0;              // rad/s
    c.u_max = 100.0;             // rad/s^2
    c.r_fov = 180.0;             // radio útil de la imagen (px)
    c.latencia = 0.0;            // s (medirla en el sistema real)
    c.frenado = 0.25;            // sin blanco se frena con 0,25 u_max

    // Costo. W_u alto da robustez (a errores de latencia, actuador más rápido y ruido) a cambio de
    // centrar más lento: con 3, un salto de 0,25 rad se centra en ~0,4 s.
    c.W_s = 1.0;                 // escala del costo (px^-2)
    c.W_u = 3.0;                 // corrección respecto del feedforward
    c.eps_P = 1e-6;              // regulariza Riccati
    c.W_cota = 10.0;             // L1 de las cotas blandas: exacta desde ~2, 10 deja margen
    c.W_cota2 = 0.04;            // L2: solo para condicionar el QP

    // HPIPM (lo más rápido medido; peor ciclo: 28 iteraciones):
    c.qp_iter_max = MPC_QP_ITER_TOPE;
    c.qp_modo = MPC_QP_SPEED_ABS;  // prioriza velocidad sobre robustez
    c.qp_arranque_caliente = 2;    // primales y duales
    c.qp_cond_N = 3;               // bloques de condensación parcial
    c.qp_tol = 1e-4;               // ~20 % menos tiempo que la del modo, mismo error de imagen
    return c;
}
// -------------------------------------------------------------
// Aplica al solver las opciones del QP de MpcConfig (así se cambian sin regenerar el solver).
// Devuelve 1 si todo salió bien, 0 si falló.
static int opciones_qp(MPC_solver_capsule *capsula, const MpcConfig *cfg)
{
    static const char *const modos[MPC_QP_N] = {"BALANCE", "SPEED", "SPEED_ABS", "ROBUST"}; // según MpcQpModo
    ocp_nlp_config *nlp_config = MPC_acados_get_nlp_config(capsula);
    void *nlp_opts = MPC_acados_get_nlp_opts(capsula);

    // 1. Condensación parcial (solo si se pidió algo distinto de N):
    if (cfg->qp_cond_N != N && MPC_acados_update_qp_solver_cond_N(capsula, cfg->qp_cond_N) != 0)
        return 0;

    // 2. Modo de HPIPM. Va primero porque reinicia otros ajustes, que se reponen a los del código generado:
    if (cfg->qp_modo != MPC_QP_BALANCE && cfg->qp_modo >= 0 && cfg->qp_modo < MPC_QP_N) {
        int t0_init = 2, riccati_raiz = 1;
        ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_hpipm_mode", (void *)modos[cfg->qp_modo]);
        ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_t0_init", &t0_init);          // arranque heurístico del punto interior
        ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_cond_ric_alg", &riccati_raiz); // Riccati de raíz cuadrada (más estable)
        ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_ric_alg", &riccati_raiz);
    }

    // 3. Tope de iteraciones: no puede pasar del valor con que se generó el solver (HPIPM dimensionó
    // su memoria con él y escribiría fuera de ella) ni de MPC_QP_ITER_TOPE.
    int iter_max = cfg->qp_iter_max, caliente = cfg->qp_arranque_caliente;
    if (iter_max > MPC_GEN_QP_ITER_MAX)
        iter_max = MPC_GEN_QP_ITER_MAX;
    if (iter_max > MPC_QP_ITER_TOPE)
        iter_max = MPC_QP_ITER_TOPE;
    if (iter_max < 1)
        iter_max = 1;

    // 4. Tolerancia (después del modo, que la reinicia): la misma para las cuatro condiciones de parada.
    if (cfg->qp_tol > 0.0) {
        double tol = cfg->qp_tol;
        ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_tol_stat", &tol); // estacionariedad
        ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_tol_eq", &tol);   // igualdades (dinámica)
        ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_tol_ineq", &tol); // desigualdades (cotas)
        ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_tol_comp", &tol); // complementariedad
    }
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_iter_max", &iter_max);
    if (caliente)
        ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_warm_start", &caliente);
    return 1;
}
static void riccati(double Ts, const double Qq[4], double eps, double Wu, double P[16]); // más abajo
// -------------------------------------------------------------
// Crea el solver, le aplica las opciones del QP, fija las cotas y calcula el peso terminal P.
// Devuelve 1 si todo salió bien, 0 si falló o si el periodo no es el del solver generado.
int mpc_iniciar(Mpc *mpc, const MpcConfig *cfg)
{
    memset(mpc, 0, sizeof(*mpc));

    // 1. Validaciones: el periodo viene fijo en el código generado, y la latencia no puede pasar de
    // lo que cubren los planes recordados.
    if (fabs(cfg->Ts - MPC_GEN_TS) > 1e-9 * MPC_GEN_TS)
        return 0;
    if (!(cfg->latencia >= 0.0 && cfg->latencia <= (MPC_HISTORIA - 2) * cfg->Ts))
        return 0;
    mpc->cfg = *cfg;

    // 2. Tamaño angular de la FOV, para decidir si el blanco se perdió:
    const double f = sqrt(cfg->geo.fu * cfg->geo.fv); // focal media (px)
    mpc->sigma_fov2 = (cfg->r_fov / f) * (cfg->r_fov / f);

    // 3. Peso terminal P por Riccati. El peso de imagen (px) pasa a ángulos con la focal (un error
    // angular e se ve como f e px), con cos(mu) = 1 para que P sea constante.
    const double Qq[4] = {cfg->W_s * cfg->geo.fu * cfg->geo.fu, 0.0, 0.0, cfg->W_s * cfg->geo.fv * cfg->geo.fv};
    riccati(cfg->Ts, Qq, cfg->eps_P, cfg->W_u, mpc->P);
    for (int k = 0; k < 16; ++k)
        if (!isfinite(mpc->P[k]))
            return 0;

    // 4. Solver y opciones del QP:
    MPC_solver_capsule *capsula = MPC_acados_create_capsule();
    if (!capsula || MPC_acados_create(capsula) != 0)
        return 0;
    mpc->capsula = capsula;
    if (!opciones_qp(capsula, cfg))
        return 0;

    // 5. Cotas: q y q_dot en las etapas 1..N (la 0 es la medición), u en las etapas 0..N-1:
    ocp_nlp_config *nlp_config = MPC_acados_get_nlp_config(capsula);
    ocp_nlp_dims *nlp_dims = MPC_acados_get_nlp_dims(capsula);
    ocp_nlp_in *nlp_in = MPC_acados_get_nlp_in(capsula);   // datos del problema (costo, cotas)
    ocp_nlp_out *nlp_out = MPC_acados_get_nlp_out(capsula); // solución
    const double lbx[4] = {cfg->q_min[0], cfg->q_min[1], -cfg->qd_max, -cfg->qd_max};
    const double ubx[4] = {cfg->q_max[0], cfg->q_max[1], cfg->qd_max, cfg->qd_max};
    const double lbu[2] = {-cfg->u_max, -cfg->u_max}, ubu[2] = {cfg->u_max, cfg->u_max};
    for (int etapa = 1; etapa <= N; ++etapa) {
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, etapa, "lbx", (void *)lbx);
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, etapa, "ubx", (void *)ubx);
    }
    for (int etapa = 0; etapa < N; ++etapa) {
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, etapa, "lbu", (void *)lbu);
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, etapa, "ubu", (void *)ubu);
    }

    // 6. Costo de las holguras (cotas blandas), en múltiplos de W_s f^2: así la penalización sigue
    // siendo exacta si cambian la focal o W_s.
    const double escala = cfg->W_s * cfg->geo.fu * cfg->geo.fv;
    const double z_L1[4] = {cfg->W_cota * escala, cfg->W_cota * escala, cfg->W_cota * escala, cfg->W_cota * escala};
    const double Z_L2[4] = {cfg->W_cota2 * escala, cfg->W_cota2 * escala, cfg->W_cota2 * escala, cfg->W_cota2 * escala};
    for (int etapa = 1; etapa <= N; ++etapa) {
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, etapa, "zl", (void *)z_L1);
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, etapa, "zu", (void *)z_L1);
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, etapa, "Zl", (void *)Z_L2);
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, etapa, "Zu", (void *)Z_L2);
    }

    // 7. Peso terminal: P es constante, se fija una sola vez (el reinicio tras un QP fallido no lo borra).
    ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, N, "W", mpc->P);
    return 1;
}
// -------------------------------------------------------------
// Libera el solver (la "cápsula" de acados: primero su contenido, después la estructura).
// Se puede llamar más de una vez.
void mpc_liberar(Mpc *mpc)
{
    if (mpc->capsula) {
        MPC_acados_free((MPC_solver_capsule *)mpc->capsula);
        MPC_acados_free_capsule((MPC_solver_capsule *)mpc->capsula);
        mpc->capsula = NULL; // evita liberarla dos veces
    }
}
// -------------------------------------------------------------
// Olvida la solución anterior: el próximo ciclo arranca desde la referencia.
void mpc_reiniciar(Mpc *mpc)
{
    mpc->hay_solucion = 0;
}
// ==========================================================================================
// Costo terminal (Riccati):
// -------------------------------------------------------------
// Peso terminal P: solución de la ecuación de Riccati discreta (DARE) del doble integrador.
//   Recordemos:
//   - Sistema: A = [I Ts I; 0 I], B = [Ts^2/2 I; Ts I]; pesos Q = blkdiag(Qq, eps I), R = W_u I.
//   - P es el costo de "aquí en adelante" del LQR: como costo terminal, el horizonte finito se
//     comporta como uno infinito.
//   - Se itera en forma de Joseph, P = (A - BK)^T P (A - BK) + Q + K^T R K con K = (R + B^T P B)^-1 B^T P A,
//     simetrizando en cada paso: la forma clásica pierde la simetría y diverge con R chico.
static void riccati(double Ts, const double Qq[4], double eps, double Wu, double P[16])
{
    // Matrices del sistema (por filas): estado [q; q_dot], entrada u.
    double A[16] = {0}, B[8] = {0}, Q[16] = {0};
    for (int k = 0; k < 4; ++k)
        A[5 * k] = 1.0;                           // diagonal de A = I
    A[0 * 4 + 2] = A[1 * 4 + 3] = Ts;             // q += Ts q_dot
    B[0 * 2 + 0] = B[1 * 2 + 1] = 0.5 * Ts * Ts;  // efecto de u en la posición
    B[2 * 2 + 0] = B[3 * 2 + 1] = Ts;             // efecto de u en la velocidad
    for (int fila = 0; fila < 2; ++fila)
        for (int col = 0; col < 2; ++col)
            Q[fila * 4 + col] = Qq[2 * fila + col]; // peso de la posición
    Q[2 * 4 + 2] = Q[3 * 4 + 3] = eps;              // peso chico de la velocidad
    memcpy(P, Q, sizeof(Q));                        // arranque: P = Q

    // Itera hasta que P deja de cambiar:
    for (int iter = 0; iter < 1000; ++iter) {
        double PA[16], PB[8], S[4], BtPA[8], K[8], Acl[16], P_Acl[16], P_nueva[16];
        // PA = P A y PB = P B:
        for (int fila = 0; fila < 4; ++fila)
            for (int col = 0; col < 4; ++col) {
                double suma = 0.0;
                for (int k = 0; k < 4; ++k)
                    suma += P[fila * 4 + k] * A[k * 4 + col];
                PA[fila * 4 + col] = suma;
            }
        for (int fila = 0; fila < 4; ++fila)
            for (int col = 0; col < 2; ++col) {
                double suma = 0.0;
                for (int k = 0; k < 4; ++k)
                    suma += P[fila * 4 + k] * B[k * 2 + col];
                PB[fila * 2 + col] = suma;
            }
        // S = R + B^T P B (2x2) y B^T P A (2x4):
        for (int fila = 0; fila < 2; ++fila) {
            for (int col = 0; col < 2; ++col) {
                double suma = fila == col ? Wu : 0.0;
                for (int k = 0; k < 4; ++k)
                    suma += B[k * 2 + fila] * PB[k * 2 + col];
                S[fila * 2 + col] = suma;
            }
            for (int col = 0; col < 4; ++col) {
                double suma = 0.0;
                for (int k = 0; k < 4; ++k)
                    suma += B[k * 2 + fila] * PA[k * 4 + col];
                BtPA[fila * 4 + col] = suma;
            }
        }
        // Ganancia K = S^-1 B^T P A (S es 2x2: inversa directa):
        const double det = S[0] * S[3] - S[1] * S[2];
        const double S_inv[4] = {S[3] / det, -S[1] / det, -S[2] / det, S[0] / det};
        for (int fila = 0; fila < 2; ++fila)
            for (int col = 0; col < 4; ++col)
                K[fila * 4 + col] = S_inv[fila * 2] * BtPA[col] + S_inv[fila * 2 + 1] * BtPA[4 + col];
        // Lazo cerrado Acl = A - B K:
        for (int fila = 0; fila < 4; ++fila)
            for (int col = 0; col < 4; ++col)
                Acl[fila * 4 + col] = A[fila * 4 + col] - B[fila * 2] * K[col] - B[fila * 2 + 1] * K[4 + col];
        // Forma de Joseph: P_nueva = Acl^T (P Acl) + Q + K^T R K:
        for (int fila = 0; fila < 4; ++fila)
            for (int col = 0; col < 4; ++col) {
                double suma = 0.0;
                for (int k = 0; k < 4; ++k)
                    suma += P[fila * 4 + k] * Acl[k * 4 + col];
                P_Acl[fila * 4 + col] = suma;
            }
        for (int fila = 0; fila < 4; ++fila)
            for (int col = 0; col < 4; ++col) {
                double suma = Q[fila * 4 + col] + Wu * (K[fila] * K[col] + K[4 + fila] * K[4 + col]);
                for (int k = 0; k < 4; ++k)
                    suma += Acl[k * 4 + fila] * P_Acl[k * 4 + col];
                P_nueva[fila * 4 + col] = suma;
            }
        // Simetriza, mide el mayor cambio relativo y actualiza P:
        double cambio = 0.0;
        for (int fila = 0; fila < 4; ++fila)
            for (int col = 0; col < 4; ++col) {
                const double promedio = 0.5 * (P_nueva[fila * 4 + col] + P_nueva[col * 4 + fila]);
                cambio = fmax(cambio, fabs(promedio - P[fila * 4 + col]) / (fabs(P[fila * 4 + col]) + 1e-12));
                P[fila * 4 + col] = promedio;
            }
        if (cambio < 1e-12) // convergió
            break;
    }
}
// ==========================================================================================
// Funciones auxiliares (frenado, recorrido y recuperación):
// -------------------------------------------------------------
// Limita v al rango [lo, hi].
static double recortar(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}
// -------------------------------------------------------------
// Posición en que se detiene un eje desde (q, v) frenando con deceleración a lo más a
// (u = -v/Ts recortada a +-a en cada paso).
static double posicion_de_parada(double q, double v, double a, double Ts)
{
    for (int paso = 0; paso < 100000 && fabs(v) > 1e-12; ++paso) {
        const double u = recortar(-v / Ts, -a, a);
        q += Ts * v + 0.5 * Ts * Ts * u;
        v += Ts * u;
    }
    return q;
}
// -------------------------------------------------------------
// Deceleración del frenado suave: cfg.frenado * u_max (u_max si frenado no está en (0, 1]).
// La misma que aplica la ESP32 al acabarse un plan (contrato en mpc.h).
static double aceleracion_de_frenado(const MpcConfig *cfg)
{
    return (cfg->frenado > 0.0 && cfg->frenado <= 1.0 ? cfg->frenado : 1.0) * cfg->u_max;
}
// -------------------------------------------------------------
// Plan de frenado sin blanco: cada eje frena con la deceleración suave, salvo que así pase el tope
// hacia el que va. En ese caso usa la menor deceleración que no lo pasa (bisección), o u_max si ni
// así alcanza. La próxima solución parte de la referencia.
static void detenerse(Mpc *mpc, const double x0[4], double U[][2])
{
    const MpcConfig *cfg = &mpc->cfg;
    const double Ts = cfg->Ts;
    const double a_suave = aceleracion_de_frenado(cfg);
    for (int eje = 0; eje < 2; ++eje) {
        // Estado del eje (si no es finito: sin velocidad, en el centro del recorrido):
        double v = isfinite(x0[2 + eje]) ? x0[2 + eje] : 0.0;
        const double q0 = isfinite(x0[eje]) ? x0[eje] : 0.5 * (cfg->q_min[eje] + cfg->q_max[eje]);
        const double tope = v > 0.0 ? cfg->q_max[eje] : cfg->q_min[eje]; // tope hacia el que se mueve
        // PASA(a): 1 si frenando con a se detiene más allá del tope.
#define PASA(a) (v > 0.0 ? posicion_de_parada(q0, v, (a), Ts) > tope + 1e-9 \
                         : posicion_de_parada(q0, v, (a), Ts) < tope - 1e-9)
        double a = a_suave;
        if (v != 0.0 && PASA(a_suave)) {
            if (PASA(cfg->u_max)) {
                a = cfg->u_max; // ni a fondo alcanza
            } else {            // bisección: la menor deceleración que no lo pasa
                double a_bajo = a_suave, a_alto = cfg->u_max;
                for (int iter = 0; iter < 40; ++iter) {
                    const double a_medio = 0.5 * (a_bajo + a_alto);
                    if (PASA(a_medio))
                        a_bajo = a_medio;
                    else
                        a_alto = a_medio;
                }
                a = a_alto;
            }
        }
#undef PASA
        for (int etapa = 0; etapa < N; ++etapa) {
            mpc->U[etapa][eje] = recortar(-v / Ts, -a, a); // anula la velocidad, limitada a +-a
            v += Ts * mpc->U[etapa][eje];
            U[etapa][eje] = mpc->U[etapa][eje];
        }
    }
    mpc->hay_solucion = 0; // no es una solución del MPC: no sirve como arranque
}
// -------------------------------------------------------------
// Lleva un ángulo de referencia al recorrido [lo, hi] del eje y anula su velocidad fuera de él:
// perseguir una referencia inalcanzable hacía vibrar al eje en el tope.
static void saturar_referencia(double *ang, double *vel, double lo, double hi)
{
    if (*ang > hi || *ang < lo) {
        *ang = *ang > hi ? hi : lo; // límite más cercano
        *vel = 0.0;
    }
}
// -------------------------------------------------------------
// Distancia de un ángulo al recorrido [lo, hi] (0 si está dentro).
static double distancia_al_recorrido(double ang, double lo, double hi)
{
    return ang < lo ? lo - ang : (ang > hi ? ang - hi : 0.0);
}
// -------------------------------------------------------------
// Vuelta (múltiplo de 2 pi) que se suma al azimut lam para compararlo con el pan q.
//   Recordemos:
//   - Por defecto, la vuelta más cercana a q (para que q - lam no salte 2 pi).
//   - Si otra vuelta deja al blanco más cerca del recorrido por más de `margen`, se toma esa:
//     el blanco en -2,9 con el pan en +2,5 está a 0,3 rad del tope -2,6, no a 0,78 del +2,6.
//   - margen (radio angular de la FOV) evita que el ruido de un blanco a la espalda haga cruzar
//     el pan de un tope al otro.
static double vuelta_del_pan(double lam, double q, double lo, double hi, double margen)
{
    const double vuelta_cercana = 2.0 * M_PI * round((q - lam) / (2.0 * M_PI));
    const double dist_cercana = distancia_al_recorrido(lam + vuelta_cercana, lo, hi);
    double mejor_vuelta = vuelta_cercana, mejor_dist = dist_cercana;
    for (int signo = -1; signo <= 1; signo += 2) { // una vuelta menos y una más
        const double vuelta = vuelta_cercana + signo * 2.0 * M_PI;
        const double dist = distancia_al_recorrido(lam + vuelta, lo, hi);
        if (dist < dist_cercana - margen && dist < mejor_dist) {
            mejor_vuelta = vuelta;
            mejor_dist = dist;
        }
    }
    return mejor_vuelta;
}
// -------------------------------------------------------------
// ¿Puede el eje, desde (q, v), cumplir sus cotas en las etapas 1..N? Solo es diagnóstico
// (Mpc.recuperando): las cotas blandas mantienen factible el QP.
// Se simulan dos formas de frenar a fondo; basta con que una cumpla:
//   a) anular la velocidad sin invertirla: no empuja al eje hacia el tope opuesto;
//   b) invertir la velocidad (hasta qd_max) y después detenerse: junto al tope se aleja menos que a).
static int eje_factible(const MpcConfig *cfg, int eje, double q, double v)
{
    const double Ts = cfg->Ts, tol = 1e-5; // tol: el QP (qp_tol = 1e-4) puede dejar el eje apenas fuera
    const double sentido = v > 0.0 ? 1.0 : (v < 0.0 ? -1.0 : 0.0); // sentido inicial del movimiento
    for (int forma = 0; forma < 2; ++forma) {
        double q_sim = q, v_sim = v;
        int cumple = 1;
        for (int etapa = 0; etapa < N && cumple; ++etapa) {
            double u = recortar(-v_sim / Ts, -cfg->u_max, cfg->u_max); // a), y b) tras invertirse
            if (forma == 1 && sentido * v_sim > 0.0)                    // b) antes de invertirse
                u = -sentido * fmin(cfg->u_max, (fabs(v_sim) + cfg->qd_max) / Ts);
            q_sim += Ts * v_sim + 0.5 * Ts * Ts * u;
            v_sim += Ts * u;
            cumple = q_sim >= cfg->q_min[eje] - tol && q_sim <= cfg->q_max[eje] + tol
                     && fabs(v_sim) <= cfg->qd_max + tol;
        }
        if (cumple)
            return 1;
    }
    return 0;
}
// -------------------------------------------------------------
// Plan de recuperación desde x0 con |u| <= u_max: cada eje frena y, si está fuera de su recorrido,
// vuelve a él (a lo más a qd_max, sin pasarse del borde en un paso).
static void recuperacion(const MpcConfig *cfg, const double x0[4], double X[N + 1][4], double U[N][2])
{
    const double Ts = cfg->Ts;
    memcpy(X[0], x0, sizeof(X[0]));
    for (int etapa = 0; etapa < N; ++etapa)
        for (int eje = 0; eje < 2; ++eje) {
            const double q = X[etapa][eje], v = X[etapa][2 + eje];
            double v_objetivo = 0.0; // dentro del recorrido: detenerse
            if (q > cfg->q_max[eje])
                v_objetivo = -fmin(cfg->qd_max, (q - cfg->q_max[eje]) / Ts);
            else if (q < cfg->q_min[eje])
                v_objetivo = fmin(cfg->qd_max, (cfg->q_min[eje] - q) / Ts);
            const double u = recortar((v_objetivo - v) / Ts, -cfg->u_max, cfg->u_max);
            U[etapa][eje] = u;
            X[etapa + 1][eje] = q + Ts * v + 0.5 * Ts * Ts * u;
            X[etapa + 1][2 + eje] = v + Ts * u;
        }
}
// ==========================================================================================
// Ciclo del MPC:
// -------------------------------------------------------------
// Un ciclo desde x0 en el instante t_p en que empieza a valer el plan (ya adelantado por la latencia).
//   Recordemos el flujo:
//   1. Predicción del blanco y referencias (q*, q_dot*, u*). Sin blanco ubicado: frenar.
//   2. Arranque: la solución anterior desplazada o, sin ella, la referencia.
//   3. Pesos y referencias de cada etapa en el solver, y estado inicial fijo en x0.
//   4. Guarda contra datos no finitos y un QP.
//   5. Plan, de mejor a peor: solución nueva, anterior desplazada, recuperación o frenado.
// Devuelve el estado del QP (0 = bien), o MPC_SIN_BLANCO.
static int resolver_desde(Mpc *mpc, const MpcBlanco *blanco, double t_p, const double x0[4], double U[][2])
{
    MPC_solver_capsule *capsula = (MPC_solver_capsule *)mpc->capsula;
    ocp_nlp_config *nlp_config = MPC_acados_get_nlp_config(capsula);
    ocp_nlp_dims *nlp_dims = MPC_acados_get_nlp_dims(capsula);
    ocp_nlp_in *nlp_in = MPC_acados_get_nlp_in(capsula);           // datos del problema (costo, cotas)
    ocp_nlp_out *nlp_out = MPC_acados_get_nlp_out(capsula);        // solución e inicialización
    ocp_nlp_solver *nlp_solver = MPC_acados_get_nlp_solver(capsula); // estadísticas
    const double Ts = mpc->cfg.Ts;

    // 1. Predicción del blanco (todo el horizonte; covarianza solo del nodo 0):
    double xi[N + 1][NXI], P0[NXI * NXI];
    blanco->predecir(blanco->ctx, t_p, Ts, N + 1, xi, P0);
    if (P0[0] + P0[NXI + 1] > mpc->sigma_fov2) { // Var(lambda) + Var(mu) > FOV^2: no se sabe dónde está
        detenerse(mpc, x0, U);
        mpc->ms = 0.0;
        return MPC_SIN_BLANCO;
    }
    // Referencias: rotación pura, así que apuntar al blanco es llevar los ejes a su dirección.
    double psi[N + 1][2], psi_dot[N + 1][2];                   // dirección y velocidad del blanco
    double q_ref[N + 1][2], qd_ref[N + 1][2], u_ref[N][2];     // referencias de q, q_dot y u
    const double vuelta = vuelta_del_pan(xi[0][0], x0[0], mpc->cfg.q_min[0], mpc->cfg.q_max[0], sqrt(mpc->sigma_fov2));
    for (int nodo = 0; nodo <= N; ++nodo) {
        psi[nodo][0] = xi[nodo][0] + vuelta; // azimut en la vuelta del pan
        psi[nodo][1] = xi[nodo][1];
        psi_dot[nodo][0] = xi[nodo][2];
        psi_dot[nodo][1] = xi[nodo][3];
        for (int eje = 0; eje < 2; ++eje) {
            saturar_referencia(&psi[nodo][eje], &psi_dot[nodo][eje], mpc->cfg.q_min[eje], mpc->cfg.q_max[eje]);
            q_ref[nodo][eje] = psi[nodo][eje];
            qd_ref[nodo][eje] = psi_dot[nodo][eje];
        }
    }
    for (int etapa = 0; etapa < N; ++etapa) // u* = diferencia de velocidades entre nodos
        for (int eje = 0; eje < 2; ++eje)
            u_ref[etapa][eje] = recortar((qd_ref[etapa + 1][eje] - qd_ref[etapa][eje]) / Ts, -mpc->cfg.u_max, mpc->cfg.u_max);

    // 2. Arranque (X_ini, U_ini): la solución anterior desplazada los nodos que pasaron, completando
    // el final con u*; sin solución anterior, la referencia. También es el respaldo si el QP falla.
    double X_ini[N + 1][4], U_ini[N][2];
    if (mpc->hay_solucion) {
        const long pasados = lround((t_p - mpc->t_sol) / Ts);                       // nodos transcurridos
        const int desp = pasados < 0 ? 0 : pasados > N ? N : (int)pasados;          // acotado a [0, N]
        for (int nodo = 0; nodo + desp <= N; ++nodo)
            memcpy(X_ini[nodo], mpc->X[nodo + desp], sizeof(X_ini[nodo]));
        for (int etapa = 0; etapa < N; ++etapa)
            memcpy(U_ini[etapa], etapa + desp < N ? mpc->U[etapa + desp] : u_ref[etapa], sizeof(U_ini[etapa]));
        for (int nodo = N - desp + 1; nodo <= N; ++nodo) // estados del final: doble integrador
            for (int eje = 0; eje < 2; ++eje) {
                X_ini[nodo][eje] = X_ini[nodo - 1][eje] + Ts * X_ini[nodo - 1][2 + eje] + 0.5 * Ts * Ts * U_ini[nodo - 1][eje];
                X_ini[nodo][2 + eje] = X_ini[nodo - 1][2 + eje] + Ts * U_ini[nodo - 1][eje];
            }
    } else {
        for (int nodo = 0; nodo <= N; ++nodo)
            for (int eje = 0; eje < 2; ++eje) {
                X_ini[nodo][eje] = q_ref[nodo][eje];
                X_ini[nodo][2 + eje] = recortar(qd_ref[nodo][eje], -mpc->cfg.qd_max, mpc->cfg.qd_max);
            }
        for (int etapa = 0; etapa < N; ++etapa)
            memcpy(U_ini[etapa], u_ref[etapa], sizeof(U_ini[etapa]));
    }
    for (int k = 0; k < 4; ++k)
        X_ini[0][k] = x0[k]; // el primer nodo es siempre el estado medido

    // 3. Costo de cada etapa: y = [q; u] contra [q*; u*]. El error de imagen se aproxima por el
    // angular: s - s* ~ [fu cos(mu) (q_pan - lambda); fv (q_tilt - mu)], por eso el pan pesa cos^2(mu).
    for (int etapa = 0; etapa < N; ++etapa) {
        const double cos_mu = cos(psi[etapa][1]);
        double W[NY * NY] = {0};
        W[0 * NY + 0] = mpc->cfg.W_s * mpc->cfg.geo.fu * mpc->cfg.geo.fu * cos_mu * cos_mu; // pan
        W[1 * NY + 1] = mpc->cfg.W_s * mpc->cfg.geo.fv * mpc->cfg.geo.fv;                   // tilt
        W[2 * NY + 2] = W[3 * NY + 3] = mpc->cfg.W_u;                                       // corrección de u
        double y_ref[NY] = {q_ref[etapa][0], q_ref[etapa][1], u_ref[etapa][0], u_ref[etapa][1]};
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, etapa, "yref", y_ref);
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, etapa, "W", W);
    }
    // Costo terminal: solo cambia la referencia (el peso P se fijó en mpc_iniciar).
    const double qd_max = mpc->cfg.qd_max;
    double y_ref_N[4] = {q_ref[N][0], q_ref[N][1], recortar(qd_ref[N][0], -qd_max, qd_max), recortar(qd_ref[N][1], -qd_max, qd_max)};
    ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, N, "yref", y_ref_N);
    // Estado inicial fijo (cota inferior = superior = x0) y punto de arranque:
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, 0, "lbx", X_ini[0]);
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, 0, "ubx", X_ini[0]);
    for (int nodo = 0; nodo <= N; ++nodo) {
        ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, nodo, "x", X_ini[nodo]);
        if (nodo < N)
            ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, nodo, "u", U_ini[nodo]);
    }

    // 4. Guarda: un dato no finito (p. ej., un estimador divergido) deja inservible la memoria de
    // HPIPM y el solver puede quedarse iterando. Con datos malos no se llama al solver.
    int entradas_finitas = 1;
    for (int nodo = 0; nodo <= N; ++nodo) {
        for (int k = 0; k < 4; ++k)
            entradas_finitas &= isfinite(X_ini[nodo][k]);
        for (int eje = 0; eje < 2; ++eje)
            entradas_finitas &= isfinite(psi[nodo][eje]) && isfinite(psi_dot[nodo][eje]) && isfinite(q_ref[nodo][eje])
                                && isfinite(qd_ref[nodo][eje])
                                && (nodo == N || (isfinite(u_ref[nodo][eje]) && isfinite(U_ini[nodo][eje])));
    }
    if (entradas_finitas) { // para dibujar el horizonte
        mpc->t_a = t_p;
        memcpy(mpc->psi_h, psi, sizeof(psi));
    }
    // Diagnóstico: ¿se pueden cumplir las cotas de estado desde x0?
    mpc->recuperando = 0;
    if (entradas_finitas)
        for (int eje = 0; eje < 2; ++eje)
            mpc->recuperando |= !eje_factible(&mpc->cfg, eje, x0[eje], x0[2 + eje]);
    // QP (una sola iteración: con costo y dinámica lineales es el problema completo):
    int estado = entradas_finitas ? 0 : -1;
    mpc->ms = 0.0;
    mpc->qp_iter = 0;
    mpc->ms_qp = 0.0;
    if (entradas_finitas) {
        estado = MPC_acados_solve(capsula);
        double t_total = 0.0, t_qp = 0.0;
        int iteraciones = 0;
        ocp_nlp_get(nlp_solver, "time_tot", &t_total); // s
        ocp_nlp_get(nlp_solver, "time_qp", &t_qp);     // s
        ocp_nlp_get(nlp_solver, "qp_iter", &iteraciones);
        mpc->ms = 1e3 * t_total;
        mpc->ms_qp = 1e3 * t_qp;
        mpc->qp_iter = iteraciones;
    }

    // 5. Lee la solución y comprueba que sea finita:
    double X_sol[N + 1][4], U_sol[N][2];
    int sol_finita = 1;
    for (int nodo = 0; nodo <= N; ++nodo) {
        ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, nodo, "x", X_sol[nodo]);
        if (nodo < N)
            ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, nodo, "u", U_sol[nodo]);
        for (int k = 0; k < 4; ++k)
            sol_finita &= isfinite(X_sol[nodo][k]);
        if (nodo < N)
            sol_finita &= isfinite(U_sol[nodo][0]) && isfinite(U_sol[nodo][1]);
    }
    // Un QP fallido deja inservible la memoria del solver: sin reiniciarla, el siguiente puede no terminar.
    if (estado != 0 || !sol_finita)
        MPC_acados_reset(capsula, 1, 0, 0, 0);
    // Plan que se usa, de mejor a peor:
    if (estado == 0 && sol_finita) { // a) la solución nueva
        memcpy(mpc->X, X_sol, sizeof(X_sol));
        memcpy(mpc->U, U_sol, sizeof(U_sol));
        mpc->t_sol = t_p;
        mpc->hay_solucion = 1;
    } else if (mpc->hay_solucion && entradas_finitas && !mpc->recuperando) { // b) la anterior desplazada
        memcpy(mpc->U, U_ini, sizeof(U_ini));
        memcpy(mpc->X, X_ini, sizeof(X_ini));
        mpc->t_sol = t_p;
    } else if (entradas_finitas) { // c) recuperación: frenar y volver al recorrido
        double X_rec[N + 1][4];
        recuperacion(&mpc->cfg, x0, X_rec, mpc->U);
        mpc->hay_solucion = 0; // no es una solución del MPC: no sirve como arranque
    } else { // d) frenar: no hay referencia utilizable
        detenerse(mpc, x0, U);
        return estado;
    }
    for (int etapa = 0; etapa < N; ++etapa) { // copia el plan elegido a la salida
        U[etapa][0] = mpc->U[etapa][0];
        U[etapa][1] = mpc->U[etapa][1];
    }
    return estado;
}
// -------------------------------------------------------------
// Adelanta x0 (medido en t_a) hasta t_fin con lo que el actuador ejecutará de los planes ya enviados.
//   Recordemos (la misma regla que la ESP32, contrato en mpc.h):
//   - Plan activo en t: el de mayor hist_t entre los que ya empezaron; en el nodo k aplica su U[k].
//   - Plan agotado: cada eje frena con aceleracion_de_frenado hasta v = 0.
//   - Sin plan activo (antes del primero recordado): u = 0.
//   Se integra el doble integrador por tramos de u constante, cortados en cada nodo, en cada inicio
//   de plan y cuando un eje que frena llega a v = 0.
static void adelantar_x0(const Mpc *mpc, double t_a, double t_fin, const double x0[4], double xp[4])
{
    const double Ts = mpc->cfg.Ts, eps = 1e-6 * Ts, a_frenado = aceleracion_de_frenado(&mpc->cfg);
    memcpy(xp, x0, 4 * sizeof(double));
    double t = t_a;
    while (t < t_fin - eps) {
        // Plan activo en t: el que empezó más tarde sin pasar de t.
        int activo = -1;
        for (int plan = 0; plan < mpc->hist_n; ++plan)
            if (mpc->hist_t[plan] <= t + eps && (activo < 0 || mpc->hist_t[plan] > mpc->hist_t[activo]))
                activo = plan;
        // u del tramo y su fin:
        double u[2] = {0.0, 0.0}, fin_tramo = t_fin, t_detenido[2] = {INFINITY, INFINITY};
        if (activo >= 0) {
            const int nodo = (int)floor((t - mpc->hist_t[activo]) / Ts + 1e-6);
            if (nodo < N) {
                u[0] = mpc->hist_U[activo][nodo][0];
                u[1] = mpc->hist_U[activo][nodo][1];
                fin_tramo = fmin(fin_tramo, mpc->hist_t[activo] + (nodo + 1) * Ts);
            } else { // plan agotado: frenado, eje por eje
                for (int eje = 0; eje < 2; ++eje)
                    if (xp[2 + eje] != 0.0) {
                        u[eje] = -copysign(a_frenado, xp[2 + eje]);
                        t_detenido[eje] = t + fabs(xp[2 + eje]) / a_frenado;
                        fin_tramo = fmin(fin_tramo, t_detenido[eje]);
                    }
            }
        }
        for (int plan = 0; plan < mpc->hist_n; ++plan) // un plan que empieza antes corta el tramo
            if (mpc->hist_t[plan] > t + eps && mpc->hist_t[plan] < fin_tramo)
                fin_tramo = mpc->hist_t[plan];
        // Integra el tramo:
        const double dt = fin_tramo - t;
        for (int eje = 0; eje < 2; ++eje) {
            xp[eje] += dt * xp[2 + eje] + 0.5 * dt * dt * u[eje];
            xp[2 + eje] += dt * u[eje];
            if (t_detenido[eje] <= fin_tramo) // se detuvo: v = 0 exacto, sin residuo de redondeo
                xp[2 + eje] = 0.0;
        }
        t = fin_tramo;
    }
}
// -------------------------------------------------------------
// Un ciclo: adelanta x0 hasta t_p = t_a + latencia, resuelve y recuerda el plan enviado (sea
// solución, respaldo o frenado). Un plan con el mismo t_p que uno guardado lo reemplaza.
int mpc_resolver(Mpc *mpc, const MpcBlanco *blanco, double t_a, const double x0[4], double U[][2])
{
    const double t_p = t_a + mpc->cfg.latencia;
    double xp[4];
    adelantar_x0(mpc, t_a, t_p, x0, xp);
    const int estado = resolver_desde(mpc, blanco, t_p, xp, U);

    int ranura = -1; // dónde se guarda el plan en el buffer circular
    for (int plan = 0; plan < mpc->hist_n; ++plan)
        if (fabs(mpc->hist_t[plan] - t_p) < 1e-6 * mpc->cfg.Ts)
            ranura = plan; // mismo t_p: lo reemplaza
    if (ranura < 0) {
        ranura = mpc->hist_pos;
        mpc->hist_pos = (mpc->hist_pos + 1) % MPC_HISTORIA;
        if (mpc->hist_n < MPC_HISTORIA)
            mpc->hist_n++;
    }
    mpc->hist_t[ranura] = t_p;
    memcpy(mpc->hist_U[ranura], U, sizeof(mpc->hist_U[ranura]));
    return estado;
}
// -------------------------------------------------------------
// Rumbo predicho del blanco en cada nodo del horizonte, relativo al centro de la imagen (para dibujarlo).
int mpc_horizonte_rumbo(const Mpc *mpc, double r[][2])
{
    if (!mpc->hay_solucion)
        return 0;
    for (int nodo = 0; nodo <= N; ++nodo) {
        geo_rumbo(&mpc->cfg.geo, mpc->X[nodo], mpc->psi_h[nodo], r[nodo]);
        r[nodo][0] -= mpc->cfg.geo.cu;
        r[nodo][1] -= mpc->cfg.geo.cv;
    }
    return N + 1;
}
