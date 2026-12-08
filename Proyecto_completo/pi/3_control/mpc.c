// mpc.c: MPC de la torreta sobre el solver de acados (ver mpc.h, que describe el modelo, el ciclo y
// el contrato con la ESP32).

// Ideas clave: el punto de entrada es mpc_resolver (al final). Adelanta x0 por la latencia
// (adelantar_x0) y llama a resolver_desde, que arma la referencia con el blanco predicho, resuelve
// el QP y, si falla, cae al respaldo (detenerse, recuperacion). Orden del archivo: configuración y
// ciclo de vida del solver, costo terminal (Riccati), auxiliares de frenado y recorrido, y el ciclo.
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
// Valores del informe del proyecto de origen (docs/DISENO.md, "Parámetros por defecto").
MpcConfig mpc_config_por_defecto(void)
{
    MpcConfig c;
    c.geo.fu = c.geo.fv = 500.0; // distancia focal (px) 
    c.geo.cu = 320.0; // punto principal (eje horizontal, px)
    c.geo.cv = 240.0; // punto principal (eje vertical, px)
    c.Ts = MPC_GEN_TS; // tiempo de muestreo (fps = 1/Ts)
    c.q_min[0] = -2.6; // recorrido de pan (rad)
    c.q_max[0] = 2.6;
    c.q_min[1] = -1.2; // recorrido de tilt (rad)
    c.q_max[1] = 1.2;
    c.qd_max = 2.0; // tope de velocidad por eje (rad/s)
    c.u_max = 100.0; // tope de aceleracion por eje (rad/s^2)
    c.r_fov = 180.0; // radio util de la imagen (px)
    c.latencia = 0.0; // s hasta que el actuador ejecuta el plan (medirla en el sistema real)
    c.frenado = 0.25; // sin blanco se frena con 0,25 u_max (más si hace falta para no pasar el tope)
    c.W_s = 1.0; // peso del error de imagen (px^-2): la escala del costo
    // Penaliza alejarse de la aceleración que exige el blanco ((rad/s^2)^-2). No frena el
    // seguimiento de un blanco predecible (el feedforward no se paga): solo la corrección. Con
    // 1e-2 (el valor anterior) el lazo era casi "deadbeat": oscilaba con un actuador 1,2 veces más
    // rápido, con cualquier error en la latencia, y pasaba el ruido de detección a los motores.
    // Con 3 (banco del 2026-12-02, 50 fps y N = 10): tolera un actuador hasta 3,2x más rápido de
    // lo pedido y errores de la latencia declarada de al menos 20 ms en ambos sentidos, y vibra
    // ~45 % menos con ruido; a cambio, un salto de 0,25 rad se centra en ~0,4 s en vez de ~0,15 s.
    // Ver docs/DISENO.md, "Sintonía de W_u".
    c.W_u = 3.0;
    c.eps_P = 1e-6; // peso chico al error de velocidad en el costo terminal (regulariza Riccati)
    // Holgura de las cotas de estado, en múltiplos de W_s f^2. L1: la penalización es exacta (el
    // plan no viola una cota si puede cumplirla) desde ~2 (blanco que escapa a 6 rad/s, banco del
    // 2026-12-02); 10 deja margen. L2: solo para que el QP quede bien condicionado.
    c.W_cota = 10.0;
    c.W_cota2 = 0.04;
    // Tope de iteraciones de HPIPM por QP: a 50 fps con cotas blandas, el peor ciclo de 2000
    // corridas usó 28 (banco del 2026-12-02). HPIPM llegó a colgarse desde ~45 con una secuencia
    // de QPs infactibles, que con las cotas blandas ya no ocurren; MPC_QP_ITER_TOPE lo limita igual.
    c.qp_iter_max = MPC_QP_ITER_TOPE;
    c.qp_modo = MPC_QP_SPEED_ABS; // modo de HPIPM: prioriza velocidad sobre robustez
    // Arranque en caliente con primales y duales y 3 bloques de condensación: con las cotas blandas
    // (holguras y sus multiplicadores) es lo más rápido medido a 50 fps, N = 10 (banco del
    // 2026-12-02: ~17 % menos tiempo que solo primales; 3, 4 o sin condensar, dentro del ruido).
    c.qp_arranque_caliente = 2; // arranque en caliente del QP: 0 no, 1 primales, 2 primales y duales
    c.qp_cond_N = 3; // bloques de condensacion parcial (N = sin condensar)
    // Tolerancia del QP: con 1e-4, ~20 % menos tiempo que con la del modo y el mismo error de
    // imagen (banco del 2026-12-02, 50 fps). <= 0 deja la del modo.
    c.qp_tol = 1e-4;
    return c;
}
// -------------------------------------------------------------
// Aplica al solver las opciones del QP (HPIPM) de MpcConfig, que difieren de las del
// código generado (modo, condensación, arranque en caliente, tope de iteraciones y tolerancia).
// Así se cambian sin regenerar el solver.
// Devuelve 1 si todo salió bien, 0 si falló.
static int opciones_qp(MPC_solver_capsule *c, const MpcConfig *p)
{
    static const char *const modos[MPC_QP_N] = {"BALANCE", "SPEED", "SPEED_ABS", "ROBUST"}; // nombres según MpcQpModo
    ocp_nlp_config *cfg = MPC_acados_get_nlp_config(c); // configuración del solver
    void *opts = MPC_acados_get_nlp_opts(c); // opciones del solver

    // Condensación parcial (solo si se pidió algo distinto de N):
    if (p->qp_cond_N != N && MPC_acados_update_qp_solver_cond_N(c, p->qp_cond_N) != 0)
        return 0;
    
    // Modo de HPIPM. Va primero porque reinicia otros ajustes, que se reponen a sus valores originales:
    if (p->qp_modo != MPC_QP_BALANCE && p->qp_modo >= 0 && p->qp_modo < MPC_QP_N) {
        int t0 = 2, ric = 1; // valores del código generado por Acados
    
        // - Modo: elige entre rapidez y robustez (cuánto se cuida HPIPM frente a problemas mal condicionados).
        // - t0_init: con qué valores arrancan holguras y multiplicadores del punto interior (2 = heurístico).
        // - Riccati de raíz cuadrada: trabaja con factores de Cholesky, más estable numéricamente (a costa de un poco más de cálculo).
        ocp_nlp_solver_opts_set(cfg, opts, "qp_hpipm_mode", (void *)modos[p->qp_modo]); // modo de HPIPM
        ocp_nlp_solver_opts_set(cfg, opts, "qp_t0_init", &t0); // arranque del punto interior (heurístico)
        ocp_nlp_solver_opts_set(cfg, opts, "qp_cond_ric_alg", &ric); // Riccati de raíz cuadrada al condensar
        ocp_nlp_solver_opts_set(cfg, opts, "qp_ric_alg", &ric); // Riccati de raíz cuadrada al resolver
    }
    // Tope de iteraciones y arranque en caliente del QP (si se arranca con solución previa). El tope
    // no puede pasar del valor con que se generó el solver: HPIPM dimensionó su memoria con él, y
    // un QP que lo excediera escribiría fuera de ella (el programa se caía en el ciclo siguiente).
    int iter_max = p->qp_iter_max, caliente = p->qp_arranque_caliente;
    if (iter_max > MPC_GEN_QP_ITER_MAX)
        iter_max = MPC_GEN_QP_ITER_MAX;
    if (iter_max > MPC_QP_ITER_TOPE) // ver MPC_QP_ITER_TOPE: con mas, HPIPM llego a no terminar
        iter_max = MPC_QP_ITER_TOPE;
    if (iter_max < 1)
        iter_max = 1;
    // Tolerancias (después del modo, que las reinicia): la misma para las cuatro condiciones de
    // parada de HPIPM.
    if (p->qp_tol > 0.0) {
        double tol = p->qp_tol;
        ocp_nlp_solver_opts_set(cfg, opts, "qp_tol_stat", &tol); // estacionariedad
        ocp_nlp_solver_opts_set(cfg, opts, "qp_tol_eq", &tol); // igualdades (dinámica)
        ocp_nlp_solver_opts_set(cfg, opts, "qp_tol_ineq", &tol); // desigualdades (cotas)
        ocp_nlp_solver_opts_set(cfg, opts, "qp_tol_comp", &tol); // complementariedad
    }
    ocp_nlp_solver_opts_set(cfg, opts, "qp_iter_max", &iter_max); // tope de iteraciones
    if (caliente)
        ocp_nlp_solver_opts_set(cfg, opts, "qp_warm_start", &caliente); // arranque en caliente
    return 1;
}
static void riccati(double Ts, const double Qq[4], double eps, double Wu, double P[16]); // más abajo
// -------------------------------------------------------------
// Crea el solver de acados, le aplica las opciones del QP, fija las cotas de estado y entrada y
// calcula el peso terminal P (una sola vez).
// Devuelve 1 si todo salió bien, 0 si no se pudo crear o si el periodo no es el del solver generado.
int mpc_iniciar(Mpc *n, const MpcConfig *m)
{
    memset(n, 0, sizeof(*n)); // parte de cero

    // El periodo viene fijo en el código generado: si no coincide, el modelo no sirve.
    if (fabs(m->Ts - MPC_GEN_TS) > 1e-9 * MPC_GEN_TS)
        return 0;
    // La latencia se compensa con los planes recordados: no puede pasar de lo que cubren.
    if (!(m->latencia >= 0.0 && m->latencia <= (MPC_HISTORIA - 2) * m->Ts))
        return 0;
    n->cfg = *m; // copia de la configuración

    // Tamaño angular de la FOV, para decidir si el blanco se perdió:
    const double f = sqrt(m->geo.fu * m->geo.fv); // focal media (px)
    n->sigma_fov2 = (m->r_fov / f) * (m->r_fov / f); // tamaño angular de la FOV al cuadrado

    // Peso terminal P por Riccati. El peso del error de imagen (px) se pasa a ángulos con las
    // focales: cerca del centro, un error de ángulo e se ve como f e píxeles. Se evalúa con el
    // blanco a la altura del horizonte (cos mu = 1), para que P sea constante.
    const double Qq[4] = {m->W_s * m->geo.fu * m->geo.fu, 0.0, 0.0, m->W_s * m->geo.fv * m->geo.fv};
    riccati(m->Ts, Qq, m->eps_P, m->W_u, n->P);
    for (int k = 0; k < 16; ++k)
        if (!isfinite(n->P[k]))
            return 0;

    // Crea el solver y le aplica las opciones del QP:
    MPC_solver_capsule *c = MPC_acados_create_capsule();
    if (!c || MPC_acados_create(c) != 0)
        return 0;
    n->capsula = c;
    if (!opciones_qp(c, m))
        return 0;

    // Cotas de q, q_dot (etapas 1..N) y de u (etapas 0..N-1):
    ocp_nlp_config *cfg = MPC_acados_get_nlp_config(c); // configuración del solver
    ocp_nlp_dims *dims = MPC_acados_get_nlp_dims(c); // dimensiones del problema
    ocp_nlp_in *in = MPC_acados_get_nlp_in(c); // datos de entrada (cotas, parámetros)
    ocp_nlp_out *out = MPC_acados_get_nlp_out(c); // solución
    const double lbx[4] = {m->q_min[0], m->q_min[1], -m->qd_max, -m->qd_max};
    const double ubx[4] = {m->q_max[0], m->q_max[1], m->qd_max, m->qd_max};
    const double lbu[2] = {-m->u_max, -m->u_max}, ubu[2] = {m->u_max, m->u_max};
    for (int i = 1; i <= N; ++i) { // la etapa 0 no, porque ahí el estado es la medición
        ocp_nlp_constraints_model_set(cfg, dims, in, out, i, "lbx", (void *)lbx);
        ocp_nlp_constraints_model_set(cfg, dims, in, out, i, "ubx", (void *)ubx);
    }
    for (int i = 0; i < N; ++i) { // la etapa N no tiene entrada
        ocp_nlp_constraints_model_set(cfg, dims, in, out, i, "lbu", (void *)lbu);
        ocp_nlp_constraints_model_set(cfg, dims, in, out, i, "ubu", (void *)ubu);
    }
    // Costo de las holguras de las cotas de estado (blandas, etapas 1..N), en múltiplos de la escala
    // del costo de imagen W_s f^2 (acados escala holguras y W con el mismo cost_scaling). Así la
    // penalización sigue siendo exacta si cambian la focal o W_s.
    const double escala = m->W_s * m->geo.fu * m->geo.fv;
    const double z[4] = {m->W_cota * escala, m->W_cota * escala, m->W_cota * escala, m->W_cota * escala};
    const double Z[4] = {m->W_cota2 * escala, m->W_cota2 * escala, m->W_cota2 * escala, m->W_cota2 * escala};
    for (int i = 1; i <= N; ++i) {
        ocp_nlp_cost_model_set(cfg, dims, in, i, "zl", (void *)z);
        ocp_nlp_cost_model_set(cfg, dims, in, i, "zu", (void *)z);
        ocp_nlp_cost_model_set(cfg, dims, in, i, "Zl", (void *)Z);
        ocp_nlp_cost_model_set(cfg, dims, in, i, "Zu", (void *)Z);
    }
    // Peso terminal: P de Riccati es constante, así que se fija una sola vez (el reinicio del
    // solver tras un QP fallido no lo borra: no restablece los datos numéricos).
    ocp_nlp_cost_model_set(cfg, dims, in, N, "W", n->P);
    return 1;
}
// -------------------------------------------------------------
// Libera la memoria del solver de acados. Se puede llamar más de una vez sin problema.
// La "cápsula" es la estructura que genera acados para guardar todo el solver (configuración,
// dimensiones, datos del problema y memoria de trabajo). Se libera en dos pasos: primero su
// contenido y después la estructura misma.
void mpc_liberar(Mpc *n)
{
    if (n->capsula) { // solo si el solver llegó a crearse
        MPC_acados_free((MPC_solver_capsule *)n->capsula); // contenido: memoria del solver
        MPC_acados_free_capsule((MPC_solver_capsule *)n->capsula); // la estructura cápsula
        n->capsula = NULL; // evita liberarla dos veces
    }
}
// -------------------------------------------------------------
// Olvida la solución anterior: el próximo ciclo arranca desde la referencia (reenganche),
// en vez de usar la solución previa como punto de partida.
void mpc_reiniciar(Mpc *n)
{
    n->hay_solucion = 0; // sin solución previa válida
}
// ==========================================================================================
// Costo terminal (Riccati):
// -------------------------------------------------------------
// Costo terminal: DARE del doble integrador de dos ejes, A = [I T I; 0 I], B = [T^2/2 I; T I],
// con Q = blkdiag(Qq, eps I) y R = W_u I. Iteracion en forma de Joseph,
//   K = (R + B^TPB)^-1 B^TPA,  P' = (A - BK)^T P (A - BK) + Q + K^T R K,
// simetrizada en cada paso: la forma clasica, A^TPA + Q - A^TPB (R + B^TPB)^-1 B^TPA, pierde la
// simetria y diverge con R chico frente a B^TPB (W_u = 1e-2 frente a ~10^5).
static void riccati(double Ts, const double Qq[4], double eps, double Wu, double P[16])
{
    // Matrices del sistema (por filas): estado [q; q_dot], entrada u (aceleración).
    double A[16] = {0}, B[8] = {0}, Q[16] = {0};
    for (int i = 0; i < 4; ++i)
        A[5 * i] = 1.0; // diagonal de A = I
    A[0 * 4 + 2] = A[1 * 4 + 3] = Ts; // q' = q + Ts q_dot
    B[0 * 2 + 0] = B[1 * 2 + 1] = 0.5 * Ts * Ts; // efecto de u en la posición
    B[2 * 2 + 0] = B[3 * 2 + 1] = Ts; // efecto de u en la velocidad
    for (int i = 0; i < 2; ++i)
        for (int j = 0; j < 2; ++j)
            Q[i * 4 + j] = Qq[2 * i + j]; // peso de la posición
    Q[2 * 4 + 2] = Q[3 * 4 + 3] = eps; // peso chico de la velocidad
    memcpy(P, Q, sizeof(Q)); // arranque de la iteración: P = Q

    // Itera la ecuación de Riccati hasta que P deja de cambiar:
    for (int it = 0; it < 1000; ++it) {
        double PA[16], PB[8], S[4], BtPA[8], K[8], Acl[16], T[16], Pn[16];
        // Productos auxiliares PA = P A y PB = P B:
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) {
                double s = 0.0;
                for (int k = 0; k < 4; ++k)
                    s += P[i * 4 + k] * A[k * 4 + j];
                PA[i * 4 + j] = s;
            }
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 2; ++j) {
                double s = 0.0;
                for (int k = 0; k < 4; ++k)
                    s += P[i * 4 + k] * B[k * 2 + j];
                PB[i * 2 + j] = s;
            }
        // S = R + B^T P B (2x2) y B^T P A:
        for (int i = 0; i < 2; ++i) {
            for (int j = 0; j < 2; ++j) {
                double s = i == j ? Wu : 0.0;
                for (int k = 0; k < 4; ++k)
                    s += B[k * 2 + i] * PB[k * 2 + j];
                S[i * 2 + j] = s;
            }
            for (int j = 0; j < 4; ++j) {
                double s = 0.0;
                for (int k = 0; k < 4; ++k)
                    s += B[k * 2 + i] * PA[k * 4 + j];
                BtPA[i * 4 + j] = s;
            }
        }
        // Ganancia K = S^-1 B^T P A (S es 2x2: se invierte directo):
        const double det = S[0] * S[3] - S[1] * S[2];
        const double Si[4] = {S[3] / det, -S[1] / det, -S[2] / det, S[0] / det};
        for (int i = 0; i < 2; ++i)
            for (int j = 0; j < 4; ++j)
                K[i * 4 + j] = Si[i * 2] * BtPA[j] + Si[i * 2 + 1] * BtPA[4 + j];
        // Lazo cerrado Acl = A - B K:
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                Acl[i * 4 + j] = A[i * 4 + j] - B[i * 2] * K[j] - B[i * 2 + 1] * K[4 + j];
        // Forma de Joseph: P' = Acl^T P Acl + Q + K^T R K (T = P Acl es auxiliar):
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) {
                double s = 0.0;
                for (int k = 0; k < 4; ++k)
                    s += P[i * 4 + k] * Acl[k * 4 + j];
                T[i * 4 + j] = s;
            }
        double cambio = 0.0;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) {
                double s = Q[i * 4 + j] + Wu * (K[i] * K[j] + K[4 + i] * K[4 + j]);
                for (int k = 0; k < 4; ++k)
                    s += Acl[k * 4 + i] * T[k * 4 + j];
                Pn[i * 4 + j] = s;
            }
        // Simetriza P' y mide el mayor cambio relativo respecto de P:
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) {
                const double v = 0.5 * (Pn[i * 4 + j] + Pn[j * 4 + i]);
                cambio = fmax(cambio, fabs(v - P[i * 4 + j]) / (fabs(P[i * 4 + j]) + 1e-12));
                P[i * 4 + j] = v;
            }
        if (cambio < 1e-12) // convergió
            break;
    }
}
// ==========================================================================================
// Funciones auxiliares (frenado, recorrido y recuperación):
// -------------------------------------------------------------
// Limita la variable arbitraria "v" al rango [lo, hi].
static double recortar(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}
// -------------------------------------------------------------
// Cuánto avanza un eje desde (q, v) frenando con deceleración a lo más a por paso (u = -v/Ts
// recortada a +-a), hasta detenerse: la posición en que queda.
static double posicion_de_parada(double q, double v, double a, double Ts)
{
    for (int i = 0; i < 100000 && fabs(v) > 1e-12; ++i) {
        const double u = recortar(-v / Ts, -a, a);
        q += Ts * v + 0.5 * Ts * Ts * u;
        v += Ts * u;
    }
    return q;
}
// -------------------------------------------------------------
// Deceleracion del frenado suave: cfg.frenado * u_max, o u_max si frenado no esta en (0, 1]. La
// usan el plan sin blanco y la ley de fin de plan del actuador (contrato en mpc.h), que la ESP32
// debe aplicar con el mismo valor.
static double aceleracion_de_frenado(const MpcConfig *c)
{
    return (c->frenado > 0.0 && c->frenado <= 1.0 ? c->frenado : 1.0) * c->u_max;
}
// -------------------------------------------------------------
// Plan de detencion sin blanco: frenar con cfg.frenado * u_max. Antes se anulaba la velocidad en
// un solo cuadro (hasta u_max): cada perdida breve del blanco (un reinicio del estimador) era un
// para-arranca brusco. Se frena mas fuerte solo si hace falta para detenerse antes del tope hacia
// el que va el eje: la menor deceleración con la que la parada (en tiempo discreto) no lo pasa, o
// u_max si ni así alcanza. La proxima solucion parte de la referencia.
static void detenerse(Mpc *n, const double x0[4], double U[][2])
{
    const MpcConfig *c = &n->cfg;
    const double Ts = c->Ts;
    const double a_suave = aceleracion_de_frenado(c);
    for (int j = 0; j < 2; ++j) { // cada eje (pan, tilt)
        // estado del eje (si no es finito, no hay con qué frenar: u = 0)
        double v = isfinite(x0[2 + j]) ? x0[2 + j] : 0.0;
        const double q0 = isfinite(x0[j]) ? x0[j] : 0.5 * (c->q_min[j] + c->q_max[j]);
        // ¿pasa el tope hacia el que se mueve si frena con a?
        const double tope = v > 0.0 ? c->q_max[j] : c->q_min[j];
#define PASA(a) (v > 0.0 ? posicion_de_parada(q0, v, (a), Ts) > tope + 1e-9 \
                         : posicion_de_parada(q0, v, (a), Ts) < tope - 1e-9)
        double a = a_suave;
        if (v != 0.0 && PASA(a_suave)) {
            if (PASA(c->u_max))
                a = c->u_max; // no alcanza: a fondo
            else { // bisección: la menor deceleración que no lo pasa
                double lo = a_suave, hi = c->u_max;
                for (int it = 0; it < 40; ++it) {
                    const double m = 0.5 * (lo + hi);
                    if (PASA(m))
                        lo = m;
                    else
                        hi = m;
                }
                a = hi;
            }
        }
#undef PASA
        for (int i = 0; i < N; ++i) { // cada etapa del horizonte
            n->U[i][j] = recortar(-v / Ts, -a, a); // anula la velocidad, limitada a +-a
            v += Ts * n->U[i][j]; // velocidad que queda para la etapa siguiente
            U[i][j] = n->U[i][j]; // copia a la salida
        }
    }
    n->hay_solucion = 0; // no es una solución del MPC: no sirve como arranque
}
// -------------------------------------------------------------
// Lleva un ángulo de referencia al recorrido [lo, hi] del eje y anula su velocidad fuera de él.
// Más allá la referencia es inalcanzable: perseguirla con el eje en el tope daba un plan que
// invertía la velocidad en cada paso (el eje vibraba en el límite). Para la elevación, además,
// pasada la vertical la mirada cambia de rama.
static void saturar_referencia(double *ang, double *vel, double lo, double hi)
{
    if (*ang > hi || *ang < lo) { // fuera del recorrido
        *ang = *ang > hi ? hi : lo; // se lleva al límite más cercano
        *vel = 0.0; // y se frena
    }
}
// -------------------------------------------------------------
// Distancia de un ángulo al recorrido [lo, hi] (0 si está dentro).
static double distancia_al_recorrido(double a, double lo, double hi)
{
    return a < lo ? lo - a : (a > hi ? a - hi : 0.0);
}
// -------------------------------------------------------------
// Vuelta (múltiplo de 2 pi) que se suma al azimut lam para el pan, que está en q. Por defecto, la
// más cercana a q (para que q - lam no salte 2 pi). Pero si esa queda fuera del recorrido y otra
// vuelta deja al blanco más cerca del recorrido por más de "margen", se toma esa: el blanco en
// -2,9 con el pan en +2,5 está a 0,3 rad del tope -2,6, no a 0,78 del +2,6. El margen (el radio
// angular de la FOV) evita que un blanco a la espalda, con ruido, haga cruzar el pan de un tope
// al otro.
static double vuelta_del_pan(double lam, double q, double lo, double hi, double margen)
{
    const double v0 = 2.0 * M_PI * round((q - lam) / (2.0 * M_PI)); // la más cercana a q
    const double d0 = distancia_al_recorrido(lam + v0, lo, hi);
    double v = v0, d = d0;
    for (int s = -1; s <= 1; s += 2) {
        const double vs = v0 + s * 2.0 * M_PI;
        const double ds = distancia_al_recorrido(lam + vs, lo, hi);
        if (ds < d0 - margen && ds < d) {
            v = vs;
            d = ds;
        }
    }
    return v;
}
// -------------------------------------------------------------
// ¿Puede el eje j, desde (q, v), cumplir sus cotas en las etapas 1..N? Se prueba frenando a fondo
// (u = -v/Ts recortada a +-u_max): es lo que menos se aleja en el sentido del movimiento y lo que
// antes baja |v|, así que si frenando no se cumplen, no hay forma (con q dentro del recorrido;
// con q fuera, la respuesta es "no", aunque a veces se pudiera volver en un paso). Solo es
// diagnóstico (Mpc.recuperando): las cotas blandas mantienen factible el QP.
static int eje_factible(const MpcConfig *c, int j, double q, double v)
{
    // tolerancia: el QP (qp_tol = 1e-4) puede dejar el eje una fracción de urad o urad/s fuera
    const double Ts = c->Ts, tol = 1e-5;
    const double s = v > 0.0 ? 1.0 : (v < 0.0 ? -1.0 : 0.0); // sentido inicial del movimiento
    // Dos formas de frenar; basta con que una cumpla las cotas:
    //  a) anular la velocidad sin invertirla (u = -v/Ts recortada a u_max): no empuja al eje hacia
    //     el tope opuesto;
    //  b) a fondo hasta invertir la velocidad (a lo más hasta q_dot_max) y después detenerse: con v
    //     chica junto al tope se aleja menos que a), que la anula en un paso con poca deceleración.
    for (int forma = 0; forma < 2; ++forma) {
        double qq = q, vv = v;
        int cumple = 1;
        for (int i = 0; i < N && cumple; ++i) {
            double u = recortar(-vv / Ts, -c->u_max, c->u_max); // a), y b) tras invertirse
            if (forma == 1 && s * vv > 0.0)
                u = -s * fmin(c->u_max, (fabs(vv) + c->qd_max) / Ts);
            qq += Ts * vv + 0.5 * Ts * Ts * u;
            vv += Ts * u;
            cumple = qq >= c->q_min[j] - tol && qq <= c->q_max[j] + tol && fabs(vv) <= c->qd_max + tol;
        }
        if (cumple)
            return 1;
    }
    return 0;
}
// -------------------------------------------------------------
// Trayectoria de recuperación desde x0 con |u| <= u_max: cada eje frena y, si está fuera de su
// recorrido, vuelve a él (a lo más a q_dot_max, sin pasarse del borde en un paso).
static void recuperacion(const MpcConfig *c, const double x0[4], double X[N + 1][4], double U[N][2])
{
    const double Ts = c->Ts;
    memcpy(X[0], x0, sizeof(X[0]));
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < 2; ++j) {
            const double q = X[i][j], v = X[i][2 + j];
            double vt = 0.0; // velocidad buscada
            if (q > c->q_max[j])
                vt = -fmin(c->qd_max, (q - c->q_max[j]) / Ts);
            else if (q < c->q_min[j])
                vt = fmin(c->qd_max, (c->q_min[j] - q) / Ts);
            const double u = recortar((vt - v) / Ts, -c->u_max, c->u_max);
            U[i][j] = u;
            X[i + 1][j] = q + Ts * v + 0.5 * Ts * Ts * u;
            X[i + 1][2 + j] = v + Ts * u;
        }
}
// ==========================================================================================
// Ciclo del MPC:
// -------------------------------------------------------------
// Un ciclo del MPC desde el estado x0 en el instante t_a en que empieza a valer el plan (ya
// adelantado por la latencia, ver mpc_resolver): arma la referencia con la predicción del blanco,
// resuelve el QP y devuelve en U las aceleraciones del horizonte.
// Si el solver falla, usa la solución anterior desplazada. Devuelve el estado del QP
// (0 = bien), o MPC_SIN_BLANCO si ya no se sabe dónde está el blanco.
static int resolver_desde(Mpc *n, const MpcBlanco *blanco, double t_a, const double x0[4], double U[][2])
{
    // Punteros a las partes del solver que se usan abajo:
    MPC_solver_capsule *cap = (MPC_solver_capsule *)n->capsula;
    ocp_nlp_config *cfg = MPC_acados_get_nlp_config(cap); // configuración
    ocp_nlp_dims *dims = MPC_acados_get_nlp_dims(cap); // dimensiones
    ocp_nlp_in *in = MPC_acados_get_nlp_in(cap); // datos del problema (costo, cotas)
    ocp_nlp_out *out = MPC_acados_get_nlp_out(cap); // solución e inicialización
    ocp_nlp_solver *sol = MPC_acados_get_nlp_solver(cap); // estadísticas (tiempos, iteraciones)
    const double Ts = n->cfg.Ts;

    // 1. Predicción del blanco y referencias.
    // Si la incertidumbre de la posición del blanco ya supera el tamaño de la FOV, ni siquiera se
    // sabe dónde está (lleva rato sin mediciones): se frena y se devuelve MPC_SIN_BLANCO para
    // que el controlador lo busque.
    double psi[N + 1][2], psid[N + 1][2]; // dirección y velocidad predichas del blanco
    double qs[N + 1][2], qds[N + 1][2], us[N][2]; // referencia de posición, velocidad y aceleración
    // Todo el horizonte en una llamada; la covarianza, solo la del nodo 0:
    double xh[N + 1][NXI], P0[NXI * NXI];
    blanco->predecir(blanco->ctx, t_a, Ts, N + 1, xh, P0);
    if (P0[0] + P0[NXI + 1] > n->sigma_fov2) { // varianza de la posición en t_a
        detenerse(n, x0, U);
        n->ms = 0.0;
        return MPC_SIN_BLANCO;
    }
    // El pan da la vuelta: lambda se toma en la vuelta más cercana al pan actual (para que q - psi
    // no salte 2 pi), salvo que otra deje al blanco claramente más cerca del recorrido del pan
    // (vuelta_del_pan). El mismo desplazamiento sirve para todo el horizonte.
    const double vuelta = vuelta_del_pan(xh[0][0], x0[0], n->cfg.q_min[0], n->cfg.q_max[0], sqrt(n->sigma_fov2));
    for (int i = 0; i <= N; ++i) {
        const double *xi = xh[i];
        psi[i][0] = xi[0] + vuelta;
        psi[i][1] = xi[1];
        psid[i][0] = xi[2];
        psid[i][1] = xi[3];
        // La referencia no sale del recorrido de cada eje. Tilt: pasada la vertical, el tilt de
        // referencia saltaba al otro lado y el MPC alternaba entre +-u_max persiguiéndolo. Pan: con
        // el blanco más allá del tope, el plan invertía la velocidad en cada paso (vibración).
        for (int j = 0; j < 2; ++j)
            saturar_referencia(&psi[i][j], &psid[i][j], n->cfg.q_min[j], n->cfg.q_max[j]);
        // Rotación pura: para centrar al blanco basta apuntar los ejes en su dirección.
        for (int j = 0; j < 2; ++j) {
            qs[i][j] = psi[i][j];
            qds[i][j] = psid[i][j];
        }
    }
    // Aceleración de referencia: diferencia de velocidades entre nodos, limitada a +-u_max.
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < 2; ++j)
            us[i][j] = recortar((qds[i + 1][j] - qds[i][j]) / Ts, -n->cfg.u_max, n->cfg.u_max);

    // Plan previo: la solución anterior desplazada los d nodos que pasaron desde entonces (1 a 30
    // fps; 2 con la cámara USB a 15 fps o si se perdió un cuadro). Los nodos del final que quedan
    // vacíos se completan con la aceleración de referencia. Sin solución anterior, la referencia.
    // Como el problema es un QP, no cambia la solución: sirve de arranque en caliente y de respaldo.
    double Xl[N + 1][4], Ul[N][2]; // estado [q, q_dot] y entrada en cada nodo
    if (n->hay_solucion) {
        const long r = lround((t_a - n->t_sol) / Ts); // nodos transcurridos
        const int d = r < 0 ? 0 : r > N ? N : (int)r; // limitado a [0, N]
        for (int i = 0; i + d <= N; ++i)
            memcpy(Xl[i], n->X[i + d], sizeof(Xl[i])); // estados desplazados
        for (int i = 0; i < N; ++i)
            memcpy(Ul[i], i + d < N ? n->U[i + d] : us[i], sizeof(Ul[i])); // entradas desplazadas o referencia
        // Estados del final: se simulan con el doble integrador a partir de las entradas.
        for (int i = N - d + 1; i <= N; ++i)
            for (int j = 0; j < 2; ++j) {
                Xl[i][j] = Xl[i - 1][j] + Ts * Xl[i - 1][2 + j] + 0.5 * Ts * Ts * Ul[i - 1][j];
                Xl[i][2 + j] = Xl[i - 1][2 + j] + Ts * Ul[i - 1][j];
            }
    } else {
        for (int i = 0; i <= N; ++i)
            for (int j = 0; j < 2; ++j) {
                Xl[i][j] = qs[i][j];
                Xl[i][2 + j] = recortar(qds[i][j], -n->cfg.qd_max, n->cfg.qd_max); // velocidad acotada (rad/s)
            }
        for (int i = 0; i < N; ++i)
            memcpy(Ul[i], us[i], sizeof(Ul[i]));
    }
    // El primer nodo es siempre el estado medido:
    for (int j = 0; j < 4; ++j)
        Xl[0][j] = x0[j];

    // 2. Pesos y referencias de cada etapa: y = [q; u] contra [q*; u*].
    // El error de imagen se aproxima con el error angular q - q*, linealizando el rumbo alrededor
    // del blanco centrado: s - s* ~ [fu cos(mu) (q_pan - lambda); fv (q_tilt - mu)]. Por eso el
    // peso del pan se multiplica por cos^2(mu): con el blanco alto, un error de pan casi no lo
    // mueve en la imagen.
    for (int i = 0; i < N; ++i) {
        const double c = cos(psi[i][1]);
        double W[NY * NY] = {0};
        W[0 * NY + 0] = n->cfg.W_s * n->cfg.geo.fu * n->cfg.geo.fu * c * c; // pan
        W[1 * NY + 1] = n->cfg.W_s * n->cfg.geo.fv * n->cfg.geo.fv; // tilt
        W[2 * NY + 2] = W[3 * NY + 3] = n->cfg.W_u; // corrección respecto del feedforward
        double y[NY] = {qs[i][0], qs[i][1], us[i][0], us[i][1]};
        ocp_nlp_cost_model_set(cfg, dims, in, i, "yref", y);
        ocp_nlp_cost_model_set(cfg, dims, in, i, "W", W);
    }
    // Costo terminal: penaliza alejarse de la referencia al final del horizonte, con el peso P
    // de Riccati (fijado una vez en mpc_iniciar). Aquí solo cambia la referencia.
    const double vmax = n->cfg.qd_max;
    double ye[4] = {qs[N][0], qs[N][1], recortar(qds[N][0], -vmax, vmax), recortar(qds[N][1], -vmax, vmax)};
    ocp_nlp_cost_model_set(cfg, dims, in, N, "yref", ye);

    // 3. Estado inicial fijo (cota inferior = superior = medición) y punto de arranque del solver.
    ocp_nlp_constraints_model_set(cfg, dims, in, out, 0, "lbx", Xl[0]);
    ocp_nlp_constraints_model_set(cfg, dims, in, out, 0, "ubx", Xl[0]);
    for (int i = 0; i <= N; ++i) {
        ocp_nlp_out_set(cfg, dims, out, in, i, "x", Xl[i]);
        if (i < N)
            ocp_nlp_out_set(cfg, dims, out, in, i, "u", Ul[i]);
    }
    // Guarda: un dato no finito (NaN o inf) deja la memoria de HPIPM inservible (ni el reinicio
    // la limpia) y el solver puede quedarse iterando. Pasa con un estimador divergido.
    int entradas_finitas = 1;
    for (int i = 0; i <= N; ++i) {
        for (int j = 0; j < 4; ++j)
            entradas_finitas &= isfinite(Xl[i][j]);
        for (int j = 0; j < 2; ++j)
            entradas_finitas &= isfinite(psi[i][j]) && isfinite(psid[i][j]) && isfinite(qs[i][j]) && isfinite(qds[i][j])
                                && (i == N || (isfinite(us[i][j]) && isfinite(Ul[i][j])));
    }
    if (entradas_finitas) { // para el overlay: solo se guardan
        n->t_a = t_a;
        memcpy(n->psi_h, psi, sizeof(psi));
    }
    // Diagnóstico: ¿se pueden cumplir las cotas de estado desde x0? Si no, el QP igual es factible
    // (cotas blandas) y las viola lo menos posible, frenando y volviendo al recorrido.
    n->recuperando = 0;
    if (entradas_finitas)
        for (int j = 0; j < 2; ++j)
            n->recuperando |= !eje_factible(&n->cfg, j, x0[j], x0[2 + j]);
    // Una sola iteración: con costo y dinámica lineales, el QP ya es el problema completo. Si hay
    // datos malos, no se llama al solver.
    int estado = entradas_finitas ? 0 : -1;
    n->ms = 0.0; // estadísticas del ciclo
    n->qp_iter = 0;
    n->ms_qp = 0.0;
    if (entradas_finitas) {
        estado = MPC_acados_solve(cap);
        double t = 0.0, tq = 0.0;
        int it = 0;
        ocp_nlp_get(sol, "time_tot", &t); // tiempo total (s)
        ocp_nlp_get(sol, "time_qp", &tq); // tiempo del QP (s)
        ocp_nlp_get(sol, "qp_iter", &it); // iteraciones de HPIPM
        n->ms = 1e3 * t;
        n->ms_qp = 1e3 * tq;
        n->qp_iter = it;
    }

    // 4. Se lee la solución y se comprueba que sea finita.
    double Xs[N + 1][4], Us[N][2];
    int finita = 1;
    for (int i = 0; i <= N; ++i) {
        ocp_nlp_out_get(cfg, dims, out, i, "x", Xs[i]);
        if (i < N)
            ocp_nlp_out_get(cfg, dims, out, i, "u", Us[i]);
        for (int j = 0; j < 4; ++j)
            finita &= isfinite(Xs[i][j]);
        if (i < N)
            finita &= isfinite(Us[i][0]) && isfinite(Us[i][1]);
    }
    // Un QP fallido (paso mínimo o NaN en HPIPM) deja la memoria del solver inservible: sin
    // reiniciarla, la iteración siguiente puede quedar girando indefinidamente.
    if (estado != 0 || !finita)
        MPC_acados_reset(cap, 1, 0, 0, 0);
    // Qué plan se usa, de mejor a peor:
    if (estado == 0 && finita) { // a) la solución nueva
        memcpy(n->X, Xs, sizeof(Xs));
        memcpy(n->U, Us, sizeof(Us));
        n->t_sol = t_a;
        n->hay_solucion = 1;
    } else if (n->hay_solucion && entradas_finitas && !n->recuperando) { // b) la anterior desplazada
        memcpy(n->U, Ul, sizeof(Ul));
        memcpy(n->X, Xl, sizeof(Xl));
        n->t_sol = t_a;
    } else if (entradas_finitas) { // c) recuperación: frenar y volver al recorrido
        // (antes era la aceleración de referencia: con el blanco quieto, u = 0 y el eje seguía
        // lanzado, aun por sobre q_dot_max)
        double Xr[N + 1][4];
        recuperacion(&n->cfg, x0, Xr, n->U);
        n->hay_solucion = 0; // no es una solución del MPC: no sirve como arranque
    } else { // d) frenar: no hay referencia utilizable
        detenerse(n, x0, U);
        return estado;
    }
    // Copia el plan elegido a la salida:
    for (int i = 0; i < N; ++i) {
        U[i][0] = n->U[i][0];
        U[i][1] = n->U[i][1];
    }
    return estado;
}
// -------------------------------------------------------------
// Lleva x0, medido en t_a, hasta t_fin con lo que el actuador ejecuta en ese intervalo de los
// planes ya enviados, con la misma regla que la ESP32 (contrato en mpc.h), suponiendo que todos
// llegan a tiempo:
//  - plan activo en s: el de mayor hist_t entre los que ya empezaron (hist_t <= s);
//  - en [hist_t + k Ts, hist_t + (k + 1) Ts) aplica su U[k];
//  - pasado el horizonte, cada eje frena con aceleracion_de_frenado hasta v = 0 y se queda quieto
//    (antes era u = 0, velocidad constante sin fin: la ESP32 no puede hacer eso con la UART
//    cortada);
//  - sin plan activo (antes del primero recordado), u = 0.
// Se integra por tramos el doble integrador exacto. Los tramos se cortan donde cambia u: en los
// nodos del plan activo, en cada hist_t futuro (cambia el plan activo) y en el instante en que un
// eje que frena llega a v = 0.
static void adelantar_x0(const Mpc *n, double t_a, double t_fin, const double x0[4], double xp[4])
{
    const double Ts = n->cfg.Ts, eps = 1e-6 * Ts, a_fr = aceleracion_de_frenado(&n->cfg);
    memcpy(xp, x0, 4 * sizeof(double));
    double s = t_a;
    while (s < t_fin - eps) {
        int act = -1; // plan activo en s: el que empezó más tarde sin pasar de s
        for (int h = 0; h < n->hist_n; ++h)
            if (n->hist_t[h] <= s + eps && (act < 0 || n->hist_t[h] > n->hist_t[act]))
                act = h;
        double u[2] = {0.0, 0.0}, fin = t_fin, t_para[2] = {INFINITY, INFINITY};
        if (act >= 0) {
            const int k = (int)floor((s - n->hist_t[act]) / Ts + 1e-6);
            if (k < N) {
                u[0] = n->hist_U[act][k][0];
                u[1] = n->hist_U[act][k][1];
                fin = fmin(fin, n->hist_t[act] + (k + 1) * Ts);
            } else { // plan agotado: frenado de seguridad, eje por eje
                for (int j = 0; j < 2; ++j)
                    if (xp[2 + j] != 0.0) {
                        u[j] = -copysign(a_fr, xp[2 + j]);
                        t_para[j] = s + fabs(xp[2 + j]) / a_fr;
                        fin = fmin(fin, t_para[j]);
                    }
            }
        }
        for (int h = 0; h < n->hist_n; ++h) // un plan que empieza antes corta el tramo
            if (n->hist_t[h] > s + eps && n->hist_t[h] < fin)
                fin = n->hist_t[h];
        const double dt = fin - s;
        for (int j = 0; j < 2; ++j) {
            xp[j] += dt * xp[2 + j] + 0.5 * dt * dt * u[j];
            xp[2 + j] += dt * u[j];
            if (t_para[j] <= fin) // se detuvo justo en fin: v = 0 exacto, sin residuo de redondeo
                xp[2 + j] = 0.0;
        }
        s = fin;
    }
}
// -------------------------------------------------------------
// Un ciclo: compensa la latencia del actuador (el plan vale desde t_p = t_a + latencia, y x0 se
// adelanta hasta t_p con lo que ya se envió), resuelve y recuerda el plan enviado.
int mpc_resolver(Mpc *n, const MpcBlanco *blanco, double t_a, const double x0[4], double U[][2])
{
    const double t_p = t_a + n->cfg.latencia;
    double xp[4];
    adelantar_x0(n, t_a, t_p, x0, xp);
    const int estado = resolver_desde(n, blanco, t_p, xp, U);
    // Se recuerda lo que se envía, sea cual sea el plan (solución, respaldo o frenado). Un plan
    // con el mismo instante de inicio que uno guardado (t_a repetido) lo reemplaza.
    int h = -1;
    for (int k = 0; k < n->hist_n; ++k)
        if (fabs(n->hist_t[k] - t_p) < 1e-6 * n->cfg.Ts)
            h = k;
    if (h < 0) {
        h = n->hist_pos;
        n->hist_pos = (n->hist_pos + 1) % MPC_HISTORIA;
        if (n->hist_n < MPC_HISTORIA)
            n->hist_n++;
    }
    n->hist_t[h] = t_p;
    memcpy(n->hist_U[h], U, sizeof(n->hist_U[h]));
    return estado;
}
// -------------------------------------------------------------
// Rumbo predicho del blanco en cada nodo del horizonte (para dibujarlo en el dashboard).
int mpc_horizonte_rumbo(const Mpc *n, double r[][2])
{
    if (!n->hay_solucion)
        return 0;
    for (int i = 0; i <= N; ++i) {
        geo_rumbo(&n->cfg.geo, n->X[i], n->psi_h[i], r[i]);
        r[i][0] -= n->cfg.geo.cu; // relativo al centro de la imagen
        r[i][1] -= n->cfg.geo.cv;
    }
    return N + 1;
}
