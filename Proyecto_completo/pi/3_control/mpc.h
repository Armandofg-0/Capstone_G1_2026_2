// mpc.h: MPC lineal que mantiene al blanco centrado en la imagen de una cámara montada en una
// torreta pan-tilt (rotación pura), sobre el solver que genera acados (codegen/mpc.py).
//
// Modelo:
//  - Estado x = [q; q_dot] (pan, tilt), entrada u = q_ddot: doble integrador exacto con periodo Ts.
//  - El blanco no es un estado del MPC: entra como una predicción externa de su dirección
//    psi = [lambda; mu] y sus derivadas (MpcBlanco, normalmente el EKF).
//  - Costo: error angular q - psi (aproxima el error de imagen; el pan pesa cos^2(mu)), corrección
//    respecto de la aceleración que exige el blanco (feedforward) y costo terminal de Riccati.
//  - Restricciones: |u| <= u_max dura; recorrido de q y |q_dot| <= qd_max blandas (holgura con
//    costo L1 + L2: si no se pueden cumplir, el QP sigue siendo factible y las viola lo menos posible).
//
// Flujo de mpc_resolver (cada ciclo):
//   0. Latencia: el plan empieza a actuar en t_p = t_a + latencia, así que x0 se adelanta hasta t_p
//      con lo que el actuador aún ejecutará de los planes ya enviados.
//   1. Referencia: con el blanco predicho desde t_p, q*_i = psi_i, q_dot*_i = psi_dot_i y
//      u*_i = (q_dot*_{i+1} - q_dot*_i) / Ts. Sin blanco ubicado: plan de frenado (MPC_SIN_BLANCO).
//   2. Arranque en caliente: la solución anterior desplazada (o la referencia si no hay).
//   3. Un QP (con costo y dinámica lineales es la solución exacta).
//   4. Respaldo si falla: la solución anterior desplazada o, sin ella, el plan de recuperación.
//
// Contrato con el actuador (ESP32). El adelanto de x0 solo es exacto si el actuador hace lo mismo
// que el modelo:
//  - Una sola base de tiempo, el reloj de la ESP32: t_a es el t_estado de su reporte y cada plan
//    viaja con t_inicio = t_a + cfg.latencia.
//  - Plan vigente en s: entre los que ya empezaron (t_inicio <= s) y llegaron, el de mayor
//    t_inicio. Uno tardío entra en el nodo que le toca, k = floor((s - t_inicio) / Ts).
//  - Fin de plan: pasado t_inicio + N Ts sin otro plan, cada eje frena con cfg.frenado * u_max hasta
//    detenerse (si se corta la comunicación, la torreta se detiene sola).
//  - Antes del primer plan recordado se supone u = 0.
// cfg.latencia debe cubrir el p99 de la latencia real: un plan tardío no se modela.
#ifndef MPC_H
#define MPC_H

#include "geometria.h"
#include "mpc_codegen.h" // generado por codegen/mpc.py: MPC_GEN_TS, MPC_GEN_N y MPC_GEN_QP_ITER_MAX

#ifdef __cplusplus
extern "C" {
#endif

// ==========================================================================================
// Tamaños y constantes:
// -------------------------------------------------------------
#define MPC_HORIZONTE MPC_GEN_N // nodos del horizonte (fijado al generar el solver)
#define MPC_NXI 6                // estado del blanco: [lambda, mu, lambda_dot, mu_dot, lambda_ddot, mu_ddot]
// -------------------------------------------------------------
// Blanco no ubicado (Var(lambda) + Var(mu) mayor que la FOV al cuadrado): U es un plan de frenado.
#define MPC_SIN_BLANCO (-2)
// -------------------------------------------------------------
// Tope absoluto de iteraciones de HPIPM: con más, HPIPM llegó a no terminar (normal: ~20).
#define MPC_QP_ITER_TOPE 40
// -------------------------------------------------------------
// Planes enviados que se recuerdan para compensar la latencia (latencia <= (MPC_HISTORIA - 2) Ts).
#define MPC_HISTORIA 12 // a 50 fps: latencia hasta 0,2 s
// ==========================================================================================
// Tipos:
// -------------------------------------------------------------
// Modos del QP de HPIPM:
typedef enum { MPC_QP_BALANCE = 0, MPC_QP_SPEED, MPC_QP_SPEED_ABS, MPC_QP_ROBUST, MPC_QP_N } MpcQpModo;
// -------------------------------------------------------------
// Configuración del MPC:
typedef struct {
    Geometria geo;              // intrínsecos: focales (px) y punto principal = centro objetivo (px)
    double Ts;                  // periodo (s); debe ser el del solver generado (MPC_GEN_TS)
    double q_min[2], q_max[2];  // recorrido de pan y tilt (rad)
    double qd_max;              // tope de velocidad por eje (rad/s)
    double u_max;               // tope de aceleración por eje (rad/s^2)
    double r_fov;               // radio útil de la imagen (px): decide si el blanco se perdió
    double latencia;            // s desde que mpc_resolver devuelve U hasta que el actuador lo ejecuta
                                //   (0 si x0 ya corresponde al instante en que empieza el plan)
    double frenado;             // fracción de u_max con que se frena sin blanco (0..1]
    double W_s;                 // peso del error de imagen (px^-2); en ángulos pesa W_s f^2
    double W_u;                 // peso de la corrección respecto del feedforward ((rad/s^2)^-2)
    double eps_P;               // peso chico del error de velocidad en el costo terminal
    double W_cota;              // costo L1 de la holgura de las cotas de estado (múltiplos de W_s f^2)
    double W_cota2;             // costo L2 de esa holgura (múltiplos de W_s f^2)
    int qp_iter_max;            // tope de iteraciones de HPIPM (acotado a MPC_GEN_QP_ITER_MAX y MPC_QP_ITER_TOPE)
    int qp_modo;                // MpcQpModo
    int qp_arranque_caliente;   // 0 no, 1 primales, 2 primales y duales
    int qp_cond_N;              // bloques de condensación parcial (MPC_HORIZONTE: sin condensar)
    double qp_tol;              // tolerancia de HPIPM; <= 0: la del modo
} MpcConfig;
// -------------------------------------------------------------
// Valores por defecto.
MpcConfig mpc_config_por_defecto(void);
// -------------------------------------------------------------
// Predicción del blanco en todo el horizonte: xi[i] = xi(t_a + i Ts) para i = 0..n-1, y la
// covarianza P0 = P(t_a) del nodo 0 (6x6, por filas), que basta para decidir si está ubicado.
// Sin estimación válida, P0 debe ser infinita (o mayor que la FOV): así el MPC frena.
typedef void (*MpcPredecir)(const void *ctx, double t_a, double Ts, int n, double xi[][MPC_NXI],
                            double P0[MPC_NXI * MPC_NXI]);
// -------------------------------------------------------------
// Blanco que recibe el MPC: la función de predicción y su contexto.
typedef struct {
    MpcPredecir predecir;
    const void *ctx; // lo que recibe predecir
} MpcBlanco;
// -------------------------------------------------------------
// Estado completo del MPC (solver, última solución e historia de planes):
typedef struct {
    MpcConfig cfg;
    double sigma_fov2;  // (r_fov / f)^2: tamaño angular de la FOV al cuadrado
    double P[16];       // peso terminal de Riccati (4x4, por filas), fijo
    void *capsula;      // MPC_solver_capsule (el solver de acados)
    int hay_solucion;   // 1 si X y U son una solución válida del MPC (sirven de arranque)
    double X[MPC_HORIZONTE + 1][4], U[MPC_HORIZONTE][2]; // última solución: x = [q; q_dot] y u
    double t_sol;       // instante de X y U
    double ms;          // tiempo del solver en el último ciclo (ms)
    int qp_iter;        // iteraciones de HPIPM en el último ciclo
    double ms_qp;       // de ese tiempo, el del QP (ms)
    int recuperando;    // 1 si desde x0 no se podían cumplir las cotas de estado (se violan lo mínimo)
    // Últimos planes enviados (buffer circular): instante en que empieza cada uno y sus aceleraciones.
    double hist_t[MPC_HISTORIA], hist_U[MPC_HISTORIA][MPC_HORIZONTE][2];
    int hist_n, hist_pos;
    // Para dibujar: t_a y la dirección predicha del blanco en cada nodo del último ciclo válido.
    double t_a, psi_h[MPC_HORIZONTE + 1][2];
} Mpc;
// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Crea el solver y calcula P. Devuelve 0 si falla o si cfg->Ts no es el del solver generado.
int mpc_iniciar(Mpc *mpc, const MpcConfig *cfg);
// Libera la memoria del solver.
void mpc_liberar(Mpc *mpc);
// -------------------------------------------------------------
// Olvida la solución anterior (el próximo ciclo arranca desde la referencia).
void mpc_reiniciar(Mpc *mpc);
// -------------------------------------------------------------
// Resuelve desde x0 = [q; q_dot], medido en t_a. Escribe en U (MPC_HORIZONTE x 2) las aceleraciones
// del horizonte, que valen desde t_a + cfg.latencia. Devuelve 0 si el QP se resolvió, el estado de
// acados si falló (U es el respaldo) o MPC_SIN_BLANCO.
int mpc_resolver(Mpc *mpc, const MpcBlanco *blanco, double t_a, const double x0[4], double U[][2]);
// -------------------------------------------------------------
// Rumbo (px, relativo al centro) del blanco predicho en cada nodo del plan, para dibujarlo.
// Devuelve N + 1, o 0 si no hay solución.
int mpc_horizonte_rumbo(const Mpc *mpc, double r[][2]);

#ifdef __cplusplus
}
#endif

#endif /* MPC_H */
