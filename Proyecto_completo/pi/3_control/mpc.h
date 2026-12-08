// mpc.h: MPC lineal para mantener un blanco centrado en la imagen de una camara montada en una
// torreta pan-tilt con rotacion pura, sobre el solver que genera acados (codegen/mpc.py).

// Ideas clave:
// Modelo: estado x = [q; q_dot] (pan, tilt), entrada u = q_ddot, doble integrador exacto con
// periodo T_s. El blanco no es un estado del MPC: entra como una prediccion externa de su
// direccion psi = [lambda; mu] vista desde la interseccion de los ejes, con sus derivadas
// (MpcBlanco). Costo (lineal): error angular q - q*, que aproxima el error de imagen (el pan
// pesa cos^2(mu)), correccion respecto del feedforward que exige el blanco y terminal de Riccati
// sobre x_N - x*_N (P fija, calculada al iniciar). Restricciones: cotas duras de q, q_dot y u.
//
// Por ciclo:
//  0. Latencia del actuador (cfg.latencia > 0): el plan que se calcula ahora recien empieza a
//     actuar en t_p = t_a + latencia. x0 (medido en t_a) se adelanta hasta t_p con lo que el
//     actuador todavia va a ejecutar de los planes ya enviados, y el horizonte empieza en t_p.
//     Sin esto, un solo ciclo de retardo bastaba para que el lazo oscilara.
//  1. Fuera del solver, con el blanco predicho desde t_p: psi_hat_i, la mirada
//     q*_i = psi_hat_i, q_dot*_i = psi_dot_hat_i y u*_i = (q_dot*_{i+1} - q_dot*_i)/T_s.
//  2. Arranque en caliente: la solucion anterior desplazada los nodos que pasaron desde su t_a,
//     con u*_i en las etapas que quedan libres; sin solucion, la referencia recortada.
//  3. Cotas de estado blandas (holgura con costo L1 + L2, generadas en codegen/mpc.py): si desde
//     x0 se pueden cumplir, el plan las cumple; si no (eje fuera del recorrido, sobre q_dot_max o
//     sin distancia para frenar), el QP sigue siendo factible y las viola lo menos posible.
//  4. Un QP desde x0 (con costo y dinamica lineales, es la solucion exacta).
//  5. Respaldo: si el QP falla o la solucion no es finita, la anterior desplazada; sin ella, el
//     plan de recuperacion (nunca u = 0 con el eje lanzado).
// La referencia del pan se toma en la vuelta alcanzable y se satura a su recorrido, como la
// elevacion al del tilt.
//
// Contrato con el actuador (ESP32). El adelanto de x0 (paso 0) solo es exacto si el actuador hace
// lo mismo que el modelo; por eso esta regla es parte de la interfaz (docs/LATENCIA_VARIABLE.md, 3.1
// y 3.2):
//  - Una sola base de tiempo: el reloj de la ESP32. t_a (el instante de x0) es el t_estado del
//    reporte de la ESP32, no el de captura de la camara, y la prediccion del blanco usa ese mismo
//    reloj. Cada plan viaja con t_inicio = t_a + cfg.latencia.
//  - Plan vigente en el instante s: entre los planes que ya empezaron (t_inicio <= s) y que ya
//    llegaron, el de mayor t_inicio. Un plan que llega antes de su t_inicio espera; uno que llega
//    tarde entra en el nodo que le toca, k = floor((s - t_inicio)/T_s), sin volver a k = 0; uno
//    con t_inicio anterior al del vigente no se ejecuta nunca.
//  - Fin de plan: pasado t_inicio + N T_s sin otro plan, cada eje frena por separado con
//    cfg.frenado * u_max (u_max si frenado no esta en (0, 1]) hasta velocidad 0 y queda quieto.
//    Asi, si se corta la comunicacion, la torreta se detiene sola.
//  - Antes del primer plan recordado, el modelo supone u = 0 (los ejes arrancan quietos).
// El MPC supone que cada plan llega a tiempo. Uno tardio es un error que no se modela: por eso
// cfg.latencia debe cubrir el p99 de la latencia real (los tardios quedan en ~1 %).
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
// El blanco ya no esta ubicado (tr P_psi(t_a) mayor que la FOV al cuadrado): U es un plan de
// detencion y quien llama deberia pasar a buscarlo.
#define MPC_SIN_BLANCO (-2)
// -------------------------------------------------------------
// Tope de iteraciones de HPIPM que no se pasa nunca, aunque el solver se haya generado con uno
// mayor. Con SPEED_ABS y condensacion parcial, una secuencia de QPs infactibles dejaba a HPIPM en
// un bucle sin fin a partir de ~45 iteraciones (banco del 2026-12-02); en operacion normal no se
// pasa de ~20.
#define MPC_QP_ITER_TOPE 40
// -------------------------------------------------------------
// Planes enviados que se recuerdan para compensar la latencia; la latencia no puede pasar de
// (MPC_HISTORIA - 2) periodos.
#define MPC_HISTORIA 12 // a 50 fps: latencia hasta 0,2 s
// ==========================================================================================
// Tipos:
// -------------------------------------------------------------
// Modos del QP de HPIPM:
typedef enum { MPC_QP_BALANCE = 0, MPC_QP_SPEED, MPC_QP_SPEED_ABS, MPC_QP_ROBUST, MPC_QP_N } MpcQpModo;
// -------------------------------------------------------------
// Configuración del MPC:
typedef struct {
    Geometria geo;              // intrinsecos: focales (px) y punto principal = s* (px)
    double Ts;                  // periodo (s); debe ser el del solver generado (MPC_GEN_TS)
    double q_min[2], q_max[2];  // recorrido de pan y tilt (rad); el del tilt acota la elevacion predicha
    double qd_max;              // tope de velocidad por eje (rad/s)
    double u_max;               // tope de aceleracion por eje (rad/s^2)
    double r_fov;               // radio util de la imagen (px): para decidir si el blanco se perdio
    double latencia;            // s desde que mpc_resolver devuelve U hasta que el actuador empieza a
                                //   ejecutarlo (camara + calculo + comunicacion); 0 si quien llama ya
                                //   entrega x0 en el instante en que empieza a valer el plan
    double frenado;             // fraccion de u_max con que se frena sin blanco (0..1]; se frena mas
                                //   fuerte solo si hace falta para no pasar el tope del eje
    double W_s;                 // peso del error de imagen (px^-2); en angulos pesa W_s f^2
    double W_u;                 // correccion respecto del feedforward ((rad/s^2)^-2)
    double eps_P;               // regularizacion del error de velocidad en el costo terminal
    double W_cota;              // costo L1 de la holgura de las cotas de estado, en multiplos de W_s f^2;
                                //   grande para que la penalizacion sea exacta (ver mpc.c)
    double W_cota2;             // costo L2 de esa holgura, en multiplos de W_s f^2
    int qp_iter_max;            // tope de iteraciones de HPIPM (la solucion con el tope se acepta);
                                //   se limita a MPC_GEN_QP_ITER_MAX (el valor con que se genero el
                                //   solver) y a MPC_QP_ITER_TOPE
    int qp_modo;                // MpcQpModo
    int qp_arranque_caliente;   // 0 no, 1 primales, 2 primales y duales
    int qp_cond_N;              // bloques de condensacion parcial (= MPC_HORIZONTE: sin condensar)
    double qp_tol;              // tolerancia de HPIPM (estacionariedad, igualdades, desigualdades y
                                //   complementariedad); <= 0: la del modo
} MpcConfig;
// -------------------------------------------------------------
// Valores por defecto (los del informe del proyecto de origen; ver docs/DISENO.md).
MpcConfig mpc_config_por_defecto(void);
// -------------------------------------------------------------
// Prediccion del blanco en todo el horizonte, en una sola llamada: escribe xi[i] = xi(t_a + i Ts)
// para i = 0..n-1 y la covarianza P0 = P(t_a) del primer nodo (6x6, por filas, mismo orden que
// xi). Solo hace falta la covarianza del nodo 0 (para decidir si el blanco esta ubicado), asi que
// los demas nodos propagan solo el estado. Para instantes anteriores o iguales al de la
// estimacion, devuelve la estimacion. Sin estimacion valida, P0 debe salir con varianza infinita
// (o mayor que la FOV): asi el MPC frena en vez de perseguir un blanco inexistente.
typedef void (*MpcPredecir)(const void *ctx, double t_a, double Ts, int n, double xi[][MPC_NXI],
                            double P0[MPC_NXI * MPC_NXI]);
// -------------------------------------------------------------
// Blanco que recibe el MPC: la funcion de prediccion y su contexto.
typedef struct {
    MpcPredecir predecir;
    const void *ctx; // lo que recibe predecir
} MpcBlanco;
// -------------------------------------------------------------
// Estado completo del MPC (solver, ultima solucion e historia de planes):
typedef struct {
    MpcConfig cfg;
    double sigma_fov2;  // (r_fov/f)^2: escala angular de la FOV, para decidir si el blanco se perdio
    double P[16];       // peso terminal de Riccati (4x4, por filas), fijo
    void *capsula;      // MPC_solver_capsule
    int hay_solucion;
    double X[MPC_HORIZONTE + 1][4], U[MPC_HORIZONTE][2]; // ultima solucion: x = [q; q_dot] y u
    double t_sol;       // t_a de X y U
    double ms;          // tiempo del solver en el ultimo ciclo (ms)
    int qp_iter;        // iteraciones de HPIPM en el ultimo ciclo
    double ms_qp;       // de ese tiempo, el del QP (ms)
    // 1 si en el ultimo ciclo x0 no permitia cumplir las cotas de estado (fuera del recorrido, sobre
    // q_dot_max o sin distancia para frenar): el plan las viola lo menos posible (cotas blandas).
    int recuperando;
    // Ultimos planes enviados (para compensar la latencia): instante en que empieza a actuar
    // cada uno (t_a + latencia) y sus aceleraciones. Buffer circular.
    double hist_t[MPC_HISTORIA], hist_U[MPC_HISTORIA][MPC_HORIZONTE][2];
    int hist_n, hist_pos;
    // Del ultimo ciclo con entradas finitas (para dibujar): t_a y las psi_hat_i con que se armo
    // el solver.
    double t_a, psi_h[MPC_HORIZONTE + 1][2];
} Mpc;
// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Crea el solver y calcula P. Devuelve 0 si no se pudo crear o si cfg->Ts no es el del solver generado.
int mpc_iniciar(Mpc *n, const MpcConfig *cfg);
// Libera la memoria del solver.
void mpc_liberar(Mpc *n);
// -------------------------------------------------------------
// Olvida la solucion anterior (el proximo ciclo se inicializa con la referencia).
void mpc_reiniciar(Mpc *n);
// -------------------------------------------------------------
// Resuelve desde x0 = [q; q_dot], el estado medido en el instante t_a. Escribe en U
// (MPC_HORIZONTE x 2) las aceleraciones del horizonte, que valen desde t_a + cfg.latencia. Devuelve 0 si el QP se resolvio, el estado de acados si fallo (U es
// entonces el respaldo) o MPC_SIN_BLANCO.
int mpc_resolver(Mpc *n, const MpcBlanco *blanco, double t_a, const double x0[4], double U[][2]);
// -------------------------------------------------------------
// Rumbo r_i - s* del blanco predicho en cada etapa del plan (i = 0..N), con q_i = X[i] y las
// psi_h guardadas. Devuelve N + 1, o 0 si no hay solucion.
int mpc_horizonte_rumbo(const Mpc *n, double r[][2]);

#ifdef __cplusplus
}
#endif

#endif /* MPC_H */
