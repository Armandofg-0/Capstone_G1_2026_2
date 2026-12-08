// MPC lineal (pi/3_control/mpc.h).
//
// Lazo cerrado ideal: el blanco lo describe una prediccion de Singer (blanco_singer.h) con
// covarianza chica; cada ciclo se aplica U[0] durante T_s con la dinamica exacta del doble
// integrador.
#include <string.h>

#include "acados_c/ocp_nlp_interface.h"
#include "acados_solver_MPC.h" // para forzar tolerancias en tope_de_iteraciones_acotado
#include "blanco_singer.h"
#include "mpc.h"
#include "plan.h"
#include "protocolo.h"
#include "prueba.h"

static Mpc nm;
static BlancoSinger bs;
static MpcBlanco ekf;

// El MPC ve el blanco a traves del predictor de Singer de bs.
static void sincronizar(void)
{
    ekf.predecir = blanco_singer_predecir;
    ekf.ctx = &bs;
}

// Blanco en psi con velocidad psi_dot conocidas (covarianza chica), en t = 0. Un solo modo de Singer,
// casi sin maniobras: el blanco sigue la velocidad dada.
static void blanco(const MpcConfig *p, double lam, double mu, double lamd, double mud)
{
    (void)p;
    memset(&bs, 0, sizeof(bs));
    bs.t0 = 0.0;
    bs.tau_m = 5.0;
    bs.sigma_m = 1e-3;
    bs.phi = 1.0;
    bs.xi[0] = lam;
    bs.xi[1] = mu;
    bs.xi[2] = lamd;
    bs.xi[3] = mud;
    for (int i = 0; i < 6; ++i)
        bs.P[i * MPC_NXI + i] = 1e-8;
    sincronizar();
}
//---------------------------------------------------------------------------
// Fuerza que el QP falle: cotas de u contradictorias (lbu > ubu) en la ultima etapa lo hacen
// infactible, y mpc_resolver no las reescribe. Con si = 0 repone las de la configuracion. (Antes se
// forzaba con un x0 infactible, pero ahora el MPC relaja las cotas de estado y ese QP se resuelve.)
static void qp_infactible(int si)
{
    MPC_solver_capsule *c = nm.capsula;
    const double um = nm.cfg.u_max;
    const double lbu[2] = {si ? 1.0 : -um, si ? 1.0 : -um}, ubu[2] = {si ? -1.0 : um, si ? -1.0 : um};
    ocp_nlp_config *cfg = MPC_acados_get_nlp_config(c);
    ocp_nlp_dims *dims = MPC_acados_get_nlp_dims(c);
    ocp_nlp_in *in = MPC_acados_get_nlp_in(c);
    ocp_nlp_out *out = MPC_acados_get_nlp_out(c);
    ocp_nlp_constraints_model_set(cfg, dims, in, out, MPC_HORIZONTE - 1, "lbu", (void *)lbu);
    ocp_nlp_constraints_model_set(cfg, dims, in, out, MPC_HORIZONTE - 1, "ubu", (void *)ubu);
}

// Doble integrador exacto durante T_s con la primera accion del plan.
static void paso(double x[4], double U[][2], double Ts)
{
    for (int j = 0; j < 2; ++j) {
        x[j] += Ts * x[2 + j] + 0.5 * Ts * Ts * U[0][j];
        x[2 + j] += Ts * U[0][j];
    }
}
//---------------------------------------------------------------------------
// Corre n ciclos desde q = 0 en reposo. Devuelve el error de imagen final (px) y la mayor
// aceleracion aplicada |u| (rad/s^2).
static double correr(const MpcConfig *p, int n, double *u_abs_max, int *fallos)
{
    double x[4] = {0, 0, 0, 0}, U[MPC_HORIZONTE][2];
    const Geometria g = p->geo;
    *u_abs_max = 0.0;
    *fallos = 0;
    mpc_reiniciar(&nm);
    double err = 0.0;
    for (int k = 0; k < n; ++k) {
        const double t = k * p->Ts;
        *fallos += mpc_resolver(&nm, &ekf, t, x, U) != 0;
        for (int j = 0; j < 2; ++j) {
            *u_abs_max = fmax(*u_abs_max, fabs(U[0][j]));
            x[j] += p->Ts * x[2 + j] + 0.5 * p->Ts * p->Ts * U[0][j];
            x[2 + j] += p->Ts * U[0][j];
        }
        double xi[MPC_NXI], s[2];
        blanco_singer_en(&bs, t + p->Ts, xi, NULL);
        geo_h(&g, x, xi, s);
        err = hypot(s[0] - g.cu, s[1] - g.cv);
    }
    return err;
}
//---------------------------------------------------------------------------
// Blanco quieto: el MPC lo centra sin error estacionario y respetando la cota de u.
static void centra_un_blanco_quieto(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.25, 0.12, 0.0, 0.0);
    double umax;
    int fallos;
    const double e = correr(&p, 60, &umax, &fallos);
    CHECK(fallos == 0);
    CHECK(e < 0.5);
    CHECK(umax <= p.u_max + 1e-6);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Blanco predecible (velocidad angular constante): seguimiento sin error (Proposicion del
// informe) y la accion tiende al feedforward.
static void sigue_un_blanco_predecible(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.1, 0.05, 0.3, -0.05);
    double umax;
    int fallos;
    const double e = correr(&p, 90, &umax, &fallos);
    CHECK(fallos == 0);
    CHECK(e < 0.5);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Blanco lejos, fuera de la imagen: la cota dura de u limita la aceleracion aunque el error
// sea grande.
static void cota_de_u_con_blanco_lejos(void)
{
    MpcConfig p = mpc_config_por_defecto();
    p.u_max = 10.0; // cota baja: es la que manda con el error grande
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 1.0, 0.1, 0.0, 0.0);
    double umax;
    int fallos;
    const double e = correr(&p, 90, &umax, &fallos);
    CHECK(fallos == 0);
    CHECK(umax <= p.u_max + 1e-3);
    CHECK(e < 1.0);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Blanco que se escapa a 6 rad/s (lo que puede estimar un filtro tras un salto brusco): sobre
// el horizonte queda a mas de 90 grados del eje optico, donde la proyeccion no tiene sentido. El
// solver no debe colgarse ni devolver aceleraciones no finitas, y debe seguir resolviendo.
static void blanco_que_se_escapa(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.3, 0.1, -6.0, 0.0);
    double x[4] = {0, 0, 0, 0}, U[MPC_HORIZONTE][2];
    int fallos = 0, finitas = 1;
    double qd_min = 0.0;
    for (int k = 0; k < 30; ++k) {
        fallos += mpc_resolver(&nm, &ekf, k * p.Ts, x, U) != 0;
        for (int i = 0; i < MPC_HORIZONTE; ++i)
            finitas &= isfinite(U[i][0]) && isfinite(U[i][1]);
        for (int j = 0; j < 2; ++j) {
            x[j] += p.Ts * x[2 + j] + 0.5 * p.Ts * p.Ts * U[0][j];
            x[2 + j] += p.Ts * U[0][j];
        }
        if (k < 10)
            qd_min = fmin(qd_min, x[2]);
    }
    CHECK(finitas);
    CHECK(fallos == 0);
    CHECK(qd_min < -1.9); // mientras el blanco esta a la vista, lo persigue a la velocidad maxima
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Blanco lejos en pan (1 rad) y a la altura del tilt: el tilt va a su elevacion sin vaiven.
// Con el error en pixeles, la division por a_z hacia que el tilt "achicara" el error
// horizontal por perspectiva y la aceleracion aplicada alternaba entre +-u_max.
static void tilt_sin_vaiven_con_blanco_lejos(void)
{
    MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 1.0, 0.1, 0.0, 0.0);
    double x[4] = {0, 0, 0, 0}, U[MPC_HORIZONTE][2], u_ant = 0.0;
    int cambios = 0;
    for (int k = 0; k < 20; ++k) {
        CHECK(mpc_resolver(&nm, &ekf, k * p.Ts, x, U) == 0);
        if (fabs(U[0][1]) > 0.2 * p.u_max) { // los ajustes chicos al llegar no cuentan
            cambios += u_ant * U[0][1] < 0.0;
            u_ant = U[0][1];
        }
        for (int j = 0; j < 2; ++j) {
            x[j] += p.Ts * x[2 + j] + 0.5 * p.Ts * p.Ts * U[0][j];
            x[2 + j] += p.Ts * U[0][j];
        }
    }
    CHECK(cambios <= 1);              // subir y frenar
    CHECK(fabs(x[1] - 0.1) < 0.01);   // termina en la elevacion del blanco
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Blanco que sube rapido (mu_dot = 4 rad/s desde mu = 0.9): extrapolada, la elevacion pasa de pi/2
// dentro del horizonte, donde la mirada g(psi) cambia de rama y el tilt de referencia salta al
// otro lado. El tilt debe subir sin invertirse y quedar dentro de su limite.
static void elevacion_extrapolada_mas_alla_de_la_vertical(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.0, 0.9, 0.0, 4.0);
    double x[4] = {0, 0.9, 0, 0}, U[MPC_HORIZONTE][2];
    CHECK(mpc_resolver(&nm, &ekf, 0.0, x, U) == 0);
    for (int i = 0; i <= MPC_HORIZONTE; ++i) {
        CHECK(nm.X[i][1] >= x[1] - 1e-6);                  // no baja
        CHECK(nm.X[i][1] <= p.q_max[1] + 1e-6);        // ni pasa del limite
    }
    CHECK(U[0][1] > 0.0);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// QP fallido sin solucion anterior: el MPC informa la falla y el respaldo frena el eje lanzado
// (antes era la aceleracion de referencia, u = 0 con el blanco quieto, y el eje seguia girando).
// Tras el reinicio del solver (H17), el ciclo siguiente se resuelve. Sin el reinicio, la memoria
// de HPIPM quedaba inservible y la iteracion siguiente podia no terminar.
static void qp_fallido_y_reinicio(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.1, 0.05, 0.0, 0.0);
    double x[4] = {0.0, 0.0, 1.5, -1.0}, U[MPC_HORIZONTE][2];
    qp_infactible(1);
    CHECK(mpc_resolver(&nm, &ekf, 0.0, x, U) != 0);
    for (int i = 0; i < MPC_HORIZONTE; ++i)
        CHECK(isfinite(U[i][0]) && isfinite(U[i][1]));
    CHECK_CERCA(U[0][0], -x[2] / p.Ts, 1e-9); // frena las dos velocidades en un paso (|u| < u_max)
    CHECK_CERCA(U[0][1], -x[3] / p.Ts, 1e-9);
    qp_infactible(0);
    int ok = 0;
    for (int k = 1; k <= 3 && !ok; ++k)
        ok = mpc_resolver(&nm, &ekf, k * p.Ts, x, U) == 0;
    CHECK(ok);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Con un cuadro cada 2 T_s (camara USB a 15 fps) la solucion anterior se desplaza los nodos que
// pasaron, no uno: el respaldo de un QP fallido entrega U[i + 2] del ciclo anterior.
static void desplaza_los_nodos_transcurridos(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.25, 0.12, 0.3, 0.0);
    double x[4] = {0, 0, 0, 0}, U0[MPC_HORIZONTE][2], U[MPC_HORIZONTE][2];
    CHECK(mpc_resolver(&nm, &ekf, 0.0, x, U0) == 0);
    CHECK(hypot(U0[1][0] - U0[2][0], U0[1][1] - U0[2][1]) > 1e-3); // los nodos se distinguen
    qp_infactible(1); // el QP falla: respaldo
    CHECK(mpc_resolver(&nm, &ekf, 2.0 * p.Ts, x, U) != 0);
    qp_infactible(0);
    for (int i = 0; i + 2 < MPC_HORIZONTE; ++i)
        for (int j = 0; j < 2; ++j)
            CHECK_CERCA(U[i][j], U0[i + 2][j], 1e-9);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// x0 con sobrevelocidad (8,6 rad/s con q_dot_max = 2): desde ahi no se cumplen las cotas, asi que
// antes el QP era infactible y el respaldo dejaba u = 0 (el eje seguia lanzado). Ahora las cotas
// se relajan por la recuperacion: el QP se resuelve, frena a fondo y vuelve a centrar el blanco.
static void sobrevelocidad_frena_y_vuelve(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.1, 0.05, 0.0, 0.0);
    double x[4] = {0.0, 0.0, 8.6, -8.6}, U[MPC_HORIZONTE][2];
    int fallos = 0, ciclos_sobre = 0;
    for (int k = 0; k < 60; ++k) {
        fallos += mpc_resolver(&nm, &ekf, k * p.Ts, x, U) != 0;
        if (k == 0) {
            CHECK(nm.recuperando);
            CHECK(U[0][0] < -0.99 * p.u_max && U[0][1] > 0.99 * p.u_max); // frena a fondo
        }
        for (int i = 0; i < MPC_HORIZONTE; ++i)
            CHECK(fabs(U[i][0]) <= p.u_max + 1e-6 && fabs(U[i][1]) <= p.u_max + 1e-6);
        paso(x, U, p.Ts);
        ciclos_sobre += fabs(x[2]) > p.qd_max + 1e-3 || fabs(x[3]) > p.qd_max + 1e-3;
    }
    CHECK(fallos == 0);
    CHECK(ciclos_sobre <= (int)ceil((8.6 - p.qd_max) / (p.u_max * p.Ts))); // los pasos de frenar a fondo
    CHECK(!nm.recuperando);
    CHECK(fabs(x[0] - 0.1) < 1e-3 && fabs(x[1] - 0.05) < 1e-3);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Eje fuera de su recorrido (deriva del encoder, tope mecanico mas ancho, arranque): antes el QP
// era infactible en todos los ciclos y la torreta se quedaba ahi para siempre. Ahora vuelve al
// recorrido sin alejarse mas y centra el blanco, con la cota de u de fabrica y la de la torreta real.
static void fuera_del_recorrido_vuelve(void)
{
    const double umax[2] = {100.0, 20.0};
    for (int c = 0; c < 2; ++c) {
        MpcConfig p = mpc_config_por_defecto();
        p.u_max = umax[c];
        CHECK(mpc_iniciar(&nm, &p));
        blanco(&p, 2.0, 0.0, 0.0, 0.0);
        double x[4] = {2.70, 0.0, 0.0, 0.0}, U[MPC_HORIZONTE][2], q_max = x[0];
        int fallos = 0;
        for (int k = 0; k < 90; ++k) {
            fallos += mpc_resolver(&nm, &ekf, k * p.Ts, x, U) != 0;
            paso(x, U, p.Ts);
            q_max = fmax(q_max, x[0]);
        }
        CHECK(fallos == 0);
        CHECK(q_max <= 2.70 + 1e-9);    // no se aleja mas
        CHECK(fabs(x[0] - 2.0) < 1e-3); // y llega al blanco
        CHECK(!nm.recuperando);
        mpc_liberar(&nm);
    }
}
//---------------------------------------------------------------------------
// Sin distancia para frenar antes del tope (u_max = 20, a 0,1 rad del tope a 2,5 rad/s): frena a
// fondo, se pasa lo minimo que permite u_max y vuelve. Antes: QP infactible en todos los ciclos.
static void sin_distancia_para_frenar(void)
{
    MpcConfig p = mpc_config_por_defecto();
    p.u_max = 20.0;
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 2.0, 0.0, 0.0, 0.0);
    double x[4] = {2.5, 0.0, 2.5, 0.0}, U[MPC_HORIZONTE][2], q_max = x[0];
    int fallos = 0;
    for (int k = 0; k < 90; ++k) {
        fallos += mpc_resolver(&nm, &ekf, k * p.Ts, x, U) != 0;
        if (k == 0)
            CHECK(U[0][0] < -0.99 * p.u_max);
        paso(x, U, p.Ts);
        q_max = fmax(q_max, x[0]);
    }
    CHECK(fallos == 0);
    CHECK(q_max <= 2.5 + 2.5 * 2.5 / (2.0 * p.u_max) + 0.02); // lo que da frenar a fondo
    CHECK(fabs(x[0] - 2.0) < 1e-3);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// La secuencia de estados (lazo con 2 ciclos de retardo, W_u = 0,3) con la que HPIPM quedaba en un
// bucle sin fin en el ciclo 25 (SPEED_ABS, 3 bloques, tope de 50 iteraciones). Cada llamada tiene
// que volver con un plan finito y acotado; CTest corta la prueba si no vuelve (TIMEOUT).
static void secuencia_que_colgaba_hpipm(void)
{
    static const double sec[][5] = { // t, q_pan, q_tilt, q_dot_pan, q_dot_tilt
        {0.000, 0.00000, 0.00000, 0.00000, 0.00000},   {0.033, 0.00000, 0.00000, 0.00000, 0.00000},
        {0.067, 0.00000, 0.00000, 0.00000, 0.00000},   {0.100, 0.03333, 0.03008, 2.00000, 1.80453},
        {0.133, 0.13333, 0.12017, 3.99999, 3.60107},   {0.167, 0.30000, 0.27015, 5.99999, 5.39797},
        {0.200, 0.50000, 0.44256, 5.99996, 4.94656},   {0.233, 0.66246, 0.55191, 3.74788, 1.61404},
        {0.267, 0.76344, 0.58489, 2.31049, 0.36515},   {0.300, 0.83189, 0.60015, 1.79672, 0.55058},
        {0.333, 0.83622, 0.56295, -1.53661, -2.78276}, {0.367, 0.72945, 0.43077, -4.86994, -5.14791},
        {0.400, 0.51156, 0.21667, -8.20327, -7.69848}, {0.433, 0.23040, -0.02690, -8.66667, -6.91572},
        {0.467, -0.01066, -0.20496, -5.79672, -3.76779}, {0.500, -0.20388, -0.33055, -5.79672, -3.76768},
        {0.533, -0.39711, -0.45397, -5.79671, -3.63742}, {0.567, -0.59033, -0.55918, -5.79666, -2.67498},
        {0.600, -0.78350, -0.63674, -5.79343, -1.97871}, {0.633, -0.96797, -0.69805, -5.27500, -1.69981},
        {0.667, -1.12926, -0.75413, -4.40209, -1.66505}, {0.700, -1.26727, -0.81035, -3.87839, -1.70830},
        {0.733, -1.34099, -0.81174, -0.54506, 1.62503},  {0.767, -1.30360, -0.70202, 2.78827, 4.95837},
        {0.800, -1.15510, -0.48118, 6.12161, 8.29170},   {0.833, -0.90863, -0.19854, 8.66667, 8.66663},
    };
    MpcConfig p = mpc_config_por_defecto();
    p.W_u = 0.3;
    p.qp_iter_max = MPC_GEN_QP_ITER_MAX; // el tope con que se colgaba (se limita a MPC_QP_ITER_TOPE)
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.25, 0.12, 0.0, 0.0);
    double U[MPC_HORIZONTE][2];
    const int n = (int)(sizeof(sec) / sizeof(sec[0]));
    for (int k = 0; k < n; ++k) {
        CHECK(mpc_resolver(&nm, &ekf, sec[k][0], &sec[k][1], U) == 0);
        CHECK(nm.qp_iter <= MPC_QP_ITER_TOPE);
        for (int i = 0; i < MPC_HORIZONTE; ++i)
            CHECK(fabs(U[i][0]) <= p.u_max + 1e-6 && fabs(U[i][1]) <= p.u_max + 1e-6);
    }
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Blanco sin ubicar: si tr P_psi(t_a) supera la FOV, el MPC devuelve MPC_SIN_BLANCO con un
// plan de detencion (el controlador pasa a buscar).
static void sin_blanco_por_incertidumbre(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.1, 0.05, 0.0, 0.0);
    const double s2 = 4.0 * nm.sigma_fov2;
    bs.P[0] = bs.P[MPC_NXI + 1] = s2;
    sincronizar();
    double x[4] = {0.0, 0.0, 1.0, -0.5}, U[MPC_HORIZONTE][2];
    CHECK(mpc_resolver(&nm, &ekf, 0.0, x, U) == MPC_SIN_BLANCO);
    CHECK(U[0][0] < 0.0 && U[0][1] > 0.0); // frena las dos velocidades
    for (int i = 0; i < MPC_HORIZONTE; ++i)
        CHECK(fabs(U[i][0]) <= p.u_max && fabs(U[i][1]) <= p.u_max);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Estimador divergido (estado no finito): el MPC no llama al solver (H18), devuelve error y un plan
// de detencion finito.
static void entradas_no_finitas(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.1, 0.05, 0.0, 0.0);
    bs.xi[0] = NAN;
    sincronizar();
    double x[4] = {0.0, 0.0, 0.5, 0.0}, U[MPC_HORIZONTE][2];
    CHECK(mpc_resolver(&nm, &ekf, 0.0, x, U) != 0);
    CHECK(nm.ms == 0.0); // el solver no corrio
    for (int i = 0; i < MPC_HORIZONTE; ++i)
        CHECK(isfinite(U[i][0]) && isfinite(U[i][1]));
    CHECK(U[0][0] < 0.0); // frena
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Las opciones del QP llegan a HPIPM: con un tope de 2 iteraciones, las que se reportan no lo
// pasan, y la solucion con el tope se acepta (no es una falla) y es finita.
static void opciones_del_qp(void)
{
    MpcConfig p = mpc_config_por_defecto();
    p.qp_iter_max = 2;
    p.qp_modo = MPC_QP_SPEED;
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.25, 0.12, 0.3, 0.0);
    double x[4] = {0, 0, 0, 0}, U[MPC_HORIZONTE][2];
    mpc_reiniciar(&nm);
    for (int k = 0; k < 5; ++k) {
        CHECK(mpc_resolver(&nm, &ekf, k * p.Ts, x, U) == 0);
        CHECK(nm.qp_iter >= 1 && nm.qp_iter <= 2);
        CHECK(isfinite(U[0][0]) && isfinite(U[0][1]));
    }
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Un tope de iteraciones mayor que el del solver generado se limita a MPC_GEN_QP_ITER_MAX. Con una
// tolerancia inalcanzable cada QP agota el tope: antes, con qp_iter_max = 1000, HPIPM pasaba de
// las iteraciones para las que reservó memoria, escribía fuera de ella y el programa se caía.
static void tope_de_iteraciones_acotado(void)
{
    MpcConfig p = mpc_config_por_defecto();
    p.qp_iter_max = 1000;
    CHECK(mpc_iniciar(&nm, &p));
    MPC_solver_capsule *c = nm.capsula;
    ocp_nlp_config *cfg = MPC_acados_get_nlp_config(c);
    void *opts = MPC_acados_get_nlp_opts(c);
    double tol = 1e-14; // inalcanzable: HPIPM itera hasta el tope
    ocp_nlp_solver_opts_set(cfg, opts, "qp_tol_stat", &tol);
    ocp_nlp_solver_opts_set(cfg, opts, "qp_tol_eq", &tol);
    ocp_nlp_solver_opts_set(cfg, opts, "qp_tol_ineq", &tol);
    ocp_nlp_solver_opts_set(cfg, opts, "qp_tol_comp", &tol);
    blanco(&p, 1.0, 0.3, 1.5, 0.0);
    double x[4] = {0, 0, 0, 0}, U[MPC_HORIZONTE][2];
    int it_max = 0;
    for (int k = 0; k < 20; ++k) {
        mpc_resolver(&nm, &ekf, k * p.Ts, x, U);
        it_max = nm.qp_iter > it_max ? nm.qp_iter : it_max;
        CHECK(isfinite(U[0][0]) && isfinite(U[0][1]));
    }
    CHECK(it_max <= MPC_GEN_QP_ITER_MAX);
    CHECK(it_max <= MPC_QP_ITER_TOPE); // y nunca pasa del tope seguro
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// La tolerancia del QP llega a HPIPM: con qp_tol = 1e-4 el mismo lazo necesita menos iteraciones
// que con la tolerancia del modo (qp_tol = 0), sin fallos y con el blanco igual de centrado.
static int iteraciones_con_tolerancia(double tol, double *err)
{
    MpcConfig p = mpc_config_por_defecto();
    p.qp_tol = tol;
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.3, 0.1, 0.4, -0.1);
    double x[4] = {0, 0, 0, 0}, U[MPC_HORIZONTE][2];
    int iters = 0;
    for (int k = 0; k < 60; ++k) {
        CHECK(mpc_resolver(&nm, &ekf, k * p.Ts, x, U) == 0);
        iters += nm.qp_iter;
        for (int j = 0; j < 2; ++j) {
            x[j] += p.Ts * x[2 + j] + 0.5 * p.Ts * p.Ts * U[0][j];
            x[2 + j] += p.Ts * U[0][j];
        }
    }
    double xi[MPC_NXI], s[2];
    blanco_singer_en(&bs, 60 * p.Ts, xi, NULL);
    geo_h(&p.geo, x, xi, s);
    *err = hypot(s[0] - p.geo.cu, s[1] - p.geo.cv);
    mpc_liberar(&nm);
    return iters;
}
static void tolerancia_del_qp(void)
{
    double e_fina, e_gruesa;
    const int fina = iteraciones_con_tolerancia(0.0, &e_fina);
    const int gruesa = iteraciones_con_tolerancia(1e-4, &e_gruesa);
    CHECK(gruesa < fina);
    CHECK(e_gruesa < 0.5);
}
//---------------------------------------------------------------------------
// El horizonte en rumbo converge al centro.
static void horizonte_converge(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.05, 0.02, 0.0, 0.0);
    double x[4] = {0, 0, 0, 0}, U[MPC_HORIZONTE][2], r[MPC_HORIZONTE + 1][2];
    mpc_reiniciar(&nm);
    CHECK(mpc_horizonte_rumbo(&nm, r) == 0);
    CHECK(mpc_resolver(&nm, &ekf, 0.0, x, U) == 0);
    CHECK(mpc_horizonte_rumbo(&nm, r) == MPC_HORIZONTE + 1);
    CHECK(hypot(r[MPC_HORIZONTE][0], r[MPC_HORIZONTE][1]) < hypot(r[0][0], r[0][1]));
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Con un blanco en movimiento, el horizonte usa la psi_hat del solver, que es la prediccion del
// estimador tal cual (sin factores de confianza).
static void horizonte_usa_psi_del_solver(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.1, 0.05, 0.3, -0.05);
    double x[4] = {0, 0, 0, 0}, U[MPC_HORIZONTE][2], r[MPC_HORIZONTE + 1][2];
    mpc_reiniciar(&nm);
    CHECK(mpc_resolver(&nm, &ekf, 0.0, x, U) == 0);
    CHECK(mpc_horizonte_rumbo(&nm, r) == MPC_HORIZONTE + 1);
    double crudo = 0.0;
    for (int i = 0; i <= MPC_HORIZONTE; ++i) {
        double ref[2], xi[MPC_NXI];
        geo_rumbo(&nm.cfg.geo, nm.X[i], nm.psi_h[i], ref);
        CHECK_CERCA(r[i][0], ref[0] - nm.cfg.geo.cu, 1e-9);
        CHECK_CERCA(r[i][1], ref[1] - nm.cfg.geo.cv, 1e-9);
        blanco_singer_en(&bs, i * p.Ts, xi, NULL); // t_a = 0
        crudo = fmax(crudo, fabs(xi[0] - nm.psi_h[i][0]));
    }
    CHECK(crudo < 1e-12); // la psi_hat del solver es la prediccion del estimador
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// El pan da la vuelta: un blanco en lambda = q_pan - 2 pi esta en la misma direccion que la
// camara, asi que el MPC no debe girar una vuelta entera para alcanzarlo.
static void pan_da_la_vuelta(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 2.5 - 2.0 * 3.14159265358979323846, 0.05, 0.0, 0.0);
    double x[4] = {2.5, 0.05, 0, 0}, U[MPC_HORIZONTE][2];
    CHECK(mpc_resolver(&nm, &ekf, 0.0, x, U) == 0);
    for (int i = 0; i < MPC_HORIZONTE; ++i)
        CHECK(fabs(U[i][0]) < 1e-3 * p.u_max); // ya lo mira: no se mueve
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Blanco mas alla del tope del pan (2,9 rad, q_max = 2,6): el pan llega al tope y se queda quieto.
// Antes la referencia inalcanzable daba un plan que invertia la velocidad en cada paso (+-0,5
// rad/s con la posicion clavada en el tope: el eje vibraba).
static void pan_quieto_en_el_tope(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 2.9, 0.0, 0.0, 0.0);
    double x[4] = {2.3, 0.0, 0.0, 0.0}, U[MPC_HORIZONTE][2], v_ant = 0.0, v_max = 0.0;
    int inversiones = 0, fallos = 0;
    for (int k = 0; k < 90; ++k) {
        fallos += mpc_resolver(&nm, &ekf, k * p.Ts, x, U) != 0;
        paso(x, U, p.Ts);
        if (k >= 30) { // tras 1 s
            v_max = fmax(v_max, fabs(x[2]));
            if (fabs(x[2]) > 1e-3) {
                inversiones += v_ant * x[2] < 0.0;
                v_ant = x[2];
            }
        }
    }
    CHECK(fallos == 0);
    CHECK(inversiones == 0);
    CHECK(v_max < 1e-2);
    CHECK(fabs(x[0] - p.q_max[0]) < 1e-2); // el punto interior se queda ~4 mrad dentro de la cota
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Blanco en -2,9 con el pan en +2,5: la vuelta mas cercana al pan (+3,38) queda a 0,78 rad del
// tope +2,6, pero -2,9 esta a 0,3 rad del tope -2,6. El pan cruza y queda en -2,6, sin vibrar.
static void pan_toma_la_vuelta_alcanzable(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, -2.9, 0.1, 0.0, 0.0);
    double x[4] = {2.5, 0.1, 0.0, 0.0}, U[MPC_HORIZONTE][2];
    int fallos = 0;
    for (int k = 0; k < 150; ++k) {
        fallos += mpc_resolver(&nm, &ekf, k * p.Ts, x, U) != 0;
        paso(x, U, p.Ts);
    }
    CHECK(fallos == 0);
    CHECK(fabs(x[0] - p.q_min[0]) < 1e-2);
    CHECK(fabs(x[2]) < 1e-2);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Blanco a la espalda (azimut alrededor de pi, fuera del recorrido por los dos lados casi igual) y
// con ruido que lo hace saltar entre pi - 0,02 y -pi + 0,02: el pan se queda en su tope, sin cruzar
// de un lado al otro (5,2 rad) en cada salto.
static void blanco_a_la_espalda_no_cruza(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    double x[4] = {2.6, 0.0, 0.0, 0.0}, U[MPC_HORIZONTE][2], q_min = x[0];
    for (int k = 0; k < 60; ++k) {
        blanco(&p, (k % 2) ? 3.14159265358979323846 - 0.02 : -3.14159265358979323846 + 0.02, 0.0, 0.0, 0.0);
        CHECK(mpc_resolver(&nm, &ekf, 0.0, x, U) == 0); // t = 0: la estimacion tal cual
        paso(x, U, p.Ts);
        q_min = fmin(q_min, x[0]);
    }
    CHECK(q_min > 2.59);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Lazo con un actuador que ejecuta U[0] d ciclos despues de recibirlo, y con ganancia g (aplica g U).
// Devuelve cuantas veces se invierte U[0] con |U| > 0,3 u_max y deja el error final (px) en *err.
static int lazo_con_actuador(const MpcConfig *p, int d, double g, int n, double *err)
{
    double x[4] = {0, 0, 0, 0}, U[MPC_HORIZONTE][2], cola[8][2] = {{0}}, u_ant[2] = {0, 0};
    int inv = 0;
    CHECK(mpc_iniciar(&nm, p));
    blanco(p, 0.25, 0.12, 0.0, 0.0);
    for (int k = 0; k < n; ++k) {
        CHECK(mpc_resolver(&nm, &ekf, k * p->Ts, x, U) == 0);
        for (int j = 0; j < 2; ++j)
            if (fabs(U[0][j]) > 0.3 * p->u_max) {
                inv += u_ant[j] * U[0][j] < 0.0;
                u_ant[j] = U[0][j];
            }
        for (int i = 7; i > 0; --i)
            memcpy(cola[i], cola[i - 1], sizeof(cola[i]));
        memcpy(cola[0], U[0], sizeof(cola[0]));
        double ua[1][2] = {{g * cola[d][0], g * cola[d][1]}};
        paso(x, ua, p->Ts);
    }
    *err = p->geo.fu * hypot(x[0] - 0.25, x[1] - 0.12);
    mpc_liberar(&nm);
    return inv;
}
//---------------------------------------------------------------------------
// Actuador con 2 ciclos de latencia: declarada en cfg.latencia, el MPC adelanta x0 con lo ya
// enviado y el lazo se asienta sin vaiven, tambien si la latencia declarada se equivoca en
// -0,3 / +0,4 T_s. Sin declararla, el mismo lazo oscila.
static void latencia_compensada(void)
{
    MpcConfig p = mpc_config_por_defecto();
    const double lat[3] = {2.0, 1.7, 2.4}; // en T_s; la real es 2
    for (int c = 0; c < 3; ++c) {
        p.latencia = lat[c] * p.Ts;
        double e;
        const int inv = lazo_con_actuador(&p, 2, 1.0, 90, &e);
        CHECK(inv <= 2);
        CHECK(e < 0.5);
    }
    p.latencia = 0.0; // sin compensar: oscila
    double e;
    const int inv = lazo_con_actuador(&p, 2, 1.0, 90, &e);
    CHECK(inv > 10 || e > 5.0);
}
//---------------------------------------------------------------------------
// La compensacion de latencia es exactamente adelantar x0 con lo enviado: con latencia = T_s, el
// plan desde (t, x) coincide con el de un MPC sin latencia al que se le da x adelantado un periodo
// con el U[0] anterior, en t + T_s.
static void latencia_adelanta_x0(void)
{
    static Mpc sin_lat;
    MpcConfig p = mpc_config_por_defecto(), p0 = p;
    p.latencia = p.Ts;
    CHECK(mpc_iniciar(&nm, &p));
    CHECK(mpc_iniciar(&sin_lat, &p0));
    blanco(&p, 0.2, 0.1, 0.3, -0.1);
    double x[4] = {0.0, 0.0, 0.5, -0.2}, U[MPC_HORIZONTE][2], U0[MPC_HORIZONTE][2], u_prev[1][2] = {{0, 0}};
    for (int k = 0; k < 10; ++k) {
        const double t = k * p.Ts;
        double xp[4];
        memcpy(xp, x, sizeof(xp));
        paso(xp, u_prev, p.Ts); // lo que el actuador ejecuta en [t, t + T_s): el U[0] anterior
        CHECK(mpc_resolver(&nm, &ekf, t, x, U) == 0);
        CHECK(mpc_resolver(&sin_lat, &ekf, t + p.Ts, xp, U0) == 0);
        for (int i = 0; i < MPC_HORIZONTE; ++i)
            for (int j = 0; j < 2; ++j)
                CHECK_CERCA(U[i][j], U0[i][j], 1e-6);
        paso(x, u_prev, p.Ts);
        memcpy(u_prev[0], U[0], sizeof(u_prev[0]));
    }
    mpc_liberar(&nm);
    mpc_liberar(&sin_lat);
    p.latencia = (MPC_HISTORIA - 1) * p.Ts; // mas de lo que cubren los planes recordados
    CHECK(mpc_iniciar(&nm, &p) == 0);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Actuador que ejecuta el doble de lo pedido: con el W_u por defecto el lazo se asienta. Con el
// anterior (1e-2) U se invertia en cada cuadro (ciclo limite) desde 1,5x.
static void tolera_error_de_ganancia(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    const double g[2] = {0.5, 2.0};
    for (int c = 0; c < 2; ++c) {
        double e;
        const int inv = lazo_con_actuador(&p, 0, g[c], 90, &e);
        CHECK(inv <= 4);
        CHECK(e < 0.5);
    }
}
//---------------------------------------------------------------------------
// Ruido en la prediccion del blanco (2 mrad, ~1 px, distinto en cada ciclo) con el blanco quieto:
// la velocidad que se le pide a los ejes queda chica. Con el W_u anterior (1e-2) era ~0,07 rad/s
// rms, con inversiones de U de mas de 0,3 u_max en la mayoria de los cuadros.
static void ruido_no_llega_a_los_motores(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    double x[4] = {0.05, 0.02, 0, 0}, U[MPC_HORIZONTE][2], s2 = 0.0;
    unsigned sem = 12345u;
    int n = 0;
    for (int k = 0; k < 180; ++k) {
        double r[2];
        for (int j = 0; j < 2; ++j) { // uniforme de desviacion 2 mrad
            sem = sem * 1103515245u + 12345u;
            r[j] = 2e-3 * sqrt(12.0) * (((sem >> 8) & 0xffff) / 65536.0 - 0.5);
        }
        blanco(&p, 0.05 + r[0], 0.02 + r[1], 0.0, 0.0);
        CHECK(mpc_resolver(&nm, &ekf, 0.0, x, U) == 0);
        paso(x, U, p.Ts);
        if (k >= 30) {
            s2 += x[2] * x[2] + x[3] * x[3];
            n += 2;
        }
    }
    CHECK(sqrt(s2 / n) < 0.035);
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Sin blanco se frena con cfg.frenado * u_max, no en un solo cuadro (antes, cada perdida breve del
// blanco era un para-arranca brusco). Cerca del tope se frena lo que haga falta para no pasarlo.
static void frenado_suave_sin_blanco(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&nm, &p));
    blanco(&p, 0.1, 0.05, 0.0, 0.0);
    bs.P[0] = bs.P[MPC_NXI + 1] = 4.0 * nm.sigma_fov2; // blanco no ubicado
    sincronizar();
    double x[4] = {0.0, 0.0, 1.0, -1.0}, U[MPC_HORIZONTE][2];
    CHECK(mpc_resolver(&nm, &ekf, 0.0, x, U) == MPC_SIN_BLANCO);
    CHECK_CERCA(U[0][0], -p.frenado * p.u_max, 1e-9);
    CHECK_CERCA(U[0][1], p.frenado * p.u_max, 1e-9);
    // Lanzado hacia el tope del pan: frena mas fuerte y se detiene antes de pasarlo.
    double y[4] = {2.55, 0.0, 2.0, 0.0}, q = y[0], v = y[2];
    CHECK(mpc_resolver(&nm, &ekf, 0.0, y, U) == MPC_SIN_BLANCO);
    for (int i = 0; i < MPC_HORIZONTE; ++i) {
        CHECK(fabs(U[i][0]) <= p.u_max + 1e-9);
        q += p.Ts * v + 0.5 * p.Ts * p.Ts * U[i][0];
        v += p.Ts * U[i][0];
        CHECK(q <= p.q_max[0] + 1e-6);
    }
    CHECK(fabs(v) < 1e-9); // detenido dentro del horizonte
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Cotas blandas con penalizacion exacta: si desde x0 se pueden cumplir las cotas de estado, el plan
// las cumple, aunque violarlas acercara la imagen al blanco. Blanco que escapa a 6 rad/s (la cota
// de velocidad queda activa) y blanco mas alla del tope del pan (la de posicion), con la focal por
// defecto y con una 4 veces mayor (W_cota es relativo a W_s f^2).
static void cotas_blandas_exactas(void)
{
    const double focal[2] = {500.0, 2000.0};
    for (int c = 0; c < 2; ++c) {
        MpcConfig p = mpc_config_por_defecto();
        p.geo.fu = p.geo.fv = focal[c];
        const double blancos[2][3] = {{0.3, 0.1, -6.0}, {2.9, 0.0, 0.0}}; // lambda, mu, lambda_dot
        for (int b = 0; b < 2; ++b) {
            CHECK(mpc_iniciar(&nm, &p));
            blanco(&p, blancos[b][0], blancos[b][1], blancos[b][2], 0.0);
            double x[4] = {b ? 2.0 : 0.0, 0.0, 0.0, 0.0}, U[MPC_HORIZONTE][2], viol = 0.0;
            for (int k = 0; k < 50; ++k) {
                CHECK(mpc_resolver(&nm, &ekf, k * p.Ts, x, U) == 0);
                CHECK(!nm.recuperando);
                for (int i = 1; i <= MPC_HORIZONTE; ++i)
                    for (int j = 0; j < 2; ++j) {
                        viol = fmax(viol, fmax(nm.X[i][j] - p.q_max[j], p.q_min[j] - nm.X[i][j]));
                        viol = fmax(viol, fabs(nm.X[i][2 + j]) - p.qd_max);
                    }
                paso(x, U, p.Ts);
            }
            CHECK(viol < 1e-4); // lo que permite la tolerancia del QP
            mpc_liberar(&nm);
        }
    }
}
//---------------------------------------------------------------------------
// Latencia variable con sello de tiempo (docs/LATENCIA_VARIABLE.md): el actuador sigue la regla del
// contrato de mpc.h.

// Doble integrador exacto durante dt con aceleracion u constante.
static void tramo(double x[4], const double u[2], double dt)
{
    for (int j = 0; j < 2; ++j) {
        x[j] += dt * x[2 + j] + 0.5 * dt * dt * u[j];
        x[2 + j] += dt * u[j];
    }
}

// Frenado de fin de plan en forma cerrada: durante dt, cada eje frena con a hasta v = 0 y queda quieto.
static void frenar_cerrado(double x[4], double a, double dt)
{
    for (int j = 0; j < 2; ++j) {
        const double v = x[2 + j], tp = fmin(dt, fabs(v) / a);
        x[j] += v * tp - 0.5 * copysign(a, v) * tp * tp;
        x[2 + j] = tp < dt ? 0.0 : v - copysign(a, v) * dt;
    }
}

// Compara el plan del MPC con latencia con el de uno sin latencia que arranca del x0 adelantado a
// mano (el mismo truco que latencia_adelanta_x0: el plan depende de x0 solo a traves del adelanto).
static void mismo_plan(double U[][2], double U0[][2])
{
    for (int i = 0; i < MPC_HORIZONTE; ++i)
        for (int j = 0; j < 2; ++j)
            CHECK_CERCA(U[i][j], U0[i][j], 1e-6);
}
//---------------------------------------------------------------------------
// Sin ciclos nuevos el plan se agota: el adelanto de x0 modela el frenado de la ESP32 (frenado *
// u_max hasta v = 0 y quieto), no la velocidad constante de antes. Se compara con la forma cerrada,
// con un eje que llega a detenerse y otro que no.
static void fin_de_plan_frena(void)
{
    static Mpc sin_lat;
    MpcConfig p = mpc_config_por_defecto(), p0 = p;
    const double Ts = p.Ts, L = 5.0 * Ts, a = p.frenado * p.u_max, cero[2] = {0.0, 0.0};
    p.latencia = L;
    CHECK(mpc_iniciar(&nm, &p));
    CHECK(mpc_iniciar(&sin_lat, &p0));
    blanco(&p, 0.2, 0.1, 0.0, 0.0);
    double U[MPC_HORIZONTE][2], U0[MPC_HORIZONTE][2];
    // Ciclo en t = 0: el plan A vale en [L, L + N Ts).
    double x0[4] = {0.0, 0.0, 0.3, 0.1}, xp[4];
    memcpy(xp, x0, sizeof(xp));
    tramo(xp, cero, L);
    CHECK(mpc_resolver(&nm, &ekf, 0.0, x0, U) == 0);
    CHECK(mpc_resolver(&sin_lat, &ekf, L, xp, U0) == 0);
    mismo_plan(U, U0);
    // Se saltan ciclos: el siguiente mide en t1 = L + 7.5 Ts y su plan empieza en t1 + L, 2.5 Ts
    // despues de que A se agota.
    const double t1 = L + 7.5 * Ts, fin_A = L + MPC_HORIZONTE * Ts;
    double x1[4] = {0.3, 0.1, 1.9, -0.2};
    memcpy(xp, x1, sizeof(xp));
    tramo(xp, U[7], 0.5 * Ts); // resto del nodo 7 de A
    tramo(xp, U[8], Ts);
    tramo(xp, U[9], Ts);
    const double v_fin_A[2] = {xp[2], xp[3]}, d_frenado = t1 + L - fin_A;
    frenar_cerrado(xp, a, d_frenado);
    // Un eje se detiene dentro del tramo de frenado y el otro no (si no, la prueba no cubre ambos casos).
    CHECK(fabs(v_fin_A[0]) > a * d_frenado && fabs(v_fin_A[1]) < a * d_frenado);
    CHECK(xp[3] == 0.0);
    CHECK(mpc_resolver(&nm, &ekf, t1, x1, U) == 0);
    CHECK(mpc_resolver(&sin_lat, &ekf, t1 + L, xp, U0) == 0);
    mismo_plan(U, U0);
    mpc_liberar(&nm);
    mpc_liberar(&sin_lat);
}
//---------------------------------------------------------------------------
// Latencia aleatoria por ciclo de 5 a 150 ms, con sello y L = 0,16 s. El actuador es el codigo del
// firmware (esp32/src): cada plan se codifica en su trama, llega con su latencia (al tick
// siguiente, como lo ve la ESP32), lo lee el lector de tramas y lo ejecuta el ejecutor de planes a
// 1 kHz. Asi se prueba que el firmware hace lo que el MPC modela en adelantar_x0.
// Blanco quieto en (0,25; 0,12) con ruido de 1 px en la deteccion. Desde 1 s: error rms < 8 px,
// sin fallos del QP y sin vaiven (inversiones de U[0] con |U| > 0,3 u_max).
static void latencia_variable_con_sello_estable(void)
{
    enum { CICLOS = 300, TICKS = 20 }; // 6 s; 1 ms por tick
    static struct {
        int64_t t_arr; // us
        uint8_t trama[PROTOCOLO_LARGO_MAX];
        int largo, entregado;
    } pl[CICLOS];
    MpcConfig p = mpc_config_por_defecto();
    p.latencia = 0.16;
    const double Ts = p.Ts, dt = Ts / TICKS;
    double x[4] = {0, 0, 0, 0}, U[MPC_HORIZONTE][2], u_ant[2] = {0, 0}, e2 = 0.0;
    int ne = 0, inv = 0, fallos = 0;
    unsigned sem = 2024u;
    Ejecutor ej;
    Lector lector;
    ejecutor_iniciar(&ej, (int64_t)llround(Ts * 1e6), p.frenado * p.u_max);
    protocolo_iniciar(&lector);
    CHECK(HORIZONTE_MPC == MPC_HORIZONTE);
    CHECK(mpc_iniciar(&nm, &p));
    for (int k = 0; k < CICLOS; ++k) {
        const int64_t t_a = (int64_t)k * TICKS * 1000; // us
        double r[3];
        for (int j = 0; j < 3; ++j) { // dos ruidos uniformes de desviacion 1 px (2 mrad) y la latencia
            sem = sem * 1103515245u + 12345u;
            r[j] = ((sem >> 8) & 0xffff) / 65536.0;
        }
        blanco(&p, 0.25 + 2e-3 * sqrt(12.0) * (r[0] - 0.5), 0.12 + 2e-3 * sqrt(12.0) * (r[1] - 0.5), 0.0, 0.0);
        fallos += mpc_resolver(&nm, &ekf, t_a * 1e-6, x, U) != 0;
        if (k >= 50)
            for (int j = 0; j < 2; ++j)
                if (fabs(U[0][j]) > 0.3 * p.u_max) {
                    inv += u_ant[j] * U[0][j] < 0.0;
                    u_ant[j] = U[0][j];
                }
        Plan plan = {(uint16_t)k, t_a + (int64_t)llround(p.latencia * 1e6)};
        for (int i = 0; i < HORIZONTE_MPC; ++i)
            for (int j = 0; j < 2; ++j)
                plan.U[i][j] = (float)U[i][j];
        pl[k].largo = protocolo_codificar_plan(&plan, p.u_max, pl[k].trama);
        pl[k].t_arr = 1000 * (int64_t)ceil((5.0 + 145.0 * r[2]) - 1e-9) + t_a;
        pl[k].entregado = 0;
        for (int m = 0; m < TICKS; ++m) { // el actuador durante [t_a, t_a + Ts)
            const int64_t ahora = t_a + 1000 * m;
            for (int j = k > 16 ? k - 16 : 0; j <= k; ++j) // tramas que llegaron
                if (!pl[j].entregado && pl[j].t_arr <= ahora) {
                    for (int b = 0; b < pl[j].largo; ++b)
                        if (protocolo_leer(&lector, pl[j].trama[b]) == PROTOCOLO_PLAN) {
                            Plan q;
                            protocolo_decodificar_plan(&lector, p.u_max, &q);
                            ejecutor_recibir(&ej, &q, ahora);
                        }
                    pl[j].entregado = 1;
                }
            double u[2];
            ejecutor_aceleracion(&ej, ahora, x + 2, dt, u);
            tramo(x, u, dt);
        }
        if (k >= 50) {
            const double ex = p.geo.fu * (x[0] - 0.25), ey = p.geo.fv * (x[1] - 0.12);
            e2 += ex * ex + ey * ey;
            ++ne;
        }
    }
    mpc_liberar(&nm);
    CHECK(sqrt(e2 / ne) < 8.0);
    CHECK(fallos == 0);
    CHECK(inv <= 2);
}
//---------------------------------------------------------------------------
int main(void)
{
    PRUEBA(centra_un_blanco_quieto);
    PRUEBA(sigue_un_blanco_predecible);
    PRUEBA(cota_de_u_con_blanco_lejos);
    PRUEBA(blanco_que_se_escapa);
    PRUEBA(tilt_sin_vaiven_con_blanco_lejos);
    PRUEBA(elevacion_extrapolada_mas_alla_de_la_vertical);
    PRUEBA(qp_fallido_y_reinicio);
    PRUEBA(desplaza_los_nodos_transcurridos);
    PRUEBA(sin_blanco_por_incertidumbre);
    PRUEBA(entradas_no_finitas);
    PRUEBA(opciones_del_qp);
    PRUEBA(tope_de_iteraciones_acotado);
    PRUEBA(tolerancia_del_qp);
    PRUEBA(horizonte_converge);
    PRUEBA(horizonte_usa_psi_del_solver);
    PRUEBA(pan_da_la_vuelta);
    PRUEBA(sobrevelocidad_frena_y_vuelve);
    PRUEBA(fuera_del_recorrido_vuelve);
    PRUEBA(sin_distancia_para_frenar);
    PRUEBA(secuencia_que_colgaba_hpipm);
    PRUEBA(pan_quieto_en_el_tope);
    PRUEBA(pan_toma_la_vuelta_alcanzable);
    PRUEBA(blanco_a_la_espalda_no_cruza);
    PRUEBA(latencia_compensada);
    PRUEBA(latencia_adelanta_x0);
    PRUEBA(tolera_error_de_ganancia);
    PRUEBA(ruido_no_llega_a_los_motores);
    PRUEBA(frenado_suave_sin_blanco);
    PRUEBA(cotas_blandas_exactas);
    PRUEBA(fin_de_plan_frena);
    PRUEBA(latencia_variable_con_sello_estable);
    FIN_PRUEBAS();
}
