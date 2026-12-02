// Integración del estimador (pi/2_estimacion/ekf.h) con el MPC (pi/3_control/mpc.h).
//
// El EKF se conecta al MPC solo a través de ekf_predecir_blanco (firma de MpcPredecir): ninguna
// de las dos carpetas incluye a la otra. Aquí se comprueba que la conexión es coherente: mismo
// estado, misma predicción, blanco no ubicado mientras el EKF no arranca y lazo cerrado con
// detecciones simuladas.
#include <string.h>

#include "ekf.h"
#include "mpc.h"
#include "prueba.h"

// El MPC y el EKF tienen que hablar del mismo estado [lambda, mu, lambda_dot, mu_dot, lambda_ddot, mu_ddot].
// Si no coinciden, el arreglo tiene tamaño negativo y no compila.
typedef char estado_del_blanco_coincide[(MPC_NXI == EKF_N) ? 1 : -1];

static Mpc nm;
static EKFPieza ekf;

// La configuración por defecto del EKF (calibrada a 50 fps, como el solver del MPC).
static ConfigEKF config_ekf(void)
{
    return ekf_config_por_defecto();
}

// Ruido uniforme en [-0.5, 0.5) reproducible.
static double ruido(unsigned *s)
{
    *s = *s * 1103515245u + 12345u;
    return ((*s >> 8) & 0xffff) / 65536.0 - 0.5;
}
//---------------------------------------------------------------------------
// Mientras el EKF no arranca, el MPC no tiene blanco: frena y devuelve MPC_SIN_BLANCO (antes, la
// predicción de un EKF vacío era psi = 0 con P = 0 y el MPC perseguía ese punto).
static void sin_estimacion_no_hay_blanco(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    const ConfigEKF c = config_ekf();
    CHECK(mpc_iniciar(&nm, &p));
    ekf_iniciar(&ekf, &c, &p.geo);
    const MpcBlanco b = {.predecir = ekf_predecir_blanco, .ctx = &ekf};
    double x[4] = {0.3, 0.1, 0.5, 0}, U[MPC_HORIZONTE][2];
    CHECK(mpc_resolver(&nm, &b, 0.0, x, U) == MPC_SIN_BLANCO);
    CHECK(U[0][0] < 0.0); // frena el pan, que venía girando
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// La predicción del horizonte (un paso F(Ts) por nodo, covarianza solo en el nodo 0) coincide con
// predecir cada nodo por separado con ekf_prediccion, también si el horizonte empieza antes de la
// última estimación. Y no modifica el filtro.
static void prediccion_igual_a_la_del_ekf(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    const ConfigEKF c = config_ekf();
    ekf_iniciar(&ekf, &c, &p.geo);
    const double q[2] = {0.0, 0.0}, psi[2][2] = {{0.10, 0.02}, {0.11, 0.025}};
    for (int k = 0; k < 2; ++k) { // arranque de dos puntos (estimación en t = 0.1)
        MedicionEKF m = {0.1 * k, {0, 0}, 1.0, {q[0], q[1]}};
        geo_h(&p.geo, q, psi[k], m.z);
        CHECK(ekf_corregir(&ekf, &m, NULL));
    }
    CHECK(ekf.inicializado);
    const EKFPieza antes = ekf;
    const double t0s[2] = {0.4, 0.05}; // después y antes de la estimación
    for (int c0 = 0; c0 < 2; ++c0) {
        double xh[MPC_HORIZONTE + 1][EKF_N], P0[EKF_N * EKF_N], xa[EKF_N], Pa[EKF_N * EKF_N];
        ekf_predecir_blanco(&ekf, t0s[c0], p.Ts, MPC_HORIZONTE + 1, xh, P0);
        ekf_prediccion(&ekf, t0s[c0], xa, Pa);
        CHECK(memcmp(P0, Pa, sizeof(Pa)) == 0);
        for (int i = 0; i <= MPC_HORIZONTE; ++i) {
            ekf_prediccion(&ekf, t0s[c0] + i * p.Ts, xa, Pa);
            for (int k = 0; k < EKF_N; ++k)
                CHECK_CERCA(xh[i][k], xa[k], 1e-12 * (1.0 + fabs(xa[k])));
        }
    }
    CHECK(memcmp(&antes, &ekf, sizeof(ekf)) == 0);
}
//---------------------------------------------------------------------------
// Lazo cerrado: blanco a velocidad angular constante, la cámara lo detecta en cada cuadro con la
// pose actual (con ruido de 1 px), el EKF corrige y el MPC mueve la torreta con su predicción.
// Tras 4 s el blanco queda centrado y la estimación coincide con el blanco real.
static void lazo_cerrado_centra_el_blanco(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    const ConfigEKF c = config_ekf();
    CHECK(mpc_iniciar(&nm, &p));
    ekf_iniciar(&ekf, &c, &p.geo);
    const MpcBlanco b = {.predecir = ekf_predecir_blanco, .ctx = &ekf};

    const double psi0[2] = {0.2, 0.05}, v[2] = {0.3, 0.05}; // blanco: inicio (rad) y velocidad (rad/s)
    double x[4] = {0, 0, 0, 0}, U[MPC_HORIZONTE][2];
    unsigned semilla = 7;
    int aceptadas = 0, sin_blanco = 0, fallos_qp = 0;
    const int n = (int)(4.0 / p.Ts);
    double err_px = 0.0, err_psi = 0.0;
    for (int k = 0; k < n; ++k) {
        const double t = k * p.Ts;
        const double psi[2] = {psi0[0] + v[0] * t, psi0[1] + v[1] * t};
        // Detección con la pose actual de la torreta:
        MedicionEKF m = {t, {0, 0}, 1.0, {x[0], x[1]}};
        geo_h(&p.geo, m.q, psi, m.z);
        m.z[0] += ruido(&semilla);
        m.z[1] += ruido(&semilla);
        aceptadas += ekf_corregir(&ekf, &m, NULL);
        // Control con la predicción del EKF:
        const int r = mpc_resolver(&nm, &b, t, x, U);
        sin_blanco += r == MPC_SIN_BLANCO;
        fallos_qp += r != 0 && r != MPC_SIN_BLANCO;
        for (int j = 0; j < 2; ++j) { // doble integrador exacto durante T_s
            x[j] += p.Ts * x[2 + j] + 0.5 * p.Ts * p.Ts * U[0][j];
            x[2 + j] += p.Ts * U[0][j];
        }
        if (t > 3.0) { // régimen: error de imagen (en t + T_s, el instante de x) y de estimación
            const double psi1[2] = {psi[0] + v[0] * p.Ts, psi[1] + v[1] * p.Ts};
            double s[2];
            geo_h(&p.geo, x, psi1, s);
            err_px = fmax(err_px, hypot(s[0] - p.geo.cu, s[1] - p.geo.cv));
            err_psi = fmax(err_psi, fmax(fabs(ekf.xi[0] - psi[0]), fabs(ekf.xi[1] - psi[1])));
        }
    }
    CHECK(sin_blanco == 1); // solo el primer cuadro, con el EKF esperando la segunda detección
    CHECK(fallos_qp == 0);
    CHECK(aceptadas == n); // ninguna detección rechazada
    CHECK(err_px < 3.0);   // centrado (px)
    CHECK(err_psi < 2e-3); // estimación (rad)
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
// Blanco que maniobra (seno de 0,2 rad a 0,8 Hz en azimut: hasta ~5 rad/s^2), detectado en cada
// cuadro a 50 fps. Con la configuración por defecto el EKF lo sigue sin reiniciarse y el MPC lo
// mantiene cerca del centro. Con sigma_m = 0,5 (la configuración anterior) el filtro rechazaba
// detecciones y se reiniciaba ~20 veces en 6 s, y cada reinicio era un frenado del MPC.
static void sigue_un_blanco_que_maniobra(void)
{
    const MpcConfig p = mpc_config_por_defecto();
    const ConfigEKF c = config_ekf();
    CHECK(mpc_iniciar(&nm, &p));
    ekf_iniciar(&ekf, &c, &p.geo);
    const MpcBlanco b = {.predecir = ekf_predecir_blanco, .ctx = &ekf};
    const double pi = 3.14159265358979323846;
    double x[4] = {0.1, 0.05, 0, 0}, U[MPC_HORIZONTE][2], s2 = 0.0;
    unsigned semilla = 11;
    int reinicios = 0, sin_blanco = 0, ns = 0, iniciado = 0;
    const int n = (int)(6.0 / p.Ts);
    for (int k = 0; k < n; ++k) {
        const double t = k * p.Ts;
        const double psi[2] = {0.1 + 0.2 * sin(2 * pi * 0.8 * t), 0.05 + 0.08 * sin(2 * pi * 0.9 * t + 0.7)};
        MedicionEKF m = {t, {0, 0}, 1.0, {x[0], x[1]}};
        geo_h(&p.geo, m.q, psi, m.z);
        m.z[0] += ruido(&semilla);
        m.z[1] += ruido(&semilla);
        ekf_corregir(&ekf, &m, NULL);
        reinicios += iniciado && !ekf.inicializado;
        iniciado = ekf.inicializado;
        sin_blanco += mpc_resolver(&nm, &b, t, x, U) == MPC_SIN_BLANCO;
        for (int j = 0; j < 2; ++j) {
            x[j] += p.Ts * x[2 + j] + 0.5 * p.Ts * p.Ts * U[0][j];
            x[2 + j] += p.Ts * U[0][j];
        }
        if (t > 1.0) { // error de imagen (aproximado en ángulos) en t + T_s
            const double t1 = t + p.Ts;
            const double l1 = 0.1 + 0.2 * sin(2 * pi * 0.8 * t1), m1 = 0.05 + 0.08 * sin(2 * pi * 0.9 * t1 + 0.7);
            const double e = p.geo.fu * hypot(cos(m1) * (x[0] - l1), x[1] - m1);
            s2 += e * e;
            ns++;
        }
    }
    CHECK(reinicios == 0);
    CHECK(sin_blanco == 1); // solo el primer cuadro (arranque de dos puntos)
    CHECK(sqrt(s2 / ns) < 10.0); // px rms
    mpc_liberar(&nm);
}
//---------------------------------------------------------------------------
int main(void)
{
    PRUEBA(sin_estimacion_no_hay_blanco);
    PRUEBA(prediccion_igual_a_la_del_ekf);
    PRUEBA(lazo_cerrado_centra_el_blanco);
    PRUEBA(sigue_un_blanco_que_maniobra);
    FIN_PRUEBAS();
}
