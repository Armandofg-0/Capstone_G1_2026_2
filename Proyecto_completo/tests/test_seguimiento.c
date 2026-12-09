// Supervisor del EKF (pi/2_estimacion/seguimiento.h) en lazo cerrado con el MPC.
//
// Banco: cada cuadro (50 fps) la cámara ve el blanco con la pose actual de la torreta (1 px de
// ruido, solo si cae dentro de la imagen), el supervisor decide la referencia y el MPC mueve una
// torreta ideal (doble integrador). Escenarios:
//  - el blanco para en seco y sigue visible: deriva acotada y reenganche rápido;
//  - ruido aislado (también tras una oclusión corta): la torreta no salta;
//  - el blanco desaparece en movimiento: sigue la predicción, vuelve a la última posición con
//    certeza y se queda ahí;
//  - oclusión de 1 s de un blanco en movimiento: la torreta lo sigue a ciegas y lo retoma al salir;
//  - el blanco reaparece mientras vuelve: lo retoma;
//  - t_cero sin certeza: la torreta va a (0, 0) y lo retoma si reaparece;
//  - el filtro solo arranca con detecciones que se confirman entre sí.
#include <string.h>

#include "mpc.h"
#include "prueba.h"
#include "seguimiento.h"

#define ANCHO 640.0 // imagen (px)
#define ALTO 480.0
#define TOL_CENTRO 0.006 // rad (3 px con f = 500 px): "sobre el blanco"

// ==========================================================================================
// Banco de pruebas:
// -------------------------------------------------------------
typedef struct {
    MpcConfig p;
    Mpc mpc;
    Seguimiento seg;
    ConfigSeguimiento cfg;
    double x[4];        // torreta: [pan, tilt, pan_dot, tilt_dot]
    unsigned semilla;
    int adquirido;      // 1 desde que el supervisor salió de SIN_BLANCO
    int sin_blanco;     // cuadros con MPC_SIN_BLANCO después de adquirir el blanco
    int fallos_qp;
} Banco;
static Banco b; // global: el MPC es grande para la pila

// Ruido uniforme en [-0.5, 0.5) reproducible.
static double ruido(unsigned *s)
{
    *s = *s * 1103515245u + 12345u;
    return ((*s >> 8) & 0xffff) / 65536.0 - 0.5;
}
// Distancia angular entre dos direcciones (ángulos chicos, elevación cerca de 0).
static double dist(const double a[2], const double c[2])
{
    return hypot(a[0] - c[0], a[1] - c[1]);
}
// -------------------------------------------------------------
static void banco_iniciar(double pan, double tilt)
{
    memset(&b, 0, sizeof(b));
    b.p = mpc_config_por_defecto();
    CHECK(mpc_iniciar(&b.mpc, &b.p));
    b.cfg = seguimiento_config_por_defecto();
    const ConfigEKF ce = ekf_config_por_defecto();
    seguimiento_iniciar(&b.seg, &b.cfg, &ce, &b.p.geo);
    b.x[0] = pan;
    b.x[1] = tilt;
    b.semilla = 7;
}
// -------------------------------------------------------------
// Un cuadro en t. psi: blanco real (NULL si no está); z_falso: un píxel de ruido que se detecta en
// lugar del blanco (NULL si no). Si el blanco cae fuera de la imagen, no hay detección.
static void banco_cuadro(double t, const double *psi, const double *z_falso)
{
    MedicionEKF m = {t, {0, 0}, 1.0, {b.x[0], b.x[1]}};
    int hay = 0;
    if (z_falso) {
        m.z[0] = z_falso[0];
        m.z[1] = z_falso[1];
        hay = 1;
    } else if (psi && geo_az(m.q, psi) > 0.0) {
        geo_h(&b.p.geo, m.q, psi, m.z);
        hay = m.z[0] >= 0.0 && m.z[0] < ANCHO && m.z[1] >= 0.0 && m.z[1] < ALTO;
        m.z[0] += ruido(&b.semilla);
        m.z[1] += ruido(&b.semilla);
    }
    seguimiento_cuadro(&b.seg, hay ? &m : NULL, t);
    b.adquirido |= b.seg.modo != SEG_SIN_BLANCO;

    const MpcBlanco blanco = {seguimiento_predecir_blanco, &b.seg};
    double U[MPC_HORIZONTE][2];
    const int r = mpc_resolver(&b.mpc, &blanco, t, b.x, U);
    b.sin_blanco += b.adquirido && r == MPC_SIN_BLANCO;
    b.fallos_qp += r != 0 && r != MPC_SIN_BLANCO;
    const double Ts = b.p.Ts;
    for (int j = 0; j < 2; ++j) { // doble integrador exacto durante Ts
        b.x[j] += Ts * b.x[2 + j] + 0.5 * Ts * Ts * U[0][j];
        b.x[2 + j] += Ts * U[0][j];
    }
}
// -------------------------------------------------------------
// Referencia que recibe el MPC: los n primeros nodos desde t.
static void referencia(double t, int n, double xi[][EKF_N])
{
    double P0[EKF_N * EKF_N];
    seguimiento_predecir_blanco(&b.seg, t, b.p.Ts, n, xi, P0);
}

// ==========================================================================================
// Pruebas:
// -------------------------------------------------------------
// Escenario A: el blanco cruza a 1,5 rad/s y para en seco, siempre visible. La referencia del MPC
// sigue un momento la predicción (que sigue avanzando), pero nunca a más de deriva_max del punto
// de parada, y en 0,2 s vuelve a estar sobre el blanco, sin que el MPC lo dé por perdido.
static void para_en_seco_y_se_reengancha(void)
{
    banco_iniciar(-0.4, 0.05);
    const double Ts = b.p.Ts, t_parada = 0.6, v = 1.5;
    const double parada[2] = {-0.4 + v * t_parada, 0.05};
    double deriva = 0.0, t_reenganche = INFINITY;
    for (int k = 0; k * Ts < 2.0; ++k) {
        const double t = k * Ts;
        const double psi[2] = {-0.4 + v * fmin(t, t_parada), 0.05};
        banco_cuadro(t, psi, NULL);
        if (t < t_parada)
            continue;
        double xi[1][EKF_N];
        referencia(t, 1, xi);
        const double d = dist(xi[0], parada);
        deriva = fmax(deriva, d);
        if (d < TOL_CENTRO && b.seg.modo == SEG_SIGUIENDO) {
            if (t_reenganche == INFINITY)
                t_reenganche = t;
        } else {
            t_reenganche = INFINITY; // tiene que quedarse enganchado
        }
    }
    CHECK(deriva <= b.cfg.deriva_max);
    CHECK(t_reenganche - t_parada <= 0.2);
    CHECK(b.sin_blanco == 0);
    CHECK(b.fallos_qp == 0);
    mpc_liberar(&b.mpc);
}
// -------------------------------------------------------------
// Blanco quieto. Ruido aislado que no se repite en el mismo lugar: tres esquinas distintas en
// cuadros seguidos, y una esquina sola justo después de una oclusión corta (4 cuadros sin
// detección, que antes bastaba para reiniciar el filtro sobre el ruido). La referencia nunca deja
// el blanco.
static void ruido_aislado_no_hace_saltar(void)
{
    const double psi[2] = {0.1, 0.05};
    banco_iniciar(psi[0], psi[1]);
    const double esquinas[3][2] = {{5, 5}, {635, 5}, {5, 475}};
    const double Ts = b.p.Ts;
    double peor = 0.0;
    for (int k = 0; k * Ts < 3.0; ++k) {
        const double t = k * Ts;
        if (k >= 50 && k <= 52)
            banco_cuadro(t, psi, esquinas[k - 50]); // tres esquinas distintas seguidas
        else if (k >= 100 && k <= 103)
            banco_cuadro(t, NULL, NULL);            // oclusión corta
        else if (k == 104)
            banco_cuadro(t, psi, esquinas[0]);      // ruido justo al salir de la oclusión
        else
            banco_cuadro(t, psi, NULL);
        if (k >= 10) { // ya adquirido
            double xi[1][EKF_N];
            referencia(t, 1, xi);
            peor = fmax(peor, dist(xi[0], psi));
        }
    }
    CHECK(peor < TOL_CENTRO);
    CHECK(b.sin_blanco == 0);
    CHECK(b.seg.modo == SEG_SIGUIENDO);
    mpc_liberar(&b.mpc);
}
// -------------------------------------------------------------
// Escenario B: el blanco cruza a 1 rad/s y desaparece. Durante t_prediccion la torreta sigue la
// trayectoria predicha (sigue avanzando), sin que ningún nodo de la referencia se aleje más de
// deriva_max de la última posición vista. Después vuelve a esa posición y se queda quieta ahí. El
// MPC nunca da el blanco por perdido (no frena donde esté).
static void desaparece_sigue_prediccion_y_vuelve(void)
{
    banco_iniciar(-0.4, 0.05);
    const double Ts = b.p.Ts, t_perdida = 1.0, v = 1.0;
    double ultima[2] = {0, 0.05}, t_ultima = 0.0;
    int modo_mal = 0, deriva_mal = 0;
    double pan_en_prediccion = -INFINITY;
    const double t_fin = t_perdida + b.cfg.t_prediccion + 2.0;
    for (int k = 0; k * Ts < t_fin; ++k) {
        const double t = k * Ts;
        const double psi[2] = {-0.4 + v * t, 0.05};
        const int visible = t < t_perdida - 1e-9;
        if (visible) {
            ultima[0] = psi[0];
            t_ultima = t;
        }
        banco_cuadro(t, visible ? psi : NULL, NULL);
        if (visible)
            continue;
        const double dt = t - t_ultima; // tiempo sin detección
        if (dt < b.cfg.t_prediccion - 1e-9) {
            modo_mal += b.seg.modo != SEG_PREDICIENDO;
            double xi[MPC_HORIZONTE + 1][EKF_N];
            referencia(t, MPC_HORIZONTE + 1, xi);
            for (int i = 0; i <= MPC_HORIZONTE; ++i)
                deriva_mal += dist(xi[i], ultima) > b.cfg.deriva_max + 0.01;
            pan_en_prediccion = fmax(pan_en_prediccion, b.x[0]);
        } else if (dt > b.cfg.t_prediccion + Ts) {
            modo_mal += b.seg.modo != SEG_VOLVIENDO;
        }
    }
    CHECK(modo_mal == 0);
    CHECK(deriva_mal == 0);
    CHECK(pan_en_prediccion > ultima[0] + 0.1); // siguió la trayectoria predicha
    CHECK(dist(b.x, ultima) < 0.01);              // volvió a la última posición vista
    CHECK(hypot(b.x[2], b.x[3]) < 0.01);          // y se quedó quieta
    CHECK(b.sin_blanco == 0);
    CHECK(b.fallos_qp == 0);
    mpc_liberar(&b.mpc);
}
// -------------------------------------------------------------
// Oclusión: el blanco cruza a 0,3 rad/s y pasa 1 s tapado (menos que t_prediccion). Durante la
// oclusión la torreta sigue apuntando cerca de donde va el blanco (la predicción no se corta aunque
// el EKF se reinicie), y al salir lo retoma en confirmar cuadros, ya centrado.
static void oclusion_sigue_y_retoma(void)
{
    banco_iniciar(-0.5, 0.05);
    const double Ts = b.p.Ts, t_tapa = 1.0, t_destapa = 2.0, v = 0.3;
    CHECK(t_destapa - t_tapa < b.cfg.t_prediccion);
    double peor_tapado = 0.0, peor_despues = 0.0;
    int modo_mal = 0, cuadros_hasta_seguir = -1, n_visto = 0;
    for (int k = 0; k * Ts < 3.0; ++k) {
        const double t = k * Ts;
        const double psi[2] = {-0.5 + v * t, 0.05};
        const int tapado = t >= t_tapa - 1e-9 && t < t_destapa - 1e-9;
        banco_cuadro(t, tapado ? NULL : psi, NULL);
        if (tapado) {
            modo_mal += b.seg.modo != SEG_PREDICIENDO;
            if (t > t_tapa + 0.2) // la torreta arranca en el blanco: se mide pasado el primer tramo
                peor_tapado = fmax(peor_tapado, dist(b.x, psi));
        } else if (t >= t_destapa - 1e-9) {
            ++n_visto;
            if (cuadros_hasta_seguir < 0 && b.seg.modo == SEG_SIGUIENDO)
                cuadros_hasta_seguir = n_visto;
            if (t > t_destapa + 0.5)
                peor_despues = fmax(peor_despues, dist(b.x, psi));
        }
    }
    CHECK(modo_mal == 0);
    CHECK(peor_tapado < 0.03);  // a ciegas, cerca del blanco (~15 px)
    CHECK(cuadros_hasta_seguir > 0 && cuadros_hasta_seguir <= b.cfg.confirmar);
    CHECK(peor_despues < 0.01); // y de nuevo sobre él
    CHECK(b.sin_blanco == 0);
    CHECK(b.fallos_qp == 0);
    mpc_liberar(&b.mpc);
}
// -------------------------------------------------------------
// Como desaparece_..., pero con la torreta ya de vuelta el blanco reaparece quieto cerca (dentro de
// la imagen): en confirmar + 1 cuadros vuelve a SIGUIENDO y al final la torreta lo centra.
static void reaparece_mientras_vuelve(void)
{
    banco_iniciar(-0.4, 0.05);
    const double Ts = b.p.Ts, t_perdida = 1.0, v = 1.0;
    const double t_vuelve = t_perdida + b.cfg.t_prediccion + 1.5;
    const double ultima[2] = {-0.4 + v * (t_perdida - Ts), 0.05};
    const double nuevo[2] = {ultima[0] + 0.06, ultima[1] - 0.03};
    int cuadros_hasta_seguir = -1, n_visto = 0;
    for (int k = 0; k * Ts < t_vuelve + 1.5; ++k) {
        const double t = k * Ts;
        if (t < t_perdida - 1e-9) {
            const double psi[2] = {-0.4 + v * t, 0.05};
            banco_cuadro(t, psi, NULL);
        } else if (t < t_vuelve - 1e-9) {
            banco_cuadro(t, NULL, NULL);
        } else {
            CHECK(n_visto > 0 || b.seg.modo == SEG_VOLVIENDO); // reaparece mientras vuelve
            banco_cuadro(t, nuevo, NULL);
            ++n_visto;
            if (cuadros_hasta_seguir < 0 && b.seg.modo == SEG_SIGUIENDO)
                cuadros_hasta_seguir = n_visto;
        }
    }
    CHECK(cuadros_hasta_seguir > 0 && cuadros_hasta_seguir <= b.cfg.confirmar + 1);
    CHECK(dist(b.x, nuevo) < 0.01);
    CHECK(b.sin_blanco == 0);
    CHECK(b.fallos_qp == 0);
    mpc_liberar(&b.mpc);
}
// -------------------------------------------------------------
// Blanco quieto fuera del centro que desaparece. Hasta t_cero desde la última certeza la torreta
// espera en ella; después va a (0, 0) (EN_CERO). Si el blanco reaparece en la imagen, lo retoma.
static void sin_certeza_vuelve_a_cero(void)
{
    const double psi[2] = {0.3, 0.1};
    banco_iniciar(psi[0], psi[1]);
    const double Ts = b.p.Ts, t_perdida = 0.5;
    const double t_cero = t_perdida - Ts + b.cfg.t_cero; // instante en que se cumple t_cero
    int modo_mal = 0;
    double peor_espera = 0.0;
    int k = 0;
    for (; k * Ts < t_cero + 2.0; ++k) {
        const double t = k * Ts;
        banco_cuadro(t, t < t_perdida - 1e-9 ? psi : NULL, NULL);
        if (t > t_perdida + b.cfg.t_prediccion + 0.5 && t < t_cero - Ts)
            peor_espera = fmax(peor_espera, dist(b.x, psi)), modo_mal += b.seg.modo != SEG_VOLVIENDO;
        else if (t > t_cero + Ts)
            modo_mal += b.seg.modo != SEG_EN_CERO;
    }
    CHECK(modo_mal == 0);
    CHECK(peor_espera < 0.01);                  // esperó en la última certeza
    CHECK(hypot(b.x[0], b.x[1]) < 0.01);        // y fue a (0, 0)
    CHECK(hypot(b.x[2], b.x[3]) < 0.01);
    CHECK(b.sin_blanco == 0);
    const double nuevo[2] = {0.1, -0.05};       // reaparece dentro de la imagen
    for (int i = 0; i < 75; ++i, ++k)
        banco_cuadro(k * Ts, nuevo, NULL);
    CHECK(b.seg.modo == SEG_SIGUIENDO);
    CHECK(dist(b.x, nuevo) < 0.01);
    CHECK(b.fallos_qp == 0);
    mpc_liberar(&b.mpc);
}
// -------------------------------------------------------------
// Arranque: una detección suelta, o dos que no calzan entre sí, no arrancan el filtro. confirmar
// detecciones seguidas del mismo blanco sí (en el último de esos cuadros).
static void arranque_requiere_confirmacion(void)
{
    banco_iniciar(0.0, 0.0);
    const double Ts = b.p.Ts;
    const double suelta[2] = {100, 100}, otra[2] = {500, 400};
    int k = 0;
    banco_cuadro(k * Ts, NULL, suelta), ++k; // una sola
    for (int i = 0; i < 5; ++i)
        banco_cuadro(k * Ts, NULL, NULL), ++k;
    CHECK(b.seg.modo == SEG_SIN_BLANCO && !b.seg.ekf.inicializado);
    banco_cuadro(k * Ts, NULL, suelta), ++k; // dos que no calzan
    banco_cuadro(k * Ts, NULL, otra), ++k;
    CHECK(b.seg.modo == SEG_SIN_BLANCO && !b.seg.ekf.inicializado);

    const double psi[2] = {0.05, -0.02}; // el blanco de verdad, quieto
    for (int i = 1; i <= b.cfg.confirmar; ++i) {
        banco_cuadro(k * Ts, psi, NULL), ++k;
        CHECK((b.seg.modo == SEG_SIGUIENDO) == (i == b.cfg.confirmar));
    }
    mpc_liberar(&b.mpc);
}
// ==========================================================================================
int main(void)
{
    PRUEBA(para_en_seco_y_se_reengancha);
    PRUEBA(ruido_aislado_no_hace_saltar);
    PRUEBA(desaparece_sigue_prediccion_y_vuelve);
    PRUEBA(oclusion_sigue_y_retoma);
    PRUEBA(reaparece_mientras_vuelve);
    PRUEBA(sin_certeza_vuelve_a_cero);
    PRUEBA(arranque_requiere_confirmacion);
    FIN_PRUEBAS();
}
