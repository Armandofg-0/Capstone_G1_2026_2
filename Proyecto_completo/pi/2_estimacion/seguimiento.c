// seguimiento.c: supervisor del EKF (ver seguimiento.h y docs/PREDICCION_PLAN.md).

// Ideas clave (en palabras simples): el EKF sabe predecir, pero no sabe cuándo dejar de hacerlo.
// Este supervisor recuerda la última dirección en que hubo certeza (psi_cert), deja que la
// torreta siga la predicción un rato y sin alejarse demasiado de ahí, y después la hace volver.
// Para (re)arrancar el EKF exige varias detecciones seguidas que calcen entre sí: una detección
// de ruido suelta nunca mueve la torreta.
//
// Orden del archivo: configuración e inicio, candidatas (confirmación), modos, el cuadro
// (seguimiento_cuadro) y la referencia para el MPC (seguimiento_predecir_blanco).
#include "seguimiento.h"

#include <math.h>
#include <string.h>

#define DOS_PI 6.28318530717958647692

// ==========================================================================================
// Configuración e inicio:
// -------------------------------------------------------------
// Perfil laser a 50 fps (docs/PREDICCION_PLAN.md, "Parámetros").
ConfigSeguimiento seguimiento_config_por_defecto(void)
{
    ConfigSeguimiento c;
    c.t_prediccion = 0.3; // s: del orden de lo que el EKF ya aguantaba sin corregir (0,34 s)
    c.deriva_max = 0.18;  // rad: ~media FOV (r_fov = 180 px con f = 500 px)
    c.confirmar = 3;      // cuadros (60 ms)
    // px: un blanco a 1,5 rad/s se mueve ~15 px por cuadro, así que con dos candidatas aún no se
    // conoce su velocidad y la segunda tiene que poder caer a esa distancia de la primera.
    c.radio_confirmar = 30.0;
    return c;
}
// -------------------------------------------------------------
// Deja el supervisor en SIN_BLANCO. El EKF ya no se reinicia solo ante una detección fuera de la
// puerta (reiniciar_tras_fallos = 0): de eso se encarga la confirmación.
void seguimiento_iniciar(Seguimiento *s, const ConfigSeguimiento *cfg, const ConfigEKF *cfg_ekf,
                         const Geometria *geo)
{
    memset(s, 0, sizeof(*s));
    s->cfg = *cfg;
    s->nis = NAN;
    // El arranque de dos puntos necesita al menos dos candidatas, y tienen que caber:
    if (s->cfg.confirmar < 2)
        s->cfg.confirmar = 2;
    if (s->cfg.confirmar > SEG_CONFIRMAR_MAX)
        s->cfg.confirmar = SEG_CONFIRMAR_MAX;
    ConfigEKF ce = *cfg_ekf;
    ce.reiniciar_tras_fallos = 0;
    ekf_iniciar(&s->ekf, &ce, geo);
    s->modo = SEG_SIN_BLANCO;
}
// ==========================================================================================
// Candidatas (confirmación):
// -------------------------------------------------------------
// Diferencia de azimut llevada a [-pi, pi] (el pan da la vuelta).
static double dif_az(double a, double b)
{
    return remainder(a - b, DOS_PI);
}
// -------------------------------------------------------------
// Agrega una detección que el EKF no aceptó. Calza con las anteriores si cae a menos de
// radio_confirmar de donde ellas la ponen: la última, o la recta que pasa por las dos últimas
// (velocidad constante) si hay dos o más. Si no calza, empieza una cadena nueva con ella.
// Devuelve 1 si ya hay `confirmar` candidatas seguidas que calzan.
static int agregar_candidata(Seguimiento *s, const MedicionEKF *m)
{
    double psi[2];
    geo_inversa(&s->ekf.geo, m->q, m->z, psi); // píxel -> dirección respecto de la base
    const int n = s->n_cand;
    if (n > 0) {
        const double *a = s->cand_psi[n - 1];
        double esperado[2] = {a[0], a[1]};
        if (n > 1) { // extrapolación con la velocidad de las dos últimas
            const double *b = s->cand_psi[n - 2];
            esperado[0] += dif_az(a[0], b[0]);
            esperado[1] += a[1] - b[1];
        }
        const double radio = s->cfg.radio_confirmar / s->ekf.geo.fu; // px -> rad
        if (hypot(dif_az(psi[0], esperado[0]), psi[1] - esperado[1]) > radio)
            s->n_cand = 0; // no calza: cadena nueva
    }
    s->cand[s->n_cand] = *m;
    s->cand_psi[s->n_cand][0] = psi[0];
    s->cand_psi[s->n_cand][1] = psi[1];
    s->n_cand++;
    return s->n_cand >= s->cfg.confirmar;
}
// -------------------------------------------------------------
// Arranca el EKF de nuevo desde las candidatas confirmadas: arranque de dos puntos con la primera
// y la última (posición = la última; velocidad = la diferencia entre ambas).
static void arrancar_desde_candidatas(Seguimiento *s)
{
    ekf_reiniciar(&s->ekf);
    ekf_corregir(&s->ekf, &s->cand[0], NULL);
    ekf_corregir(&s->ekf, &s->cand[s->n_cand - 1], NULL);
    s->n_cand = 0;
}
// ==========================================================================================
// Modos:
// -------------------------------------------------------------
// El EKF acaba de corregir: su dirección es la nueva certeza.
static void certeza(Seguimiento *s)
{
    s->hay_cert = 1;
    s->psi_cert[0] = s->ekf.xi[0];
    s->psi_cert[1] = s->ekf.xi[1];
    s->t_cert = s->ekf.t;
    s->n_cand = 0;
    s->modo = SEG_SIGUIENDO;
}
// -------------------------------------------------------------
// Cuadro sin corregir en t: se predice mientras dure t_prediccion (y el EKF siga iniciado); si no,
// se vuelve a psi_cert. Al volver, el EKF se reinicia: la percepción busca en toda la imagen y el
// próximo arranque pasa por la confirmación.
static void sin_corregir(Seguimiento *s, double t)
{
    if (s->ekf.inicializado && t - s->t_cert < s->cfg.t_prediccion) {
        s->modo = SEG_PREDICIENDO;
        return;
    }
    if (s->ekf.inicializado)
        ekf_reiniciar(&s->ekf);
    s->modo = s->hay_cert ? SEG_VOLVIENDO : SEG_SIN_BLANCO;
}
// ==========================================================================================
// Un cuadro:
// -------------------------------------------------------------
// 1. Con detección: si el EKF la acepta, hay certeza. Si no (rechazada o EKF sin iniciar), es una
//    candidata; con `confirmar` seguidas que calzan, el EKF arranca desde ellas.
// 2. Sin detección: el EKF predice y la cadena de candidatas se corta ("seguidas" = cuadros
//    consecutivos).
// 3. Sin corregir en este cuadro: PREDICIENDO, VOLVIENDO o SIN_BLANCO (sin_corregir).
int seguimiento_cuadro(Seguimiento *s, const MedicionEKF *m, double t)
{
    s->nis = NAN;
    if (m) {
        if (s->ekf.inicializado && ekf_corregir(&s->ekf, m, &s->nis)) {
            certeza(s);
            return 1;
        }
        if (agregar_candidata(s, m)) {
            arrancar_desde_candidatas(s);
            certeza(s);
            return 1;
        }
    } else {
        s->n_cand = 0;
        if (s->ekf.inicializado)
            ekf_sin_medicion(&s->ekf, t);
    }
    sin_corregir(s, t);
    return 0;
}
// ==========================================================================================
// Referencia para el MPC:
// -------------------------------------------------------------
// Si el nodo xi se aleja más de deriva_max de psi_cert, lo deja en el borde de ese círculo y sin
// velocidad ni aceleración (la referencia no empuja más allá).
static void recortar(const Seguimiento *s, double xi[EKF_N])
{
    const double d0 = dif_az(xi[0], s->psi_cert[0]), d1 = xi[1] - s->psi_cert[1];
    const double r = hypot(d0, d1);
    if (r <= s->cfg.deriva_max)
        return;
    const double k = s->cfg.deriva_max / r;
    xi[0] = s->psi_cert[0] + k * d0;
    xi[1] = s->psi_cert[1] + k * d1;
    for (int i = 2; i < EKF_N; ++i)
        xi[i] = 0.0;
}
// -------------------------------------------------------------
// Según el modo:
//  - SIN_BLANCO y SIGUIENDO: la predicción del EKF tal cual (sin iniciar, P0 infinita: el MPC frena);
//  - PREDICIENDO: la del EKF, con cada nodo recortado a deriva_max de psi_cert;
//  - VOLVIENDO: un blanco quieto en psi_cert, con P0 = 0 (se sabe a dónde ir).
void seguimiento_predecir_blanco(const void *ctx, double t0, double Ts, int n, double xi[][EKF_N],
                                 double P0[EKF_N * EKF_N])
{
    const Seguimiento *s = ctx;
    if (s->modo == SEG_VOLVIENDO) {
        memset(xi, 0, (size_t)n * EKF_N * sizeof(double));
        memset(P0, 0, EKF_N * EKF_N * sizeof(double));
        for (int i = 0; i < n; ++i) {
            xi[i][0] = s->psi_cert[0];
            xi[i][1] = s->psi_cert[1];
        }
        return;
    }
    ekf_predecir_blanco(&s->ekf, t0, Ts, n, xi, P0);
    if (s->modo == SEG_PREDICIENDO)
        for (int i = 0; i < n; ++i)
            recortar(s, xi[i]);
}
