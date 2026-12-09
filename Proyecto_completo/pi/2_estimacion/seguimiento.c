// seguimiento.c: supervisor del EKF (ver seguimiento.h).

// El EKF sabe predecir, pero no sabe cuándo dejar de hacerlo. Este supervisor recuerda la última
// certeza (psi_cert y una copia del EKF), deja que la torreta siga esa predicción un rato sin
// alejarse demasiado, después la hace volver a psi_cert y, si el blanco no aparece, la lleva a (0, 0).
// Para (re)arrancar el EKF exige varias detecciones seguidas que calcen: el ruido aislado no mueve
// la torreta.
//
// Flujo de seguimiento_cuadro:
//   detección aceptada por el EKF ------------------------> certeza (SIGUIENDO)
//   detección rechazada -> candidata -> confirmada -------> arranque + certeza (SIGUIENDO)
//                                    -> sin confirmar ---> sin_certeza
//   sin detección -> el EKF predice, se cortan candidatas -> sin_certeza
//   sin_certeza: PREDICIENDO -> VOLVIENDO -> EN_CERO según el tiempo desde t_cert.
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
// Perfil laser a 50 fps.
ConfigSeguimiento seguimiento_config_por_defecto(void)
{
    ConfigSeguimiento c;
    c.t_prediccion = 1.5; // s: cruza oclusiones de ~1 s
    c.deriva_max = 0.5;   // rad: ~1 FOV (640 px con f = 630 px)
    c.t_cero = 10.0;      // s
    c.confirmar = 3;      // cuadros (60 ms)
    // Un blanco a 1,5 rad/s avanza ~15 px por cuadro; con dos candidatas aún no se conoce su
    // velocidad, así que la segunda debe poder caer a esa distancia de la primera:
    c.radio_confirmar = 30.0; // px
    return c;
}
// -------------------------------------------------------------
// Deja el supervisor en SIN_BLANCO.
void seguimiento_iniciar(Seguimiento *s, const ConfigSeguimiento *cfg, const ConfigEKF *cfg_ekf,
                         const Geometria *geo)
{
    memset(s, 0, sizeof(*s));
    s->cfg = *cfg;
    s->nis = NAN;
    // Aquí se establece el rango de mediciones candidatas para arrancar el EKF:
    if (s->cfg.confirmar < 2)
        s->cfg.confirmar = 2;
    if (s->cfg.confirmar > SEG_CONFIRMAR_MAX)
        s->cfg.confirmar = SEG_CONFIRMAR_MAX;
    ekf_iniciar(&s->ekf, cfg_ekf, geo);
    s->modo = SEG_SIN_BLANCO;
}
// ==========================================================================================
// Candidatas (confirmación):
// -------------------------------------------------------------
// Diferencia de azimut a - b por el camino corto, en [-pi, pi].
//   Recordemos:
//   - El azimut es un ángulo: 179° y -179° están a 2° de distancia, no a 358°.
//   - remainder(x, 2 pi) resta a x el múltiplo de 2 pi más cercano: 358° -> -2°.
static double dif_az(double a, double b)
{
    return remainder(a - b, DOS_PI);
}
// -------------------------------------------------------------
// Agrega una detección que el EKF no aceptó a la cadena de candidatas.
//   Recordemos:
//   - Calza si cae a menos de radio_confirmar de donde la esperan las anteriores:
//       1ª candidata: siempre (inicia la cadena).
//       2ª: cerca de la 1ª (aún no se conoce la velocidad).
//       3ª en adelante: cerca de última + (última - penúltima), es decir, a velocidad constante.
//   - Si no calza, se descarta la cadena y empieza una nueva con ella.
// Devuelve 1 si ya hay `confirmar` candidatas seguidas que calzan.
static int agregar_candidata(Seguimiento *s, const MedicionEKF *m)
{
    double psi[2];
    geo_inversa(&s->ekf.geo, m->q, m->z, psi); // píxel -> dirección respecto de la base
    const int n = s->n_cand;                   // candidatas que ya hay en la cadena

    // 1. ¿Calza con la cadena? (con n = 0 no hay con qué comparar)
    if (n > 0) {
        // Posición esperada: la última candidata...
        const double *ultima = s->cand_psi[n - 1];
        double esperado[2] = {ultima[0], ultima[1]};
        // ...más el último desplazamiento, si hay dos o más:
        if (n > 1) {
            const double *penultima = s->cand_psi[n - 2];
            esperado[0] += dif_az(ultima[0], penultima[0]); // desplazamiento en azimut
            esperado[1] += ultima[1] - penultima[1]; // desplazamiento en elevación
        }
        // Distancia entre la detección y lo esperado, comparada con el radio:
        const double radio = s->cfg.radio_confirmar / s->ekf.geo.fu; // px -> rad
        const double distancia = hypot(dif_az(psi[0], esperado[0]), psi[1] - esperado[1]);
        if (distancia > radio)
            s->n_cand = 0; // no calza: se descarta la cadena y esta detección inicia una nueva
    }

    // 2. Se agrega al final de la cadena (nueva o no):
    s->cand[s->n_cand] = *m;            // la medición, para el arranque del EKF
    s->cand_psi[s->n_cand][0] = psi[0]; // su dirección, para comparar con las siguientes
    s->cand_psi[s->n_cand][1] = psi[1];
    s->n_cand++;

    // 3. ¿Ya hay suficientes para confirmar?
    return s->n_cand >= s->cfg.confirmar;
}
// -------------------------------------------------------------
// Arranca el EKF desde las candidatas confirmadas con el arranque de dos puntos: la primera y la
// última (posición = la última; velocidad = diferencia entre ambas).
static void arrancar_desde_candidatas(Seguimiento *s)
{
    ekf_reiniciar(&s->ekf);
    ekf_corregir(&s->ekf, &s->cand[0], NULL);               // punto 1
    ekf_corregir(&s->ekf, &s->cand[s->n_cand - 1], NULL);   // punto 2
    s->n_cand = 0;
}
// ==========================================================================================
// Modos:
// -------------------------------------------------------------
// El EKF acaba de corregir: su estado pasa a ser la nueva certeza (SIGUIENDO).
// La copia ekf_cert predice a velocidad constante (aceleración = 0).
static void certeza(Seguimiento *s)
{
    s->hay_cert = 1;
    s->ekf_cert = s->ekf;
    s->ekf_cert.xi[4] = s->ekf_cert.xi[5] = 0.0; // sin aceleración
    s->psi_cert[0] = s->ekf.xi[0];
    s->psi_cert[1] = s->ekf.xi[1];
    s->t_cert = s->ekf.t;
    s->n_cand = 0;
    s->modo = SEG_SIGUIENDO;
}
// -------------------------------------------------------------
// Cuadro sin certeza (ninguna detección aceptada ni confirmada): elige el modo según el tiempo
// desde la última certeza.
//   Recordemos:
//   - dt < t_prediccion: PREDICIENDO (desde ekf_cert, aunque el EKF ya se haya reiniciado).
//   - dt < t_cero: VOLVIENDO a psi_cert; después, EN_CERO.
//   - Fuera de PREDICIENDO el EKF se reinicia: el próximo arranque pasa por la confirmación.
static void sin_certeza(Seguimiento *s, double t)
{
    const double dt = t - s->t_cert;
    if (s->hay_cert && dt < s->cfg.t_prediccion) {
        s->modo = SEG_PREDICIENDO;
        return;
    }
    if (s->ekf.inicializado)
        ekf_reiniciar(&s->ekf);
    if (!s->hay_cert)
        s->modo = SEG_SIN_BLANCO;
    else
        s->modo = dt < s->cfg.t_cero ? SEG_VOLVIENDO : SEG_EN_CERO;
}
// ==========================================================================================
// Un cuadro:
// -------------------------------------------------------------
// Recordemos el flujo:
//   1. Con detección: si el EKF la acepta, hay certeza. Si no (rechazada o EKF sin iniciar), es
//      candidata; con `confirmar` seguidas que calzan, el EKF arranca desde ellas.
//   2. Sin detección: el EKF predice y la cadena de candidatas se corta ("seguidas" = cuadros
//      consecutivos).
//   3. Si el cuadro no dio certeza (sin detección, o detección rechazada y sin confirmar):
//      sin_certeza elige el modo.
int seguimiento_cuadro(Seguimiento *s, const MedicionEKF *m, double t)
{
    s->nis = NAN;
    if (m) { // paso 1
        if (s->ekf.inicializado && ekf_corregir(&s->ekf, m, &s->nis)) {
            certeza(s); // aceptada
            return 1;
        }
        if (agregar_candidata(s, m)) {
            arrancar_desde_candidatas(s); // confirmada
            certeza(s);
            return 1;
        }
    } else { // paso 2
        s->n_cand = 0;
        if (s->ekf.inicializado)
            ekf_sin_medicion(&s->ekf, t);
    }
    sin_certeza(s, t); // paso 3
    return 0;
}
// ==========================================================================================
// Referencia para el MPC:
// -------------------------------------------------------------
// Si el nodo xi se aleja más de deriva_max de psi_cert, lo deja en el borde de ese círculo y sin
// velocidad ni aceleración (la referencia no empuja más allá).
static void recortar(const Seguimiento *s, double xi[EKF_N])
{
    const double d_az = dif_az(xi[0], s->psi_cert[0]);
    const double d_el = xi[1] - s->psi_cert[1];
    const double distancia = hypot(d_az, d_el);
    if (distancia <= s->cfg.deriva_max)
        return; // dentro del círculo
    const double escala = s->cfg.deriva_max / distancia; // lleva el nodo al borde
    xi[0] = s->psi_cert[0] + escala * d_az;
    xi[1] = s->psi_cert[1] + escala * d_el;
    for (int k = 2; k < EKF_N; ++k)
        xi[k] = 0.0; // velocidad y aceleración
}
// -------------------------------------------------------------
// Blanco quieto en psi en todos los nodos, con P0 = 0 (se sabe a dónde ir).
static void quieto(const double psi[2], int n, double xi[][EKF_N], double P0[EKF_N * EKF_N])
{
    memset(xi, 0, (size_t)n * EKF_N * sizeof(double));
    memset(P0, 0, EKF_N * EKF_N * sizeof(double));
    for (int nodo = 0; nodo < n; ++nodo) {
        xi[nodo][0] = psi[0];
        xi[nodo][1] = psi[1];
    }
}
// -------------------------------------------------------------
// Referencia del horizonte según el modo:
//  - SIN_BLANCO y SIGUIENDO: la predicción del EKF (sin iniciar, P0 infinita: el MPC frena).
//  - PREDICIENDO: la de ekf_cert, recortada a deriva_max y con P0 = 0 (la deriva ya está acotada,
//    así que el MPC no debe frenar).
//  - VOLVIENDO: blanco quieto en psi_cert.
//  - EN_CERO: blanco quieto en (0, 0).
void seguimiento_predecir_blanco(const void *ctx, double t0, double Ts, int n, double xi[][EKF_N],
                                 double P0[EKF_N * EKF_N])
{
    const Seguimiento *s = ctx;
    static const double CERO[2] = {0.0, 0.0};
    switch (s->modo) {
    case SEG_VOLVIENDO:
        quieto(s->psi_cert, n, xi, P0);
        return;
    case SEG_EN_CERO:
        quieto(CERO, n, xi, P0);
        return;
    case SEG_PREDICIENDO:
        ekf_predecir_blanco(&s->ekf_cert, t0, Ts, n, xi, P0);
        for (int nodo = 0; nodo < n; ++nodo)
            recortar(s, xi[nodo]);
        memset(P0, 0, EKF_N * EKF_N * sizeof(double));
        return;
    default: // SIN_BLANCO y SIGUIENDO
        ekf_predecir_blanco(&s->ekf, t0, Ts, n, xi, P0);
    }
}
