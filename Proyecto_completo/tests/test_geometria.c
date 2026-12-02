// Geometria con rotacion pura (pi/geometria/geometria.h, generada por pi/geometria/codegen/geometria.py) y prediccion
// de Singer del blanco (tests/blanco_singer.h).
#include <math.h>
#include <stdlib.h>

#include <string.h>

#include "blanco_singer.h"
#include "geometria.h"
#include "prueba.h"
#include "singer_gen.h"

static const Geometria G = {500.0, 480.0, 320.0, 240.0};

// Punto aleatorio reproducible: pose y direccion del blanco cerca del eje optico.
static void punto(int i, double q[2], double psi[2])
{
    srand(1000 + i);
    const double r0 = rand() / (double)RAND_MAX, r1 = rand() / (double)RAND_MAX;
    const double r2 = rand() / (double)RAND_MAX, r3 = rand() / (double)RAND_MAX;
    q[0] = -2.0 + 4.0 * r0;
    q[1] = -1.0 + 2.0 * r1;
    psi[0] = q[0] - 0.4 + 0.8 * r2;
    psi[1] = q[1] - 0.3 + 0.6 * r3; // elevacion cerca del tilt: el blanco queda adelante
}
//---------------------------------------------------------------------------
static void jacobianos_contra_diferencias_finitas(void)
{
    const double e = 1e-6;
    for (int i = 0; i < 100; ++i) {
        double q[2], psi[2], Hq[4], Hpsi[4];
        punto(i, q, psi);
        if (geo_az(q, psi) < 0.3)
            continue;
        geo_jacobianos(&G, q, psi, Hq, Hpsi);
        for (int j = 0; j < 4; ++j) {
            double qp[2] = {q[0], q[1]}, qm[2] = {q[0], q[1]}, pp[2] = {psi[0], psi[1]},
                   pm[2] = {psi[0], psi[1]}, sp[2], sm[2];
            if (j < 2) { qp[j] += e; qm[j] -= e; }
            else { pp[j - 2] += e; pm[j - 2] -= e; }
            geo_h(&G, qp, pp, sp);
            geo_h(&G, qm, pm, sm);
            for (int f = 0; f < 2; ++f) {
                const double num = (sp[f] - sm[f]) / (2 * e);
                const double an = j < 2 ? Hq[2 * f + j] : Hpsi[2 * f + j - 2];
                CHECK_CERCA(an, num, 1e-4 * (1 + fabs(num)));
            }
        }
    }
}
//---------------------------------------------------------------------------
// H_q coincide con la matriz de interaccion de rotacion pura del informe:
//   L_eff = [f_u ((1 + x^2) cos theta_t + y sin theta_t), f_u x y; f_v x (y cos theta_t - sin theta_t), f_v (1 + y^2)].
static void hq_es_L_eff(void)
{
    for (int i = 0; i < 50; ++i) {
        double q[2], psi[2], s[2], Hq[4], Hpsi[4];
        punto(i, q, psi);
        if (geo_az(q, psi) < 0.3)
            continue;
        geo_h(&G, q, psi, s);
        geo_jacobianos(&G, q, psi, Hq, Hpsi);
        const double x = (s[0] - G.cu) / G.fu, y = (s[1] - G.cv) / G.fv, ct = cos(q[1]), st = sin(q[1]);
        const double L[4] = {G.fu * ((1 + x * x) * ct + y * st), G.fu * x * y,
                             G.fv * x * (y * ct - st), G.fv * (1 + y * y)};
        for (int k = 0; k < 4; ++k)
            CHECK_CERCA(Hq[k], L[k], 1e-7 * (1 + fabs(L[k])));
    }
}
//---------------------------------------------------------------------------
// Prediccion de Singer: en dos tramos es lo mismo que en uno solo; el horizonte coincide con
// predecir cada nodo; y t <= t0 devuelve la estimacion.
static void prediccion_de_singer(void)
{
    BlancoSinger s;
    memset(&s, 0, sizeof(s));
    s.t0 = 1.0;
    s.tau_m = 0.7;
    s.sigma_m = 2.0;
    s.phi = 1.0;
    const double x0[6] = {0.1, -0.2, 0.3, 0.1, -0.5, 0.4};
    memcpy(s.xi, x0, sizeof(x0));
    for (int i = 0; i < 6; ++i)
        s.P[i * 6 + i] = 1e-3 * (i + 1);
    double xa[6], Pa[36], xb[6], Pb[36];
    blanco_singer_en(&s, 1.3, xa, Pa);
    BlancoSinger m = s;
    blanco_singer_en(&s, 1.1, m.xi, m.P);
    m.t0 = 1.1;
    blanco_singer_en(&m, 1.3, xb, Pb);
    for (int i = 0; i < 6; ++i)
        CHECK_CERCA(xa[i], xb[i], 1e-12);
    for (int i = 0; i < 36; ++i)
        CHECK_CERCA(Pa[i], Pb[i], 1e-12 * (1 + fabs(Pa[i])));
    // Contra la transicion de un eje: lambda en (0, 2, 4) y mu en (1, 3, 5).
    double F[9], Q[9];
    singer_FQ(0.3, s.tau_m, s.sigma_m, F, Q);
    for (int j = 0; j < 2; ++j)
        for (int a = 0; a < 3; ++a)
            CHECK_CERCA(xa[2 * a + j], F[3 * a] * x0[j] + F[3 * a + 1] * x0[2 + j] + F[3 * a + 2] * x0[4 + j], 1e-12);
    // Horizonte desde antes de la estimacion (t0 - 0.1, paso 0.05): nodo a nodo y P0 del nodo 0.
    double xh[5][6], P0[36];
    blanco_singer_predecir(&s, 0.9, 0.05, 5, xh, P0);
    for (int i = 0; i < 5; ++i) {
        blanco_singer_en(&s, 0.9 + i * 0.05, xa, NULL);
        for (int k = 0; k < 6; ++k)
            CHECK_CERCA(xh[i][k], xa[k], 1e-15);
    }
    CHECK(memcmp(P0, s.P, sizeof(P0)) == 0);
    blanco_singer_en(&s, 0.5, xa, Pa);
    for (int i = 0; i < 6; ++i)
        CHECK(xa[i] == x0[i]);
    CHECK(memcmp(Pa, s.P, sizeof(Pa)) == 0);
}
//---------------------------------------------------------------------------
// Convenciones de signo: un blanco a la izquierda de la mirada (lambda > theta_p) se ve a la
// izquierda de la imagen (u < u*); uno mas alto (mu > theta_t) se ve arriba (v < v*).
static void convenciones_de_signo(void)
{
    const double q[2] = {0.3, 0.1};
    double s[2];
    const double izq[2] = {0.4, 0.1}, arriba[2] = {0.3, 0.2}, centro[2] = {0.3, 0.1};
    geo_h(&G, q, izq, s);
    CHECK(s[0] < 320.0);
    geo_h(&G, q, arriba, s);
    CHECK(s[1] < 240.0);
    geo_h(&G, q, centro, s);
    CHECK_CERCA(s[0], 320.0, 1e-9);
    CHECK_CERCA(s[1], 240.0, 1e-9);
}
//---------------------------------------------------------------------------
// Mirada con rotacion pura: apuntar en la direccion del blanco (q = psi) lo deja en s*.
static void mirada_centra_el_blanco(void)
{
    for (int i = 0; i < 50; ++i) {
        double q[2], psi[2], s[2];
        punto(i, q, psi);
        geo_h(&G, psi, psi, s);
        CHECK_CERCA(s[0], G.cu, 1e-8);
        CHECK_CERCA(s[1], G.cv, 1e-8);
    }
}
//---------------------------------------------------------------------------
static void inversa_de_h(void)
{
    for (int i = 0; i < 100; ++i) {
        double q[2], psi[2], s[2], psi2[2];
        punto(i, q, psi);
        if (geo_az(q, psi) < 0.3)
            continue;
        geo_h(&G, q, psi, s);
        geo_inversa(&G, q, s, psi2);
        CHECK_CERCA(psi2[0], psi[0], 1e-9);
        CHECK_CERCA(psi2[1], psi[1], 1e-9);
    }
}
//---------------------------------------------------------------------------
// Rumbo r = s* + F_pi (a_x, a_y): la proyeccion sin la division por a_z que usa el MPC. Se
// anula donde h = s* (la mirada), y ahi su jacobiano es a_z veces el de h.
static void rumbo_coincide_con_h_en_la_mirada(void)
{
    for (int i = 0; i < 50; ++i) {
        double q[2], psi[2], r[2], Rq[4], Rpsi[4], Hq[4], Hpsi[4];
        punto(i, q, psi);
        geo_rumbo(&G, psi, psi, r);
        CHECK_CERCA(r[0], G.cu, 1e-9);
        CHECK_CERCA(r[1], G.cv, 1e-9);
        geo_rumbo_jac(&G, psi, psi, Rq, Rpsi);
        geo_jacobianos(&G, psi, psi, Hq, Hpsi);
        const double az = geo_az(psi, psi);
        for (int k = 0; k < 4; ++k) {
            CHECK_CERCA(Rq[k], az * Hq[k], 1e-6);
            CHECK_CERCA(Rpsi[k], az * Hpsi[k], 1e-6);
        }
    }
}
//---------------------------------------------------------------------------
// El rumbo es acotado (|r - s*| <= f) incluso con el blanco detras de la camara, y sus
// jacobianos coinciden con diferencias finitas.
static void rumbo_acotado_y_jacobianos(void)
{
    const double e = 1e-6;
    for (int i = 0; i < 100; ++i) {
        double q[2], psi[2], r[2], Rq[4], Rpsi[4];
        punto(i, q, psi);
        psi[0] += 3.0 * (i % 3); // tambien a 3 y 6 rad: al costado y detras
        geo_rumbo(&G, q, psi, r);
        CHECK(fabs(r[0] - G.cu) <= G.fu + 1e-9);
        CHECK(fabs(r[1] - G.cv) <= G.fv + 1e-9);
        geo_rumbo_jac(&G, q, psi, Rq, Rpsi);
        for (int j = 0; j < 4; ++j) {
            double qp[2] = {q[0], q[1]}, qm[2] = {q[0], q[1]}, pp[2] = {psi[0], psi[1]},
                   pm[2] = {psi[0], psi[1]}, sp[2], sm[2];
            if (j < 2) { qp[j] += e; qm[j] -= e; }
            else { pp[j - 2] += e; pm[j - 2] -= e; }
            geo_rumbo(&G, qp, pp, sp);
            geo_rumbo(&G, qm, pm, sm);
            for (int f = 0; f < 2; ++f) {
                const double d = (sp[f] - sm[f]) / (2 * e);
                const double a = j < 2 ? Rq[2 * f + j] : Rpsi[2 * f + j - 2];
                CHECK_CERCA(a, d, 1e-4 * (1.0 + fabs(d)));
            }
        }
    }
}
//---------------------------------------------------------------------------
int main(void)
{
    PRUEBA(jacobianos_contra_diferencias_finitas);
    PRUEBA(hq_es_L_eff);
    PRUEBA(prediccion_de_singer);
    PRUEBA(convenciones_de_signo);
    PRUEBA(mirada_centra_el_blanco);
    PRUEBA(inversa_de_h);
    PRUEBA(rumbo_coincide_con_h_en_la_mirada);
    PRUEBA(rumbo_acotado_y_jacobianos);
    FIN_PRUEBAS();
}
