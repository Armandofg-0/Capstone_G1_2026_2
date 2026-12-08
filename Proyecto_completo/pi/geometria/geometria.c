// geometria.c: inversa de la proyección h (ver geometria.h). El resto de las geo_* está en
// codegen/geometria_gen.c (generado).

// Ideas clave: el rayo del píxel en el marco de la cámara es d = [x; y; 1], con x, y las coordenadas
// normalizadas. Con rotación pura, la dirección del blanco en ese marco es a = d/|d|; después
// u = R(q) a, con R(q) = R_z(theta_p) R_c R_x(theta_t), y psi sale de las esféricas.
#include "geometria.h"

#include <math.h>

// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Dado un píxel s y la pose q, calcula la dirección psi del blanco vista desde la base. Sirve
// para arrancar un estimador con la primera detección.
void geo_inversa(const Geometria *g, const double q[2], const double s[2], double psi[2])
{
    // Coordenadas normalizadas del píxel (a distancia focal 1):
    const double x = (s[0] - g->cu) / g->fu, y = (s[1] - g->cv) / g->fv;
    // Dirección del rayo en el marco de la cámara, normalizada a largo 1:
    const double k = 1.0 / sqrt(1.0 + x * x + y * y);
    const double a[3] = {k * x, k * y, k};
    // Rotación de la cámara a la base, R(q) = R_z(theta_p) R_c R_x(theta_t) (por filas):
    const double cp = cos(q[0]), sp = sin(q[0]), ct = cos(q[1]), st = sin(q[1]);
    const double R[9] = {sp, cp * st, cp * ct,
                         -cp, sp * st, sp * ct,
                         0.0, -ct, st};
    // Dirección del blanco en el marco de la base: u = R a.
    double u[3];
    for (int i = 0; i < 3; ++i)
        u[i] = R[3 * i] * a[0] + R[3 * i + 1] * a[1] + R[3 * i + 2] * a[2];
    // Esféricas: azimut a partir de la proyección horizontal y elevación a partir de la altura.
    psi[0] = atan2(u[1], u[0]);
    psi[1] = asin(u[2] > 1.0 ? 1.0 : (u[2] < -1.0 ? -1.0 : u[2])); // recorte por redondeo
}
