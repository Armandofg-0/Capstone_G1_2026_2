// geometria.h: geometría de cámara y torreta (informe_control.tex, "Modelo propuesto").

// Ideas clave: el blanco se describe desde p0 (la intersección de los ejes) con su azimut lambda y su
// elevación mu, psi = [lambda; mu]. La pose de la torreta es q = [theta_p; theta_t] (pan, tilt).
// La cámara está montada sobre p0, así que el giro es una rotación pura: la distancia al blanco
// no entra en la proyección y la torreta lo centra apuntando en su dirección (q* = psi).
//
// Las funciones geo_* salvo geo_inversa están en geometria_gen.c, GENERADO por
// codegen/geometria.py (sympy), que además verifica las fórmulas contra el informe.
#ifndef GEOMETRIA_H
#define GEOMETRIA_H

#ifdef __cplusplus
extern "C" {
#endif

// ==========================================================================================
// Tipos:
// -------------------------------------------------------------
// Parámetros intrínsecos de la cámara:
typedef struct {
    double fu, fv; // focales (px)
    double cu, cv; // punto principal = s*, el centro al que se quiere llevar el blanco (px)
} Geometria;
// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Proyección: píxel s = h(q, psi) donde se ve el blanco de dirección psi desde la pose q (px).
void geo_h(const Geometria *g, const double q[2], const double psi[2], double s[2]);
// -------------------------------------------------------------
// Cómo se mueve el píxel al cambiar la pose y la dirección del blanco:
// H_q = dh/dq y H_psi = dh/dpsi (2x2, por filas).
void geo_jacobianos(const Geometria *g, const double q[2], const double psi[2], double Hq[4], double Hpsi[4]);
// -------------------------------------------------------------
// a_z: tercera componente de a = R^T(q) u(psi), la dirección del blanco en el marco de la cámara.
// El blanco está delante de la cámara si a_z > 0.
double geo_az(const double q[2], const double psi[2]);
// -------------------------------------------------------------
// Rumbo r = s* + F_pi (a_x, a_y) (px): la proyección sin la división por a_z. Vale s*
// exactamente donde h = s*, coincide con h cerca del centro y es acotado lejos de él (sin la
// singularidad a_z -> 0). El MPC ya no lo usa en el costo (usa el error angular q - psi); queda
// para dibujar el horizonte (mpc_horizonte_rumbo). Jacobianos como geo_jacobianos.
void geo_rumbo(const Geometria *g, const double q[2], const double psi[2], double r[2]);
void geo_rumbo_jac(const Geometria *g, const double q[2], const double psi[2], double Rq[4], double Rpsi[4]);
// -------------------------------------------------------------
// Inversa de h: dirección psi del blanco que se ve en el píxel s desde la pose q (sirve para
// arrancar el filtro con la primera detección). Siempre tiene solución: el rayo del píxel apunta
// hacia delante.
void geo_inversa(const Geometria *g, const double q[2], const double s[2], double psi[2]);

#ifdef __cplusplus
}
#endif

#endif /* GEOMETRIA_H */
