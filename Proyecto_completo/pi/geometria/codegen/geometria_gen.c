// GENERADO por codegen/geometria.py (sympy). No editar a mano: cambiar el script
// y volver a correrlo. Notacion y ecuaciones: informe_control.tex, "Modelo propuesto".
#include "geometria.h"

#include <math.h>

//---------------------------------------------------------------------------
void geo_h(const Geometria *g, const double q[2], const double psi[2], double s[2])
{
    const double t0 = cos(psi[1]);
    const double t1 = psi[0] - q[0];
    const double t2 = sin(psi[1]);
    const double t3 = sin(q[1]);
    const double t4 = cos(q[1]);
    const double t5 = cos(t1);
    const double t6 = 1.0/(t0*t4*t5 + t2*t3);
    s[0] = g->cu - g->fu*t0*t6*sin(t1);
    s[1] = g->cv + g->fv*t6*(t0*t3*t5 - t2*t4);
}
//---------------------------------------------------------------------------
void geo_jacobianos(const Geometria *g, const double q[2], const double psi[2], double Hq[4], double Hpsi[4])
{
    const double t0 = cos(psi[1]);
    const double t1 = psi[0] - q[0];
    const double t2 = cos(t1);
    const double t3 = sin(psi[1]);
    const double t4 = sin(q[1]);
    const double t5 = t3*t4;
    const double t6 = cos(q[1]);
    const double t7 = t0*t6;
    const double t8 = t2*t7 + t5;
    const double t9 = 1.0/t8;
    const double t10 = g->fu*t9;
    const double t11 = sin(t1);
    const double t12 = pow(t8, -2);
    const double t13 = g->fu*t12;
    const double t14 = pow(t0, 2)*pow(t11, 2)*t13*t6 + t0*t10*t2;
    const double t15 = t3*t6;
    const double t16 = t0*t2*t4 - t15;
    const double t17 = t0*t11*t13;
    const double t18 = t0*t4;
    const double t19 = g->fv*t9;
    const double t20 = g->fv*t12;
    const double t21 = t16*t20;
    const double t22 = t11*t18*t19 - t11*t21*t7;
    const double t23 = t15*t2 - t18;
    Hq[0] = t14;
    Hq[1] = -t16*t17;
    Hq[2] = t22;
    Hq[3] = g->fv + pow(t16, 2)*t20;
    Hpsi[0] = -t14;
    Hpsi[1] = t10*t11*t3 - t17*t23;
    Hpsi[2] = -t22;
    Hpsi[3] = t19*(-t2*t5 - t7) + t21*t23;
}
//---------------------------------------------------------------------------
double geo_az(const double q[2], const double psi[2])
{
    return sin(psi[1])*sin(q[1]) + cos(psi[1])*cos(q[1])*cos(psi[0] - q[0]);
}
//---------------------------------------------------------------------------
void geo_rumbo(const Geometria *g, const double q[2], const double psi[2], double r[2])
{
    const double t0 = cos(psi[1]);
    const double t1 = psi[0] - q[0];
    r[0] = g->cu - g->fu*t0*sin(t1);
    r[1] = g->cv + g->fv*(t0*sin(q[1])*cos(t1) - sin(psi[1])*cos(q[1]));
}
//---------------------------------------------------------------------------
void geo_rumbo_jac(const Geometria *g, const double q[2], const double psi[2], double Rq[4], double Rpsi[4])
{
    const double t0 = cos(psi[1]);
    const double t1 = psi[0] - q[0];
    const double t2 = cos(t1);
    const double t3 = g->fu*t0*t2;
    const double t4 = sin(q[1]);
    const double t5 = sin(t1);
    const double t6 = g->fv*t0*t4*t5;
    const double t7 = sin(psi[1]);
    const double t8 = t4*t7;
    const double t9 = t0*cos(q[1]);
    Rq[0] = t3;
    Rq[1] = 0;
    Rq[2] = t6;
    Rq[3] = g->fv*(t2*t9 + t8);
    Rpsi[0] = -t3;
    Rpsi[1] = g->fu*t5*t7;
    Rpsi[2] = -t6;
    Rpsi[3] = g->fv*(-t2*t8 - t9);
}
