# geometria.py: geometria de la camara y la torreta: se deriva con sympy, se verifica contra el informe
# (seccion "Modelo propuesto") y se exporta a C en geometria_gen.c, en esta misma carpeta (pi/3_control/codegen).

# Ideas clave: la camara esta montada sobre la interseccion de los ejes de pan y tilt (p0), asi que el centro
# optico coincide con p0 y el giro es una rotacion pura: la distancia al blanco no entra en la
# proyeccion y el mapa de mirada es la identidad, q* = g(psi) = psi.
# Uso: python -I codegen/geometria.py
import os
import random
import sympy as sp  # matematica simbolica

# ==========================================================================================
# Derivacion simbolica:
# -------------------------------------------------------------
# Variables: angulos de la torreta (tp, tt) y rumbo del blanco (lam, mu).
tp, tt, lam, mu = sp.symbols("theta_p theta_t lambda_ mu", real=True)
# Parametros: intrinsecos (fu, fv, cu, cv).
fu, fv, cu, cv = sp.symbols("fu fv cu cv", real=True)

# -------------------------------------------------------------
# Rotacion en torno al eje x.
def Rx(a):
    return sp.Matrix([[1, 0, 0], [0, sp.cos(a), -sp.sin(a)], [0, sp.sin(a), sp.cos(a)]])


# Rotacion en torno al eje z.
def Rz(a):
    return sp.Matrix([[sp.cos(a), -sp.sin(a), 0], [sp.sin(a), sp.cos(a), 0], [0, 0, 1]])


Rc = sp.Matrix([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])  # ejes de la camara respecto de la base
R = Rz(tp) * Rc * Rx(tt)  # lleva vectores del marco camara al marco mundo
u = sp.Matrix([sp.cos(mu) * sp.cos(lam), sp.cos(mu) * sp.sin(lam), sp.sin(mu)])  # direccion al blanco
a = sp.simplify(R.T * u)  # la misma direccion en el marco camara
ax, ay, az = a
delta = lam - tp
# -------------------------------------------------------------
# Verificacion: a debe coincidir con la ecuacion del informe.
a_informe = sp.Matrix([
    -sp.cos(mu) * sp.sin(delta),
    sp.sin(tt) * sp.cos(mu) * sp.cos(delta) - sp.cos(tt) * sp.sin(mu),
    sp.sin(tt) * sp.sin(mu) + sp.cos(tt) * sp.cos(mu) * sp.cos(delta),
])
assert sp.simplify(sp.expand_trig(a - a_informe)) == sp.zeros(3, 1), "a no coincide con el informe"
# -------------------------------------------------------------
# Proyeccion del blanco en la imagen, h(q, psi), y sus jacobianos.
h = sp.Matrix([cu + fu * ax / az, cv + fv * ay / az])
q = sp.Matrix([tp, tt])
psi = sp.Matrix([lam, mu])
Hq = h.jacobian(q)
Hpsi = h.jacobian(psi)
assert sp.simplify(Hq[:, 0] + Hpsi[:, 0]) == sp.zeros(2, 1), "dh/dtp debe ser -dh/dlam"
# -------------------------------------------------------------
# Verificacion: Hq debe ser la L_eff(s, tt) de rotacion pura del modelo anterior.
x = ax / az
y = ay / az
L_eff = sp.Matrix([
    [fu * ((1 + x**2) * sp.cos(tt) + y * sp.sin(tt)), fu * x * y],
    [fv * x * (y * sp.cos(tt) - sp.sin(tt)), fv * (1 + y**2)],
])


def planos(m):
    # Elementos de lo que devuelve lambdify como lista de escalares (con o sin numpy).
    return [e for fila in (m.tolist() if hasattr(m, "tolist") else m) for e in (fila if isinstance(fila, list) else [fila])]


# Se compara numericamente en 200 puntos al azar (simplificar Hq - L_eff es muy lento).
dif = sp.lambdify((tp, tt, lam, mu, fu, fv), Hq - L_eff)
random.seed(1)
for _ in range(200):
    v = (random.uniform(-2, 2), random.uniform(-1, 1), 0, random.uniform(-0.8, 0.8), 500.0, 480.0)
    v = (v[0], v[1], v[0] + random.uniform(-0.4, 0.4)) + v[3:]
    assert max(abs(float(e)) for e in planos(dif(*v))) < 1e-6, "Hq no coincide con L_eff"
# -------------------------------------------------------------
# Mapa de mirada: con rotacion pura, la torreta centra al blanco apuntando en su direccion.
h_en_g = sp.lambdify((lam, mu, fu, fv, cu, cv), h.subs({tp: lam, tt: mu}))
for _ in range(200):
    v = (random.uniform(-3, 3), random.uniform(-1.2, 1.2), 500.0, 480.0, 320.0, 240.0)
    s = planos(h_en_g(*v))
    assert abs(float(s[0]) - 320.0) < 1e-8 and abs(float(s[1]) - 240.0) < 1e-8, "h(psi, psi) no es s*"
# -------------------------------------------------------------
# Rumbo del MPC: h sin dividir por az. Vale s* donde h = s*, es acotado lejos del centro
# (sin la singularidad de az = 0) y su componente horizontal no depende del tilt.
rb = sp.Matrix([cu + fu * ax, cv + fv * ay])
Rq = rb.jacobian(q)
Rpsi = rb.jacobian(psi)
en_g = sp.lambdify((lam, mu, fu, fv, cu, cv),
                   [rb.subs({tp: lam, tt: mu}), (Rq - az * Hq).subs({tp: lam, tt: mu}),
                    (Rpsi - az * Hpsi).subs({tp: lam, tt: mu})])
for _ in range(200):
    v = (random.uniform(-3, 3), random.uniform(-1.2, 1.2), 500.0, 480.0, 320.0, 240.0)
    r0, d1, d2 = en_g(*v)
    r0 = planos(r0)
    assert abs(float(r0[0]) - 320.0) < 1e-8 and abs(float(r0[1]) - 240.0) < 1e-8, "r(psi, psi) no es s*"
    assert max(abs(float(e)) for e in planos(d1) + planos(d2)) < 1e-8, "dr no es az*dh en la mirada"


# ==========================================================================================
# Exportacion a C:
# -------------------------------------------------------------
# Nombre en C de cada simbolo.
NOMBRES = {tp: "q[0]", tt: "q[1]", lam: "psi[0]", mu: "psi[1]",
           fu: "g->fu", fv: "g->fv", cu: "g->cu", cv: "g->cv"}


# -------------------------------------------------------------
def cuerpo(salidas):
    # Cuerpo de una funcion C, con subexpresiones comunes. salidas: lista de (lhs, expr).
    reps, red = sp.cse([e for _, e in salidas], symbols=sp.numbered_symbols("t"))
    lineas = []
    subs = {s: sp.Symbol(n) for s, n in NOMBRES.items()}
    for sim, e in reps:
        lineas.append(f"    const double {sim} = {sp.ccode(e.xreplace(subs))};")
    for (lhs, _), e in zip(salidas, red):
        lineas.append(f"    {lhs} = {sp.ccode(e.xreplace(subs))};")
    return "\n".join(lineas)


# -------------------------------------------------------------
def matriz(nombre, M):
    # Asignaciones nombre[i] = M[fila, columna], por filas.
    return [(f"{nombre}[{i * M.cols + j}]", M[i, j]) for i in range(M.rows) for j in range(M.cols)]


# -------------------------------------------------------------
# Firma de cada funcion C y lo que calcula (None: caso especial en generar).
FUNCIONES = [
    ("void geo_h(const Geometria *g, const double q[2], const double psi[2], double s[2])",
     matriz("s", h)),
    ("void geo_jacobianos(const Geometria *g, const double q[2], const double psi[2], double Hq[4], double Hpsi[4])",
     matriz("Hq", Hq) + matriz("Hpsi", Hpsi)),
    ("double geo_az(const double q[2], const double psi[2])", None),
    ("void geo_rumbo(const Geometria *g, const double q[2], const double psi[2], double r[2])",
     matriz("r", rb)),
    ("void geo_rumbo_jac(const Geometria *g, const double q[2], const double psi[2], double Rq[4], double Rpsi[4])",
     matriz("Rq", Rq) + matriz("Rpsi", Rpsi)),
]


# -------------------------------------------------------------
def generar():
    # Texto completo de geometria_gen.c.
    partes = ["// GENERADO por codegen/geometria.py (sympy). No editar a mano: cambiar el script\n"
              "// y volver a correrlo. Notacion y ecuaciones: informe_control.tex, \"Modelo propuesto\".\n"
              "#include \"geometria.h\"\n\n#include <math.h>\n"]
    for firma, salidas in FUNCIONES:
        partes.append("//" + "-" * 75)
        if firma.startswith("double geo_az"):
            subs = {s: sp.Symbol(n) for s, n in NOMBRES.items()}
            partes.append(firma + "\n{\n    return " + sp.ccode(az.xreplace(subs)) + ";\n}")
        else:
            partes.append(firma + "\n{\n" + cuerpo(salidas) + "\n}")
    return "\n".join(partes) + "\n"


# ==========================================================================================
# Main:
# Escribe geometria_gen.c junto a este script.
if __name__ == "__main__":
    ruta = os.path.join(os.path.dirname(os.path.abspath(__file__)), "geometria_gen.c")
    with open(ruta, "w", encoding="utf-8", newline="\n") as f:
        f.write(generar())
    print("geometria_gen.c generado:", ruta)
