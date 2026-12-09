# mpc.py: genera el solver de acados del MPC en esta carpeta (pi/3_control/codegen).
#
# Se corre a mano cada vez que cambie el periodo, el horizonte o el problema; después la compilación
# (CMakeLists.txt) solo usa el C generado, sin Python.
#
# Flujo:
#   1. modelo(): doble integrador discreto de los dos ejes (CasADi).
#   2. ocp(): problema de control óptimo: costo, cotas y opciones del solver. Los pesos y las cotas
#      de aquí son provisorios: mpc.c pone los de MpcConfig.
#   3. main: genera el C del solver y mpc_codegen.h (Ts, N y tope de iteraciones para mpc.h).
#
# Uso (con el venv de acados):
#     ACADOS_SOURCE_DIR=<acados> <acados>/venv/Scripts/python -I pi/3_control/codegen/mpc.py [T_s N escala_costo]
# Por defecto: T_s = 1/50 s (50 fps), N = 10 nodos (0,2 s), escala_costo = 1e-4.
import os
import sys

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver

# ==========================================================================================
# Parámetros:
# -------------------------------------------------------------
TS = N = ESCALA_COSTO = None  # periodo (s), horizonte (nodos) y escala del costo: los fija main
TS_DEF, N_DEF, ESCALA_DEF = 1.0 / 50.0, 10, 1e-4  # por defecto (calibrados a 50 fps)
QP_ITER_MAX = 50  # tope de iteraciones del QP con que se crea el solver (ver ocp)
# Nombre del solver: acados genera acados_solver_MPC.{c,h} (funciones MPC_acados_*, tipo
# MPC_solver_capsule). Debe coincidir con lo que usa pi/3_control/mpc.c.
NOMBRE = "MPC"


# ==========================================================================================
# Funciones:
# -------------------------------------------------------------
# Modelo: doble integrador discreto exacto de los dos ejes. No lleva parámetros: la predicción
# del blanco entra solo como referencia (yref), que mpc.c fija en cada ciclo.
def modelo():
    q = ca.SX.sym("q", 2)    # posición de los ejes (pan, tilt)
    qd = ca.SX.sym("qd", 2)  # velocidad
    u = ca.SX.sym("u", 2)    # aceleración (entrada)

    m = AcadosModel()
    m.name = NOMBRE
    m.x = ca.vertcat(q, qd)
    m.u = u
    m.disc_dyn_expr = ca.vertcat(q + TS * qd + 0.5 * TS**2 * u, qd + TS * u)  # x_{k+1}
    return m
# -------------------------------------------------------------
# Problema de control óptimo (OCP): horizonte, costo, restricciones y opciones del solver.
def ocp(salida):
    problema = AcadosOcp()
    problema.model = modelo()
    problema.name = NOMBRE
    problema.solver_options.N_horizon = N
    problema.solver_options.tf = N * TS  # duración del horizonte (s)

    # 1. Costo de mínimos cuadrados lineales ||y - y_ref||^2_W, con y = Vx x + Vu u:
    #    - etapas 0..N-1: y = [q; u] (error angular, que aproxima el de imagen, y corrección de u);
    #    - etapa terminal: y = [q; q_dot], con el peso P de Riccati.
    costo = problema.cost
    ny, ny_e = 4, 4
    costo.cost_type = costo.cost_type_e = "LINEAR_LS"
    costo.Vx = np.zeros((ny, 4))
    costo.Vx[0, 0] = costo.Vx[1, 1] = 1.0  # q
    costo.Vu = np.zeros((ny, 2))
    costo.Vu[2, 0] = costo.Vu[3, 1] = 1.0  # u
    costo.Vx_e = np.eye(ny_e)              # [q; q_dot]
    costo.W, costo.W_e = np.eye(ny), np.eye(ny_e)              # mpc.c los reemplaza
    costo.yref, costo.yref_e = np.zeros(ny), np.zeros(ny_e)    # mpc.c las fija en cada ciclo

    # 2. Restricciones:
    restr = problema.constraints
    restr.x0 = np.zeros(4)  # estado inicial (mpc.c lo fija con la medición)
    # Cotas de estado [q_pan, q_tilt, qd_pan, qd_tilt] en las etapas 1..N:
    restr.idxbx = restr.idxbx_e = np.array([0, 1, 2, 3])
    restr.lbx = np.array([-2.6, -1.2, -2.0, -2.0])
    restr.ubx = np.array([2.6, 1.2, 2.0, 2.0])
    restr.lbx_e, restr.ubx_e = restr.lbx.copy(), restr.ubx.copy()
    # Cotas de estado BLANDAS: cada una lleva una holgura s >= 0 con costo z s + Z s^2 / 2 (L1 + L2).
    # Con z grande la penalización es exacta: si las cotas se pueden cumplir, s = 0; si no, el QP
    # sigue siendo factible y las viola lo menos posible (con cotas duras, HPIPM llegó a no terminar).
    restr.idxsbx = restr.idxsbx_e = np.array([0, 1, 2, 3])
    costo.zl = costo.zu = costo.zl_e = costo.zu_e = 1e6 * np.ones(4)  # L1
    costo.Zl = costo.Zu = costo.Zl_e = costo.Zu_e = 1e4 * np.ones(4)  # L2
    # Cota dura de entrada |u| <= u_max (lo que el motor puede dar):
    restr.idxbu = np.array([0, 1])
    restr.lbu, restr.ubu = -100.0 * np.ones(2), 100.0 * np.ones(2)

    # 3. Opciones del solver:
    opciones = problema.solver_options
    opciones.integrator_type = "DISCRETE"               # la dinámica ya viene discretizada
    opciones.nlp_solver_type = "SQP_RTI"                # una iteración: con costo y dinámica lineales es exacta
    opciones.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    opciones.hessian_approx = "GAUSS_NEWTON"            # con costo lineal, el Hessiano es exacto
    # HPIPM dimensiona su memoria con este tope: pasarlo en ejecución escribiría fuera de ella. Por
    # eso se exporta a mpc_codegen.h y mpc.c no deja pasarlo.
    opciones.qp_solver_iter_max = QP_ITER_MAX
    # Escala del costo, la misma en todas las etapas (0..N):
    #   - acados multiplica por T_s el costo de etapa pero no el terminal; P se calcula sin ese factor,
    #     así que el terminal pesaría 1/T_s veces de más;
    #   - deja los números en un rango cómodo para HPIPM (no cambia la solución). 1e-4 se eligió por
    #     una penalización de 1e4 que ya no existe: conviene revisarlo.
    opciones.cost_scaling = ESCALA_COSTO * np.ones(N + 1)

    # 4. Dónde se escriben el C generado y el json del OCP:
    problema.code_gen_options.code_export_directory = salida
    problema.code_gen_options.json_file = os.path.join(salida, NOMBRE + ".json")
    return problema


# ==========================================================================================
# Main: genera el solver y mpc_codegen.h en esta carpeta.
if __name__ == "__main__":
    salida = os.path.dirname(os.path.abspath(__file__))  # pi/3_control/codegen
    args = sys.argv[1:]
    TS = float(args[0]) if len(args) > 0 else TS_DEF
    N = int(args[1]) if len(args) > 1 else N_DEF
    ESCALA_COSTO = float(args[2]) if len(args) > 2 else ESCALA_DEF
    AcadosOcpSolver.generate(ocp(salida))
    # Constantes que mpc.h necesita al compilar (con qué se generó el solver):
    with open(os.path.join(salida, "mpc_codegen.h"), "w") as f:
        f.write("// Generado por pi/3_control/codegen/mpc.py: no editar.\n")
        f.write("#ifndef MPC_CODEGEN_H\n#define MPC_CODEGEN_H\n")
        f.write("#define MPC_GEN_TS %r\n" % TS)
        f.write("#define MPC_GEN_N %d\n" % N)
        f.write("#define MPC_GEN_QP_ITER_MAX %d\n" % QP_ITER_MAX)
        f.write("#endif\n")
