# mpc.py: genera el solver de acados del MPC en esta misma carpeta (pi/3_control/codegen), junto a este script.
# Se corre a mano, una vez, y cada vez que cambie el periodo, el horizonte o el problema; despues
# la compilacion (CMakeLists.txt) solo usa el C generado, sin Python.

# Ideas clave:
# Uso (con el venv de acados):
#     ACADOS_SOURCE_DIR=<acados> <acados>/venv/Scripts/python -I pi/3_control/codegen/mpc.py [T_s N escala_costo]
# Por defecto: T_s = 1/50 s (50 fps), N = 10 nodos (0,2 s), escala_costo = 1e-4.
import os
import sys

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver

# ==========================================================================================
# Parametros:
# -------------------------------------------------------------
# Periodo (s), horizonte (nodos) y escala del costo: los fija la linea de comandos (ver Uso).
TS = N = ESCALA_COSTO = None
TS_DEF, N_DEF, ESCALA_DEF = 1.0 / 50.0, 10, 1e-4 # valores por defecto (ver docs/DISENO.md, "Calibración a 50 fps")
QP_ITER_MAX = 50 # tope de iteraciones del QP con que se crea el solver (ver ocp)
# Nombre del solver: acados genera acados_solver_MPC.{c,h}, con funciones MPC_acados_* y el tipo
# MPC_solver_capsule. Debe coincidir con los nombres que usa pi/3_control/mpc.c.
NOMBRE = "MPC"


# ==========================================================================================
# Funciones:
# -------------------------------------------------------------
# Modelo de CasADi para el MPC: doble integrador discreto exacto de los dos ejes.
# El costo es lineal (LINEAR_LS, ver ocp), asi que el modelo no lleva parametros: la prediccion
# del blanco entra solo como referencia (yref), que mpc.c fija en cada ciclo.
def modelo():
    # Definicion de las variables simbolicas de CasADi:
    q = ca.SX.sym("q", 2) # posicion ejes pan, tilt
    qd = ca.SX.sym("qd", 2) # velocidad angular de los ejes (pan, tilt)
    u = ca.SX.sym("u", 2) # aceleracion angular de los ejes (acción de control)
    x = ca.vertcat(q, qd) # vector de estados

    # Construcción del modelo de acados:
    modelo = AcadosModel()
    modelo.name = NOMBRE
    modelo.x = x # vector de estados
    modelo.u = u # vector de entradas (aceleraciones a ejecutar)

    # dinámica del sistema (doble integrador discreto exacto).
    modelo.disc_dyn_expr = ca.vertcat(q + TS * qd + 0.5 * TS**2 * u, qd + TS * u)
    return modelo
# -------------------------------------------------------------
# Optimal Control Problem (OCP) de acados: horizonte, costo, restricciones y opciones del solver.
def ocp(salida):
    # Construccion del OCP a partir del modelo:
    o = AcadosOcp()
    o.model = modelo() # modelo de CasADi (doble integrador) que armamos antes.
    o.name = NOMBRE
    o.solver_options.N_horizon = N # cantidad de nodos del horizonte
    o.solver_options.tf = N * TS # duracion del horizonte (s)

    # Costo de minimos cuadrados lineales: ||y - y_ref||^2_W con y = Vx x + Vu u.
    # Etapas 0 a N-1: y = [q; u]. El error q - q* aproxima el error de imagen (la mirada que centra
    # al blanco es q* = psi) y u - u* es la correccion respecto del feedforward.
    # Etapa terminal: y = [q; q_dot], con el peso P de Riccati.
    ny, ny_e = 4, 4
    o.cost.cost_type = "LINEAR_LS" # etapas 0 a N-1
    o.cost.cost_type_e = "LINEAR_LS" # etapa terminal N
    o.cost.Vx = np.zeros((ny, 4))
    o.cost.Vx[0, 0] = o.cost.Vx[1, 1] = 1.0 # q
    o.cost.Vu = np.zeros((ny, 2))
    o.cost.Vu[2, 0] = o.cost.Vu[3, 1] = 1.0 # u
    o.cost.Vx_e = np.eye(ny_e) # [q; q_dot]

    # pesos y referencias: mpc.c los reemplaza en cada ciclo (W_s, W_u y P de Riccati)
    o.cost.W = np.eye(ny) #  Peso de las etapas 0 a N-1
    o.cost.W_e = np.eye(ny_e) #  Peso de la etapa terminal
    o.cost.yref = np.zeros(ny) # referencia de las etapas 0 a N-1
    o.cost.yref_e = np.zeros(ny_e) # referencia terminal

    # Restricciones:
    c = o.constraints
    c.x0 = np.zeros(4) # estado inicial (se fija en cada ciclo con la medicion)

    # Cotas de estado (etapas 1 a N): posicion (pan, tilt) y velocidad de ambos ejes. mpc.c pone
    # los valores de MpcConfig.
    c.idxbx = np.array([0, 1, 2, 3]) # indices de las variables de estado acotadas
    c.lbx = np.array([-2.6, -1.2, -2.0, -2.0]) # límite inferior
    c.ubx = np.array([2.6, 1.2, 2.0, 2.0]) # límite superior
    # Las mismas cotas en la etapa terminal.
    c.idxbx_e = np.array([0, 1, 2, 3])
    c.lbx_e = c.lbx.copy()
    c.ubx_e = c.ubx.copy()

    # Cotas BLANDAS: las cuatro cotas de estado llevan una holgura s >= 0 que se paga en el costo
    # con z s + Z s^2 / 2 (L1 + L2). Con z grande la penalizacion es exacta: si el QP con cotas
    # duras es factible, la solucion es la misma (s = 0); si no (eje fuera del recorrido, sobre
    # q_dot_max o sin distancia para frenar), el QP sigue siendo factible y viola las cotas lo
    # menos posible, en vez de fallar. Con cotas duras, un QP infactible no frenaba al eje y una
    # secuencia de ellos dejo a HPIPM en un bucle sin fin (2026-12-02). La cota de u sigue dura:
    # es lo que el motor puede dar. La etapa 0 no lleva holgura: ahi el estado es la medicion.
    # Los pesos de aqui son provisorios: mpc.c pone los de MpcConfig (W_cota, W_cota2).
    c.idxsbx = np.array([0, 1, 2, 3])
    c.idxsbx_e = np.array([0, 1, 2, 3])
    o.cost.zl = o.cost.zu = 1e6 * np.ones(4) # L1, etapas 1 a N-1
    o.cost.Zl = o.cost.Zu = 1e4 * np.ones(4) # L2
    o.cost.zl_e = o.cost.zu_e = 1e6 * np.ones(4) # etapa terminal
    o.cost.Zl_e = o.cost.Zu_e = 1e4 * np.ones(4)

    # cotas duras de entrada: |u| <= u_max en ambos ejes (rad/s^2).
    c.idxbu = np.array([0, 1])
    c.lbu = -100.0 * np.ones(2) # luego se reemplazan por los valores de u_max de cada eje (en mpc.c)
    c.ubu = 100.0 * np.ones(2)

    # Opciones del solver:
    s = o.solver_options
    s.integrator_type = "DISCRETE" # la dinamica ya viene discretizada (disc_dyn_expr)
    s.nlp_solver_type = "SQP_RTI" # una iteracion por ciclo: con costo y dinamica lineales es la solucion exacta
    s.qp_solver = "PARTIAL_CONDENSING_HPIPM" # QP con condensacion parcial resuelto por HPIPM
    s.hessian_approx = "GAUSS_NEWTON" # con costo lineal, el Hessiano es exacto y constante
    
    # Tope de iteraciones del QP. HPIPM dimensiona su memoria con este valor al crear el solver: si
    # despues se sube en ejecucion y un QP pasa de este numero de iteraciones, escribe fuera de esa
    # memoria y el programa se cae. Por eso se exporta a mpc_codegen.h y mpc.c no deja pasarlo.
    s.qp_solver_iter_max = QP_ITER_MAX

    # Escala del costo: el mismo factor para todas las etapas (0 a N), por dos razones.
    #
    # 1) Que el costo sea una suma simple, como en el informe. Por defecto, acados multiplica el
    #    costo de cada etapa por T_s, pero el terminal no. Como P se calcula con los costos de
    #    etapa sin multiplicar, el terminal quedaria pesando 1/T_s = 30 veces mas de lo debido.
    #    Al fijar aqui el mismo factor para todas las etapas, se anula ese comportamiento.
    #
    # 2) Que los numeros le queden comodos a HPIPM, porque multiplicar todo el costo por una constante
    #    no cambia la solucion optima, pero si el tamano de los numeros que ve el solver. Se eligio
    #    1e-4 por la penalizacion de la FOV (1e4), que ya no existe: conviene revisar el valor.
    s.cost_scaling = ESCALA_COSTO * np.ones(N + 1)

    # Donde se escribe el codigo C generado y el json con la definicion del OCP:
    o.code_gen_options.code_export_directory = salida
    o.code_gen_options.json_file = os.path.join(salida, NOMBRE + ".json")
    return o


# ==========================================================================================
# Main:
# Genera el codigo C del solver en <salida>:
if __name__ == "__main__":
    salida = os.path.dirname(os.path.abspath(__file__)) # pi/3_control/codegen
    args = sys.argv[1:]
    TS = float(args[0]) if len(args) > 0 else TS_DEF
    N = int(args[1]) if len(args) > 1 else N_DEF
    ESCALA_COSTO = float(args[2]) if len(args) > 2 else ESCALA_DEF
    AcadosOcpSolver.generate(ocp(salida))
    # Constantes que pi/3_control/mpc.h necesita en tiempo de compilacion (periodo y horizonte con que se
    # genero el solver). Se escribe junto al codigo generado.
    with open(os.path.join(salida, "mpc_codegen.h"), "w") as f:
        f.write("// Generado por pi/3_control/codegen/mpc.py: no editar.\n")
        f.write("#ifndef MPC_CODEGEN_H\n#define MPC_CODEGEN_H\n")
        f.write("#define MPC_GEN_TS %r\n" % TS)
        f.write("#define MPC_GEN_N %d\n" % N)
        f.write("#define MPC_GEN_QP_ITER_MAX %d\n" % QP_ITER_MAX)
        f.write("#endif\n")
