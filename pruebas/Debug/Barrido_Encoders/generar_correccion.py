"""Genera la tabla de corrección del encoder del TILT a partir de las capturas (analizar.py).

Uso:
    python generar_correccion.py [carpeta]        (por defecto, datos/)

El error del AS5600 del tilt se repite en cada vuelta del motor (imán descentrado o inclinado), así
que se tabula en función de la lectura cruda raw (0-4095): N_NODOS nodos cada 4096/N_NODOS cuentas,
interpolados linealmente. Se usa así:

    cuentas = 4096 * vueltas + raw - CERO_ENC - error_tilt(raw)

error_tilt(CERO_ENC) = 0: el cero del eje no cambia.

Fuente: barrido continuo a la menor velocidad, promedio de subida y bajada en cada nodo (así se
cancelan el atraso de la lectura y la histéresis). Los nodos que el recorrido del tilt no cubre se
rellenan con el ajuste de los armónicos 1 y 2. Validación: con el barrido grado a grado, que es otra
captura.
Escribe src/correccion_tilt.h (lo usa el firmware del barrido) y <carpeta>/analisis/correccion_tilt.png.
"""
import glob
import os
import sys

import numpy as np

import analizar as A

EJE = 1
N_NODOS = 64
MIN_MUESTRAS = 50  # por nodo y sentido


def ultimo(carpeta, prueba):
    lista = sorted(glob.glob(os.path.join(carpeta, f"*_{prueba}.csv")))
    if not lista:
        sys.exit(f"Falta la captura {prueba} en {carpeta}")
    return lista[-1]


def cero_firmware():
    """CERO_ENC del tilt según src/main.cpp (la tabla vale 0 ahí; puede diferir del de las capturas)."""
    import re
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "src", "main.cpp"), encoding="utf-8") as f:
        m = re.search(r"CERO_ENC\[2\]\s*=\s*\{\s*(-?\d+)\s*,\s*(-?\d+)\s*\}", f.read())
    if not m:
        sys.exit("No encontré CERO_ENC en src/main.cpp")
    return int(m.group(1 + EJE))


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    carpeta = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "datos")
    paso = 4096 // N_NODOS

    # --- Datos del continuo lento ---
    d = A.cargar(ultimo(carpeta, "continuo_tilt"))
    s = A.preparar(d, EJE, corregir=False)  # la tabla se mide sobre la lectura cruda
    cero = cero_firmware()
    vel = min(b["extra"] for b in A.bloques(d, "continuo", EJE))
    por_sentido = {}
    for b in A.bloques(d, "continuo", EJE):
        if b["extra"] != vel:
            continue
        sl = slice(b["ini"], b["fin"])
        m = s["buenos"][sl]
        raw = d["raw"][sl, EJE][m]
        r = s["rc"][sl][m]
        nodo = np.round(raw / paso).astype(int) % N_NODOS
        suma = por_sentido.setdefault(b["sentido"], [np.zeros(N_NODOS), np.zeros(N_NODOS)])
        np.add.at(suma[0], nodo, r)
        np.add.at(suma[1], nodo, 1)
    medido = np.full(N_NODOS, np.nan)
    cubiertos = np.ones(N_NODOS, bool)
    for suma in por_sentido.values():
        cubiertos &= suma[1] >= MIN_MUESTRAS
    if len(por_sentido) == 2 and cubiertos.any():
        medido[cubiertos] = np.mean([suma[0][cubiertos] / suma[1][cubiertos] for suma in por_sentido.values()],
                                    axis=0)
    else:
        sys.exit("No hay subida y bajada del continuo lento")

    # --- Relleno con armónicos 1 y 2 de la vuelta del motor ---
    th = 2 * np.pi * np.arange(N_NODOS) * paso / 4096
    X = np.column_stack([np.ones(N_NODOS), np.cos(th), np.sin(th), np.cos(2 * th), np.sin(2 * th)])
    coef = np.linalg.lstsq(X[cubiertos], medido[cubiertos], rcond=None)[0]
    ajuste = X @ coef
    tabla = np.where(cubiertos, medido, ajuste)

    def interp(tab, raw):
        x = np.asarray(raw, float) / paso
        i0 = np.floor(x).astype(int) % N_NODOS
        a = x - np.floor(x)
        return tab[i0] * (1 - a) + tab[(i0 + 1) % N_NODOS] * a

    tabla = tabla - interp(tabla, cero)  # cero del eje sin cambio

    # --- Validación con el barrido grado a grado ---
    dp = A.cargar(ultimo(carpeta, "barrido_tilt"))
    sp = A.preparar(dp, EJE, corregir=False)
    antes, despues, q = [], [], []
    for b in A.bloques(dp, "punto", EJE):
        sl = slice(b["ini"], b["fin"])
        m = sp["buenos"][sl]
        raw = dp["raw"][sl, EJE][m]
        r = sp["rc"][sl][m]
        antes.append(r.mean())
        despues.append((r - interp(tabla, raw)).mean())
        q.append(sp["q"][b["ini"]])
    antes, despues, q = np.array(antes), np.array(despues), np.array(q)
    f = sp["f"]
    print(f"Tabla de {N_NODOS} nodos desde el continuo a {vel:.0f}°/s; {cubiertos.sum()} nodos medidos, "
          f"{(~cubiertos).sum()} rellenados con armónicos")
    print(f"Amplitud de la tabla: {np.ptp(tabla[cubiertos]):.1f} cuentas pico a pico en la zona medida")
    dif_ajuste = (medido - ajuste)[cubiertos]
    print(f"Medido vs armónicos 1+2: rms {dif_ajuste.std():.2f} cuentas, máx {np.abs(dif_ajuste).max():.2f}")
    for nombre, e in (("sin corregir", antes), ("corregido", despues)):
        e0 = e - e.mean()
        print(f"Barrido grado a grado {nombre:12s}: pico a pico {np.ptp(e):6.1f} cuentas = {np.ptp(e) * f * 3600:6.0f}\" "
              f"= {np.ptp(e) * f:.3f}° del eje, rms {e0.std() * f * 3600:5.0f}\"")

    # --- Encabezado C ---
    dest = os.path.join(carpeta, "analisis")
    os.makedirs(dest, exist_ok=True)
    centesimas = np.round(tabla * 100).astype(int)
    filas = []
    for k in range(0, N_NODOS, 8):
        filas.append("    " + ", ".join(f"{v:6d}" for v in centesimas[k:k + 8]) + ",")
    marca = "".join("M" if c else "a" for c in cubiertos)
    h = f"""// Corrección del encoder (AS5600) del TILT: error periódico en cada vuelta del motor.
// Generado por pruebas/Debug/Barrido_Encoders/generar_correccion.py con
//   {os.path.basename(ultimo(carpeta, 'continuo_tilt'))} (tabla) y {os.path.basename(ultimo(carpeta, 'barrido_tilt'))} (validación).
// Con CERO_ENC[1] = {cero}. Si se mueve el imán o se cambia CERO_ENC, hay que volver a medir.
//
// ERROR_TILT[k]: error en centésimas de cuenta para raw = k * {paso}, interpolar linealmente (con vuelta).
//   cuentas = 4096 * vueltas + raw - CERO_ENC - error_tilt(raw)
// Validación (barrido grado a grado): de {np.ptp(antes):.1f} a {np.ptp(despues):.1f} cuentas pico a pico
//   ({np.ptp(antes) * f:.3f}° -> {np.ptp(despues) * f:.3f}° del eje).
// Nodos medidos (M) y rellenados con los armónicos 1-2 (a), que el recorrido del tilt no alcanza:
//   {marca}
#pragma once
#include <stdint.h>

#define ERROR_TILT_NODOS {N_NODOS}
static const int16_t ERROR_TILT[ERROR_TILT_NODOS] = {{
{chr(10).join(filas)}
}};

// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Error (cuentas del motor) para una lectura cruda 0-4095, interpolando la tabla ERROR_TILT:
static inline float error_tilt(int raw)
{{
    const int paso = 4096 / ERROR_TILT_NODOS; // cuentas entre dos nodos de la tabla

    // 1. Nodo de la tabla justo antes de raw (k) y fracción del tramo ya recorrida (a, de 0 a 1):
    const int k = raw / paso;
    const float a = (float)(raw - k * paso) / paso;

    // 2. Nodos que encierran a raw (después del último se vuelve al primero: el error es periódico):
    const int16_t e0 = ERROR_TILT[k % ERROR_TILT_NODOS];
    const int16_t e1 = ERROR_TILT[(k + 1) % ERROR_TILT_NODOS];

    // 3. Interpolación lineal entre ambos y paso de centésimas a cuentas:
    return 0.01f * (e0 + a * (e1 - e0));
}}
"""
    # La misma tabla para este firmware y para el del proyecto completo (mismo hardware).
    aqui = os.path.dirname(os.path.abspath(__file__))
    rutas_h = [os.path.join(aqui, "src", "correccion_tilt.h")]
    proyecto = os.path.normpath(os.path.join(aqui, "..", "..", "..", "Proyecto_completo", "esp32", "src"))
    if os.path.isdir(proyecto):
        rutas_h.append(os.path.join(proyecto, "correccion_tilt.h"))
    for ruta_h in rutas_h:
        with open(ruta_h, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(h)

    # --- Figura ---
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(2, 1, figsize=(8, 6), constrained_layout=True)
    ax = axs[0]
    A.estilo(ax)
    nodos = np.arange(N_NODOS) * paso
    ax.plot(nodos[cubiertos], tabla[cubiertos], color=A.AZUL, linewidth=1.5, marker="o", markersize=3, label="medido")
    ax.plot(nodos, tabla, color="#9c9c9c", linewidth=1, linestyle="--", label="relleno (armónicos 1-2)", zorder=0)
    ax.axvline(cero, color="#555555", linewidth=0.8)
    ax.set_title("Tabla de error del encoder del TILT", fontsize=10, loc="left", color="#222222")
    ax.set_xlabel("lectura cruda raw (cuentas)", fontsize=9)
    ax.set_ylabel("error (cuentas del motor)", fontsize=9)
    ax.legend(frameon=False, fontsize=8)
    ax = axs[1]
    A.estilo(ax)
    orden = np.argsort(q)
    for e, color, nombre in ((antes, A.AZUL, "sin corregir"), (despues, A.NARANJA, "corregido")):
        ax.plot(q[orden], sp["cfg"]["senc"] * (e[orden] - e.mean()) * f * 3600, color=color, linewidth=1.5, marker="o", markersize=3,
                label=nombre)
    ax.set_title("Validación con el barrido grado a grado", fontsize=10, loc="left", color="#222222")
    ax.set_xlabel("ángulo del eje según los pasos (°)", fontsize=9)
    ax.set_ylabel("error (\" del eje)", fontsize=9)
    ax.legend(frameon=False, fontsize=8)
    fig.savefig(os.path.join(dest, "correccion_tilt.png"), dpi=150)
    plt.close(fig)
    for ruta_h in rutas_h:
        print(f"-> {ruta_h}")
    print(f"-> {dest}")


if __name__ == "__main__":
    main()
