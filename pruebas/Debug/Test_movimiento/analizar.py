"""Resume y grafica las capturas del banco del lazo interno (ensayar.py).

Uso:
    python analizar.py                  la última captura de datos/
    python analizar.py datos/x.csv ...  esas capturas
    python analizar.py --todas          todas las de datos/
    (--sin-graficos: solo el resumen)

Para cada captura muestra las métricas por segmento (R), la respuesta en frecuencia (F) y el
tiempo del lazo (T), con un veredicto contra la oscilación de nivel 4 (~2,8 Hz, ±190 mrad en el
tilt). Grafica q_ref, q_cmd y q_enc con el error e = q_cmd - q_enc, y en los barridos la ganancia
y el retardo de q_enc / q_cmd en función de la frecuencia.

Cómo leerlo: el lazo interno queda descartado como causa si
  - en el barrido, a 2-3 Hz la ganancia q_enc/q_cmd es ~1 (0,95-1,05) y el retardo es de pocos ms
    (frente a los ~180 ms del semiperiodo de la oscilación);
  - quieto, el encoder no oscila (pp_enc de pocos mrad, sin cruces periódicos de e);
  - tras los escalones no hay rebote (sobrepaso de pocos mrad) y se asienta rápido;
  - la deriva neta es < 16 micropasos (no se pierden pasos: se pierden de a 32).
"""
import glob
import os
import sys

import numpy as np

CARPETA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "datos")
NOMBRE = {0: "PAN", 1: "TILT"}
COL_R = ["seg", "etq", "eje", "n", "rms_e", "max_e", "rms_er", "max_er", "pp_enc", "sobrepaso",
         "t_asent", "cruces", "upasos_s", "deriva_pp", "deriva_neta"]
COL_F = ["seg", "eje", "f", "amp_ref", "amp_cmd", "amp_enc", "gan", "fase", "retardo", "gan_cmd", "fase_cmd"]


def leer(ruta):
    d = {"M": [], "R": [], "F": [], "SEG": [], "T": None, "cmd": "", "abort": None}
    with open(ruta, encoding="utf-8", errors="replace") as f:
        for linea in f:
            c = linea.strip().split(",")
            try:
                if c[0] == "M" and len(c) == 11:
                    d["M"].append([float(x) for x in c[1:]])
                elif c[0] == "R" and len(c) == 16:
                    d["R"].append(dict(zip(COL_R, [int(c[1]), c[2]] + [float(x) for x in c[3:]])))
                elif c[0] == "F" and len(c) == 12:
                    d["F"].append(dict(zip(COL_F, [int(c[1])] + [float(x) for x in c[2:]])))
                elif c[0] == "SEG" and len(c) == 7:
                    d["SEG"].append((int(c[1]), c[2], float(c[3]), float(c[4]), int(c[5]), float(c[6])))
                elif c[0] == "T" and len(c) == 7:
                    d["T"] = [int(x) for x in c[1:]]
                elif c[0] == "INICIO":
                    d["cmd"] = c[1]
                elif c[0] == "ABORT":
                    d["abort"] = ",".join(c[1:])
            except ValueError:
                pass  # línea cortada
    d["M"] = np.array(d["M"]) if d["M"] else np.zeros((0, 10))
    return d


def resumen(d, ruta):
    print(f"\n=== {os.path.basename(ruta)}  ({d['cmd']})")
    if d["abort"]:
        print(f"   ABORTADA: {d['abort']}")
    veredicto = []
    if d["R"]:
        print("   seg etiqueta  eje   rms_e  max_e  pp_enc sobrepaso t_asent cruces upasos/s deriva_neta  (mrad, ms, micropasos)")
        for r in d["R"]:
            eje = int(r["eje"])
            print(f"   {r['seg']:3d} {r['etq']:9s} {NOMBRE[eje]:4s} {r['rms_e']:6.2f} {r['max_e']:6.2f} {r['pp_enc']:7.2f} "
                  f"{r['sobrepaso']:8.2f} {r['t_asent']:7.0f} {r['cruces']:6.0f} {r['upasos_s']:8.1f} {r['deriva_neta']:8.1f}")
            if abs(r["deriva_neta"]) > 16:
                veredicto.append(f"{NOMBRE[eje]} seg {r['seg']}: deriva neta {r['deriva_neta']:.0f} micropasos -> PASOS PERDIDOS")
            if r["etq"] == "quieto" and r["pp_enc"] > 5:
                veredicto.append(f"{NOMBRE[eje]}: quieto se mueve {r['pp_enc']:.1f} mrad pico a pico")
            if r["etq"] == "asent" and r["sobrepaso"] > 5:
                veredicto.append(f"{NOMBRE[eje]} seg {r['seg']}: sobrepaso {r['sobrepaso']:.1f} mrad tras el escalon")
            if r["max_e"] > 20:
                veredicto.append(f"{NOMBRE[eje]} seg {r['seg']} ({r['etq']}): |q_cmd - q_enc| llega a {r['max_e']:.1f} mrad")
    if d["F"]:
        print("   eje   f(Hz)  amp_cmd  ganancia  fase(deg)  retardo(ms)   gan_cmd/ref")
        for r in sorted(d["F"], key=lambda x: (x["eje"], x["f"])):
            eje = int(r["eje"])
            print(f"   {NOMBRE[eje]:4s} {r['f']:6.2f} {r['amp_cmd']:8.1f} {r['gan']:9.3f} {r['fase']:9.2f} {r['retardo']:11.2f} {r['gan_cmd']:12.3f}")
            if 2.0 <= r["f"] <= 3.5 and (abs(r["gan"] - 1) > 0.05 or r["retardo"] > 10):
                veredicto.append(f"{NOMBRE[eje]} a {r['f']:.1f} Hz: ganancia {r['gan']:.3f}, retardo {r['retardo']:.1f} ms")
    if d["T"]:
        t = d["T"]
        print(f"   lazo: ciclo max {t[0]} us, {t[1]} ciclos > 800 us, {t[2]} ticks atrasados, "
              f"{t[3]} muestras perdidas, {t[4]} planes ({t[5]} rechazados)")
        # Ciclos de 1-2 ms sin ticks atrasados son del banco (métricas, cola de muestras): el lazo
        # procesa los bordes pendientes y la ISR sigue igual. Solo cuentan los atrasos > ATRASO_MAX_US.
        if t[2] > 0:
            veredicto.append(f"el lazo se atraso ({t[2]} ticks, ciclo max {t[0]} us)")
    print("   VEREDICTO: " + ("; ".join(veredicto) if veredicto else
                             "nada en el lazo interno que explique una oscilacion de ~2,8 Hz y ~190 mrad"))


def graficar(d, ruta):
    import matplotlib.pyplot as plt
    M = d["M"]
    if len(M) == 0:
        return
    t = M[:, 0] / 1000.0
    ejes = sorted({int(r["eje"]) for r in d["R"]}) or [0, 1]
    fig, ax = plt.subplots(2 * len(ejes), 1, sharex=True, figsize=(12, 2.5 + 2.5 * len(ejes)))
    for k, i in enumerate(ejes):
        qr, qc, qe, pos = (M[:, 2 + 4 * i + j] for j in range(4))
        a = ax[2 * k]
        a.plot(t, qr / 1e3, label="q_ref", lw=1)
        a.plot(t, qc / 1e3, label="q_cmd", lw=1)
        a.plot(t, qe / 1e3, label="q_enc", lw=1)
        a.set_ylabel(f"{NOMBRE[i]} (mrad)")
        a.legend(loc="upper right")
        a = ax[2 * k + 1]
        a.plot(t, (qc - qe) / 1e3, lw=0.8, color="C3")
        a.set_ylabel("q_cmd - q_enc (mrad)")
        a.axhline(0, color="k", lw=0.5)
    for s in d["SEG"]:
        if s[4]:
            for a in ax:
                a.axvspan(s[2] / 1000, (s[2] + s[3]) / 1000, color="0.92", zorder=0)
    ax[-1].set_xlabel("t (s)")
    fig.suptitle(f"{os.path.basename(ruta)}  ({d['cmd']})")
    fig.tight_layout()
    if len(d["F"]) >= 3:
        fig2, (g1, g2) = plt.subplots(2, 1, sharex=True, figsize=(8, 6))
        for i in sorted({int(r["eje"]) for r in d["F"]}):
            F = sorted([r for r in d["F"] if int(r["eje"]) == i], key=lambda r: r["f"])
            f = [r["f"] for r in F]
            g1.plot(f, [r["gan"] for r in F], "o-", label=NOMBRE[i])
            g2.plot(f, [r["retardo"] for r in F], "o-", label=NOMBRE[i])
        for g in (g1, g2):
            g.axvline(2.8, color="C3", ls="--", lw=0.8)
            g.grid(True, alpha=0.3)
        g1.axhline(1, color="k", lw=0.5)
        g1.set_ylabel("ganancia q_enc / q_cmd")
        g2.set_ylabel("retardo (ms)")
        g2.set_xlabel("f (Hz)   (linea roja: oscilacion de nivel 4)")
        g1.legend()
        fig2.suptitle(f"Respuesta en frecuencia del lazo interno  ({os.path.basename(ruta)})")
        fig2.tight_layout()


def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except AttributeError:
        pass
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    rutas = args or sorted(glob.glob(os.path.join(CARPETA, "*.csv")))
    if not args and "--todas" not in sys.argv:
        rutas = rutas[-1:]
    if not rutas:
        print("No hay capturas en datos/ (ver ensayar.py)")
        return
    for r in rutas:
        d = leer(r)
        resumen(d, r)
        if "--sin-graficos" not in sys.argv:
            graficar(d, r)
    if "--sin-graficos" not in sys.argv:
        import matplotlib.pyplot as plt
        plt.show()


if __name__ == "__main__":
    main()
