"""Analiza las capturas de ensayar.py (datos/*.csv) y compara las formas de generar los pasos.

Uso:
    python analizar.py                 # todos los CSV de datos/
    python analizar.py datos/a.csv ... # solo esos

Por cada eje deja en datos/analisis/:
    suavidad_<EJE>.png   contra la velocidad, una línea por configuración (modo + tick):
                         cv del intervalo entre pasos, rug (encoder a 1 kHz) y vibración del
                         encoder rápido sobre 20 Hz. Arriba, la frecuencia de paso completo.
    espectro_<EJE>.png   espectro de la vibración (encoder rápido, sin la tendencia) por velocidad.
    resumen.txt          tablas, reposo y la configuración recomendada.

La vibración "vib" sale de las líneas F: el ángulo leído a ~5-7 kHz menos su recta (velocidad
constante), pasado por un pasaaltos de 20 Hz. Es lo más cercano a "cuánto tiembla el eje".
"""
import glob
import math
import os
import sys
from collections import defaultdict

import numpy as np

CARPETA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "datos")
NOMBRE = {0: "PAN", 1: "TILT"}
MODO = {0: "rafaga", 1: "interp"}
F_CORTE = 20.0  # Hz: pasaaltos de la vibración
COLORES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
TINTA, TINTA_2, GRILLA = "#191919", "#666666", "#e6e6e6"


def num(x):
    try:
        return float(x)
    except ValueError:
        return math.nan


def leer(archivos):
    """Devuelve cfg (por eje), pases {(archivo, n): dict}, R, Q y F."""
    cfg, pases, filas_r, filas_q = {}, {}, [], []
    rapidas = defaultdict(list)  # (archivo, n, dir) -> [(t_us, raw)]
    for ruta in archivos:
        base = os.path.basename(ruta)
        with open(ruta, encoding="utf-8", errors="replace") as f:
            for linea in f:
                c = linea.strip().split(",")
                t = c[0]
                if t == "CFG" and len(c) >= 8:
                    cfg[int(c[1])] = dict(rel=num(c[2]), micro=num(c[3]), signo=int(c[5]))
                elif t == "P" and len(c) >= 12:
                    pases[(base, int(c[1]))] = dict(
                        eje=int(c[2]), prueba=c[3], modo=int(c[4]), tick=int(c[5]), hist=num(c[6]),
                        kp=num(c[7]), ki=num(c[8]), filtro=int(c[9]), vel=num(c[10]))
                elif t == "R" and len(c) >= 20:
                    p = pases.get((base, int(c[1])))
                    if p:
                        filas_r.append(dict(p, archivo=base, n=int(c[1]), dir=int(c[3]), estado=c[4],
                                            pasos=num(c[6]), ideal=num(c[7]), medio=num(c[8]), desv=num(c[9]),
                                            mn=num(c[10]), mx=num(c[11]), cv=num(c[12]), rev=num(c[13]),
                                            std_e=num(c[14]), rug=num(c[15]), atrasos=num(c[18])))
                elif t == "Q" and len(c) >= 12:
                    p = pases.get((base, int(c[1])))
                    if p:
                        filas_q.append(dict(p, archivo=base, n=int(c[1]), estado=c[3], pasos_s=num(c[4]),
                                            rev_s=num(c[5]), std=num(c[6]), pp=num(c[7]), atrasos=num(c[10])))
                elif t == "F" and len(c) >= 5:
                    rapidas[(base, int(c[1]), int(c[2]))].append((int(c[3]), int(c[4])))
    return cfg, pases, filas_r, filas_q, rapidas


def etiqueta(p, extras):
    s = f"{MODO[p['modo']]} {p['tick']} us"
    if "hist" in extras:
        s += f" h{p['hist']:g}"
    if "pi" in extras:
        s += f" kp{p['kp']:g} ki{p['ki']:g}"
    if "filtro" in extras:
        s += f" f{p['filtro']}"
    return s


def clave(p):
    return (p["modo"], -p["tick"], p["hist"], p["kp"], p["ki"], p["filtro"])


def vibracion(muestras, eje, cfg, recta=True):
    """Ángulo del eje (urad) remuestreado parejo, sin tendencia. Devuelve (fs, residuo) o None."""
    if len(muestras) < 64 or eje not in cfg:
        return None
    t = np.array([m[0] for m in muestras], dtype=np.int64)
    t = (t - t[0]).astype(float) * 1e-6
    t[t < 0] += 2 ** 32 * 1e-6  # el reloj de 32 bits dio la vuelta
    raw = np.array([m[1] for m in muestras], dtype=float)
    d = (np.diff(raw) + 2048) % 4096 - 2048
    cuentas = np.concatenate([[0.0], np.cumsum(d)])
    q = cfg[eje]["signo"] * cuentas * 2 * math.pi / 4096 / cfg[eje]["rel"] * 1e6
    orden = np.argsort(t)
    t, q = t[orden], q[orden]
    dt = np.median(np.diff(t))
    if dt <= 0:
        return None
    tu = np.arange(t[0], t[-1], dt)
    qu = np.interp(tu, t, q)
    grado = 1 if recta else 0
    qu = qu - np.polyval(np.polyfit(tu, qu, grado), tu)
    return 1.0 / dt, qu


def pasaaltos_rms(fs, r):
    X = np.fft.rfft(r)
    f = np.fft.rfftfreq(len(r), 1 / fs)
    X[f < F_CORTE] = 0
    return float(np.sqrt(np.mean(np.fft.irfft(X, len(r)) ** 2)))


def espectro(fs, r, largo=512):
    """Espectro de amplitud promediado por segmentos (Welch, Hann, 50 % de solape)."""
    largo = min(largo, len(r))
    w = np.hanning(largo)
    pot = [np.abs(np.fft.rfft((r[i:i + largo] - r[i:i + largo].mean()) * w)) ** 2
           for i in range(0, len(r) - largo + 1, largo // 2)]
    return np.fft.rfftfreq(largo, 1 / fs), 2 * np.sqrt(np.mean(pot, axis=0)) / w.sum()


def estilo(ax):
    ax.grid(True, color=GRILLA, linewidth=0.8)
    ax.set_axisbelow(True)
    for lado in ("top", "right"):
        ax.spines[lado].set_visible(False)
    for lado in ("left", "bottom"):
        ax.spines[lado].set_color(TINTA_2)
    ax.tick_params(colors=TINTA_2, labelcolor=TINTA)


def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except AttributeError:
        pass
    archivos = sys.argv[1:] or sorted(glob.glob(os.path.join(CARPETA, "*.csv")))
    if not archivos:
        print("No hay CSV en datos/ (corre ensayar.py primero)")
        return
    cfg, pases, filas_r, filas_q, rapidas = leer(archivos)
    SALIDA = os.path.join(os.path.dirname(os.path.abspath(archivos[0])), "analisis")
    os.makedirs(SALIDA, exist_ok=True)

    # Vibración del encoder rápido de cada R y Q
    for r in filas_r:
        v = vibracion(rapidas.get((r["archivo"], r["n"], r["dir"]), []), r["eje"], cfg, True)
        r["vib"] = pasaaltos_rms(*v) if v else math.nan
        r["_v"] = v
    for q in filas_q:
        v = vibracion(rapidas.get((q["archivo"], q["n"], 0), []), q["eje"], cfg, False)
        q["vib"] = pasaaltos_rms(*v) if v else math.nan

    # Qué varía entre configuraciones (para las etiquetas) y un color fijo por configuración
    todas = [p for p in pases.values()]
    extras = {k for k, f in (("hist", "hist"), ("filtro", "filtro")) if len({p[f] for p in todas}) > 1}
    if len({(p["kp"], p["ki"]) for p in todas}) > 1:
        extras.add("pi")
    configs = sorted({clave(p) for p in todas})
    color = {k: COLORES[i % len(COLORES)] for i, k in enumerate(configs)}

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    texto = []
    for eje in sorted({p["eje"] for p in todas}):
        nom = NOMBRE[eje]
        rel = cfg.get(eje, {}).get("rel", 1.0)
        f_paso = lambda v: v * 200 * rel / (2 * math.pi)  # Hz de paso completo
        rs = [r for r in filas_r if r["eje"] == eje and r["estado"] == "ok"]
        qs = [q for q in filas_q if q["eje"] == eje]
        # Promedio de ida y vuelta (y de repeticiones) por configuración y velocidad
        agr = defaultdict(lambda: defaultdict(list))
        etq = {}
        for r in rs:
            k = clave(r)
            etq[k] = etiqueta(r, extras)
            for m in ("cv", "rug", "vib", "std_e", "rev", "atrasos"):
                agr[(k, round(r["vel"], 4))][m].append(r[m])
        ks = sorted({k for k, _ in agr})
        vs = sorted({v for _, v in agr})
        if not ks:
            continue

        def valor(k, v, m):
            x = [y for y in agr.get((k, v), {}).get(m, []) if not math.isnan(y)]
            return float(np.mean(x)) if x else math.nan

        # ---- Figura de suavidad
        metricas = [("cv", "cv del intervalo entre pasos", "irregularidad que impone el software (0 = parejo)"),
                    ("rug", "rug (urad)", "2a diferencia del encoder a 1 kHz"),
                    ("vib", "vib (urad RMS)", f"encoder rápido sobre {F_CORTE:g} Hz")]
        metricas = [m for m in metricas if any(not math.isnan(valor(k, v, m[0])) for k in ks for v in vs)]
        fig, axs = plt.subplots(len(metricas), 1, figsize=(9, 2.9 * len(metricas) + 0.6), sharex=True)
        axs = np.atleast_1d(axs)
        for ax, (m, ylab, sub) in zip(axs, metricas):
            estilo(ax)
            for k in ks:
                y = [valor(k, v, m) for v in vs]
                ax.plot(vs, y, "-o", color=color[k], lw=2, ms=6, label=etq[k],
                        markeredgecolor="white", markeredgewidth=1.5)
            ax.set_ylabel(ylab, color=TINTA)
            ax.set_title(sub, loc="left", fontsize=9, color=TINTA_2)
            ax.set_xscale("log")
            ax.set_ylim(bottom=0)
        axs[-1].set_xlabel("velocidad del eje (rad/s)", color=TINTA)
        axs[-1].set_xticks(vs)
        axs[-1].set_xticklabels([f"{v:g}" for v in vs])
        axs[-1].minorticks_off()
        arriba = axs[0].secondary_xaxis("top", functions=(f_paso, lambda f: f * 2 * math.pi / (200 * rel)))
        arriba.set_xticks([f_paso(v) for v in vs])
        arriba.set_xticklabels([f"{f_paso(v):.0f}" for v in vs], fontsize=8, color=TINTA_2)
        arriba.set_xlabel("frecuencia de paso completo (Hz)", color=TINTA_2, fontsize=9)
        fig.suptitle(f"Suavidad de los pasos, {nom} (menor es mejor)", color=TINTA, x=0.01, ha="left")
        fig.tight_layout(rect=(0, 0, 1, 0.94))
        h, l = axs[0].get_legend_handles_labels()
        fig.legend(h, l, frameon=False, fontsize=9, ncol=min(4, len(l)), loc="upper left", bbox_to_anchor=(0.01, 0.962))
        fig.savefig(os.path.join(SALIDA, f"suavidad_{nom}.png"), dpi=130)
        plt.close(fig)

        # ---- Espectros (ida) por velocidad: small multiples
        con_esp = [v for v in vs if any(r["_v"] and r["dir"] == 1 and round(r["vel"], 4) == v and clave(r) == k
                                        for r in rs for k in ks)]
        if con_esp:
            nc = 3
            nf = math.ceil(len(con_esp) / nc)
            fig, axs = plt.subplots(nf, nc, figsize=(12, 2.6 * nf + 0.8), sharey=True, squeeze=False)
            for ax, v in zip(axs.flat, con_esp):
                estilo(ax)
                for k in ks:
                    r = next((r for r in rs if r["_v"] and r["dir"] == 1 and round(r["vel"], 4) == v
                              and clave(r) == k), None)
                    if not r:
                        continue
                    f, a = espectro(*r["_v"])
                    sel = f >= 10
                    ax.loglog(f[sel], a[sel], color=color[k], lw=1.5, label=etq[k])
                for h in (1, 2, 4):
                    ax.axvline(h * f_paso(v), color=TINTA_2, lw=0.8, ls=":")
                ax.axvline(1000, color=TINTA_2, lw=0.8, ls="--")
                ax.set_title(f"{v:g} rad/s (paso completo {f_paso(v):.0f} Hz)", fontsize=9, color=TINTA, loc="left")
                ax.set_xlim(10, None)
            for ax in axs.flat[len(con_esp):]:
                ax.set_visible(False)
            for ax in axs[:, 0]:
                ax.set_ylabel("amplitud (urad)", color=TINTA)
            for ax in axs[-1]:
                ax.set_xlabel("Hz", color=TINTA)
            fig.suptitle(f"Espectro de la vibración, {nom}, ida (punteadas: 1x, 2x y 4x el paso completo; "
                         "segmentada: 1 kHz, el lazo)", color=TINTA, x=0.01, ha="left")
            fig.tight_layout(rect=(0, 0, 1, 0.93))
            h, l = axs.flat[0].get_legend_handles_labels()
            fig.legend(h, l, frameon=False, fontsize=9, ncol=len(l), loc="upper left", bbox_to_anchor=(0.01, 0.955))
            fig.savefig(os.path.join(SALIDA, f"espectro_{nom}.png"), dpi=120)
            plt.close(fig)

        # ---- Texto
        texto.append(f"===== {nom} (paso completo: {f_paso(1):.0f} Hz por rad/s) =====")
        for m, titulo, fmt in (("cv", "cv del intervalo entre pasos", "{:7.3f}"),
                               ("rug", "rug (urad)", "{:7.0f}"), ("vib", "vib sobre 20 Hz (urad)", "{:7.0f}"),
                               ("std_e", "std del error en crucero (urad)", "{:7.0f}")):
            texto.append(f"\n{titulo}. Columnas: velocidad (rad/s)")
            texto.append(" " * 24 + "".join(f"{v:7g}" for v in vs))
            for k in ks:
                fila = "".join(fmt.format(valor(k, v, m)) if not math.isnan(valor(k, v, m)) else "      -"
                               for v in vs)
                texto.append(f"  {etq[k]:22s}{fila}")
        malos = [r for r in filas_r if r["eje"] == eje and r["estado"] != "ok"]
        if malos:
            texto.append(f"\n  OJO: {len(malos)} sentidos se desbocaron: "
                         + ", ".join(f"{etiqueta(r, extras)} v={r['vel']:g}" for r in malos))
        atrasos = sum(r["atrasos"] for r in rs if not math.isnan(r["atrasos"]))
        if atrasos:
            texto.append(f"  OJO: {atrasos:.0f} ticks atrasados del lazo en las ventanas medidas "
                         "(la ISR con tick corto puede robarle tiempo)")
        if qs:
            texto.append("\nReposo (quieto con el PI activo): idealmente 0 pasos/s y 0 inversiones/s")
            for q in sorted(qs, key=clave):
                texto.append(f"  {etiqueta(q, extras):22s} {q['pasos_s']:7.1f} pasos/s {q['rev_s']:7.1f} inv/s "
                             f"std {q['std']:5.0f} urad  pp {q['pp']:5.0f} urad  vib {q['vib']:5.0f} urad")

        # Recomendación: cada métrica normalizada por la mejor configuración a esa velocidad;
        # puntaje = promedio sobre velocidades y métricas disponibles (vib pesa doble: es la física).
        punt = {}
        for k in ks:
            s, w = 0.0, 0.0
            for v in vs:
                for m, peso in (("cv", 1.0), ("rug", 1.0), ("vib", 2.0)):
                    x = valor(k, v, m)
                    mejores = [valor(kk, v, m) for kk in ks if not math.isnan(valor(kk, v, m))]
                    if math.isnan(x) or not mejores:
                        continue
                    ref = max(min(mejores), 1e-3 if m == "cv" else 1.0)
                    s += peso * max(x, ref) / ref
                    w += peso
            punt[k] = s / w if w else math.inf
        orden = sorted(ks, key=lambda k: punt[k])
        texto.append("\nPuntaje (1 = la mejor en todo; promedio de cv, rug y vib relativos a la mejor):")
        for k in orden:
            texto.append(f"  {etq[k]:22s} {punt[k]:6.2f}")
        mejor = orden[0]
        texto.append(f"\nCONCLUSIÓN {nom}: la más suave es {etq[mejor]}.")
        ref = [k for k in ks if k[0] == 0 and k[1] == -50]
        if ref and ref[0] != mejor:
            texto.append(f"  Frente al firmware actual (rafaga 50 us, puntaje {punt[ref[0]]:.2f}).")
        # Velocidades donde la vibración se dispara (posible resonancia, independiente del software)
        vib_m = [valor(mejor, v, "vib") for v in vs]
        if sum(not math.isnan(x) for x in vib_m) >= 3:
            med = np.nanmedian(vib_m)
            picos = [v for v, x in zip(vs, vib_m) if not math.isnan(x) and x > 2 * med]
            if picos:
                texto.append("  Aun con la mejor configuración la vibración se dispara a "
                             + ", ".join(f"{v:g} rad/s ({f_paso(v):.0f} Hz de paso)" for v in picos)
                             + ": huele a resonancia mecánica o a corriente/decay del driver, no a software.")
        texto.append("")

    salida = "\n".join(texto)
    with open(os.path.join(SALIDA, "resumen.txt"), "w", encoding="utf-8") as f:
        f.write(salida)
    print(salida)
    print(f"Figuras y resumen en {SALIDA}")


if __name__ == "__main__":
    main()
