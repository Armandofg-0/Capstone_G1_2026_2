"""Analiza las capturas de la calibración del PI (calibrar.py).

Uso:
    python analizar.py [carpeta o archivos .csv]     (por defecto, todo datos/)

Junta los candidatos de todas las capturas y escribe en <carpeta>/analisis/:
  resumen.txt            ranking de candidatos por eje, el mejor a cada velocidad, detalle de las
                         métricas del mejor frente al firmware y a la base (sin PI)
  mapa_<EJE>.png         grilla kp x ki: costo y jrel a cada velocidad (si hubo grilla)
  busqueda_<EJE>.png     candidatos en el plano kp-ki y el camino de la búsqueda automática
  respuesta_<EJE>.png    error e = q_cmd - q_enc en el tiempo: sin PI, firmware y mejor, a cada
                         velocidad, ida y vuelta (si se registraron muestras M)

Solo se comparan candidatos medidos con la misma configuración (velocidades, aceleración,
recorrido, tiempos): cada configuración distinta se analiza aparte.
Signo: el error se muestra multiplicado por el sentido del movimiento, así que > 0 es el
encoder atrasado respecto de la referencia.
Requiere numpy y matplotlib.
"""
import glob
import math
import os
import sys
from collections import defaultdict

import numpy as np

NOMBRE = ["PAN", "TILT"]
# Paleta categórica de referencia (orden fijo): base, firmware, mejor.
COLOR = {"base": "#257de0", "firmware": "#f47230", "mejor": "#00b894"}
ETIQUETA = {"base": "sin PI", "firmware": "firmware", "mejor": "mejor"}
TINTA, TINTA2, GRILLA = "#191919", "#666666", "#e5e5e5"
CLAVES_CONFIG = ("vel", "acel", "centro", "amp", "previo", "asent", "final", "banda", "costo")

salida = []


def out(texto=""):
    print(texto)
    salida.append(texto)


def num(x):
    try:
        return float(x)
    except ValueError:
        return math.nan


# ------------------------------------------------------------------------------------------------
# Carga
class Captura:
    def __init__(self, ruta):
        self.ruta = ruta
        self.param = {}
        self.cand = []       # dict(eje, kp, ki, tau, aw, costo, peor, media, origen, config)
        self.s = []          # dict(eje, kp, ki, tau, aw, vel, J, Jb, jrel, config)
        self.ensayos = {}    # n -> dict(eje, kp, ki, tau, aw, vel, segs: [ids], R: {dir: [...]})
        self.segs = {}       # id -> dict(ensayo, etiqueta, dir, medir)
        self.muestras = defaultdict(list)  # seg -> filas
        self.it = []         # (eje, iter, kp, ki, f, costo)
        self.rep = []
        self.firmware = None
        self.comando = ""
        ensayo = None
        with open(ruta, encoding="utf-8", errors="replace") as f:
            for linea in f:
                c = linea.strip("\x00\r\n ").split(",")
                t = c[0]
                try:
                    if t == "M" and len(c) == 11:
                        self.muestras[int(c[1])].append([int(x) for x in c[2:]])
                    elif t == "INICIO":
                        self.comando = c[1].strip()
                    elif t == "PARAM":
                        self.param[c[1]] = tuple(c[2:])
                        if c[1] == "firmware":
                            self.firmware = tuple(float(x) for x in c[2:6])
                    elif t == "E":
                        ensayo = int(c[1])
                        self.ensayos[ensayo] = dict(eje=int(c[2]), kp=float(c[3]), ki=float(c[4]),
                                                    tau=float(c[5]), aw=float(c[6]), vel=float(c[7]),
                                                    segs=[], R={}, config=self.config())
                    elif t == "B":
                        sid = int(c[1])
                        self.segs[sid] = dict(ensayo=ensayo, etiqueta=c[2], dir=int(c[4]), medir=c[5] == "1")
                        if ensayo in self.ensayos:
                            self.ensayos[ensayo]["segs"].append(sid)
                    elif t == "R":
                        e = self.ensayos.get(int(c[1]))
                        if e is not None:
                            e["R"][int(c[3])] = dict(estado=c[4], rms=num(c[5]), pico=num(c[6]),
                                                     desfase=num(c[7]), std=num(c[8]), rms_as=num(c[9]),
                                                     sobrepaso=num(c[10]), t_as=num(c[11]),
                                                     e_fin=num(c[12]), J=num(c[13]))
                    elif t == "S":
                        self.s.append(dict(eje=int(c[1]), kp=float(c[2]), ki=float(c[3]), tau=float(c[4]),
                                           aw=float(c[5]), vel=float(c[6]), J=num(c[7]), Jb=num(c[8]),
                                           jrel=num(c[9]), config=self.config()))
                    elif t == "C":
                        self.cand.append(dict(eje=int(c[1]), kp=float(c[2]), ki=float(c[3]), tau=float(c[4]),
                                              aw=float(c[5]), costo=num(c[6]), peor=num(c[7]), media=num(c[8]),
                                              origen=c[9], config=self.config()))
                    elif t == "IT":
                        self.it.append(dict(eje=int(c[1]), it=int(c[2]), kp=float(c[3]), ki=float(c[4]),
                                            f=float(c[5]), costo=num(c[6]), config=self.config()))
                    elif t == "REP":
                        self.rep.append(dict(eje=int(c[1]), kp=float(c[2]), ki=float(c[3]), c1=num(c[6]),
                                             c2=num(c[7]), config=self.config()))
                except (ValueError, IndexError):
                    continue  # línea cortada

    def config(self):
        return tuple((k, self.param.get(k)) for k in CLAVES_CONFIG)


def clave(d):
    """Identidad de un candidato. Sin PI, tau y aw no importan."""
    if d["kp"] == 0 and d["ki"] == 0:
        return (d["eje"], 0.0, 0.0, None, None)
    return (d["eje"], round(d["kp"], 6), round(d["ki"], 6), round(d["tau"], 6), round(d["aw"], 4))


def texto_cand(k):
    _, kp, ki, tau, aw = k
    if tau is None:
        return "kp=0      ki=0      (sin PI)"
    return f"kp={kp:<8.4g} ki={ki:<8.4g} tau={tau:<6.4g} aw={aw:g}"


# ------------------------------------------------------------------------------------------------
# Agrupación por eje y configuración
class Grupo:
    def __init__(self, eje, config):
        self.eje, self.config = eje, config
        self.costos = defaultdict(list)            # clave -> [costo]
        self.jrel = defaultdict(lambda: defaultdict(list))   # clave -> vel -> [jrel]
        self.orden = []                            # claves en el orden en que se midieron
        self.it, self.rep = [], []
        self.ensayos = []                          # (captura, ensayo)
        self.firmware = None
        self.grilla = None                         # (kps, kis, tau, aw) del comando g

    def vels(self):
        return sorted({v for d in self.jrel.values() for v in d})

    def costo(self, k):
        c = self.costos.get(k)
        return float(np.mean(c)) if c else math.inf

    def jr(self, k, v):
        x = self.jrel.get(k, {}).get(v)
        return float(np.mean(x)) if x else math.nan

    def ranking(self):
        return sorted(self.costos, key=self.costo)


def agrupar(capturas):
    grupos = {}

    def grupo(eje, config):
        return grupos.setdefault((eje, config), Grupo(eje, config))

    for cap in capturas:
        for d in cap.cand:
            if d["origen"] != "medido":
                continue
            g = grupo(d["eje"], d["config"])
            k = clave(d)
            g.costos[k].append(d["costo"])
            g.orden.append(k)
            if cap.firmware:
                g.firmware = (d["eje"],) + tuple(round(x, 6) for x in cap.firmware[:2]) + (
                    round(cap.firmware[2], 6), round(cap.firmware[3], 4))
        # Las S de "memoria" no se imprimen: cada S es una medición nueva.
        for d in cap.s:
            grupo(d["eje"], d["config"]).jrel[clave(d)][d["vel"]].append(d["jrel"])
        if cap.comando.startswith("g") and cap.cand:
            try:
                g = grupo(cap.cand[0]["eje"], cap.cand[0]["config"])
                g.grilla = (sorted({0.0} | {float(x) for x in cap.param["kp"]}),
                            sorted({0.0} | {float(x) for x in cap.param["ki"]}),
                            float(cap.param["tau"][0]), float(cap.param["aw"][0]))
            except (KeyError, ValueError):
                pass
        for d in cap.it:
            grupo(d["eje"], d["config"]).it.append(d)
        for d in cap.rep:
            grupo(d["eje"], d["config"]).rep.append(d)
        for n, e in cap.ensayos.items():
            grupo(e["eje"], e["config"]).ensayos.append((cap, e))
    return [g for g in grupos.values() if g.costos]


# ------------------------------------------------------------------------------------------------
# Resumen
def metricas_medias(g, k, v):
    """Promedio de las métricas R (ida y vuelta) de los ensayos de k a la velocidad v."""
    filas = [r for cap, e in g.ensayos if clave(e) == k and abs(e["vel"] - v) < 1e-9
             for d, r in e["R"].items() if d != 0]
    if not filas:
        return None
    inest = sum(r["estado"] != "ok" for r in filas)
    m = {c: float(np.nanmean([r[c] for r in filas])) if any(np.isfinite(r[c]) for r in filas) else math.nan
         for c in ("rms", "pico", "desfase", "sobrepaso", "t_as", "e_fin", "J")}
    m["inestables"] = inest
    return m


def resumen(g):
    out("=" * 100)
    out(f"{NOMBRE[g.eje]}   ({len(g.costos)} candidatos)")
    cfg = dict(g.config)
    j = lambda x: " ".join(f"{float(v):g}" for v in x) if x else "?"
    out(f"  velocidades {j(cfg.get('vel'))} rad/s, aceleración {j(cfg.get('acel'))} rad/s^2, "
        f"recorrido: centro {j(cfg.get('centro'))}, amplitud {j(cfg.get('amp'))} rad (pan tilt)")
    vels = g.vels()
    rk = g.ranking()
    out("")
    out("  Ranking (costo = (peor jrel + jrel medio) / 2; jrel = J / J sin PI; < 1 es mejor):")
    cab = "  " + f"{'#':>3}  {'candidato':42s} {'costo':>7} " + "".join(f"  v={v:<5g}" for v in vels)
    out(cab)
    marcas = {}
    if g.firmware:
        marcas[g.firmware] = "  <- firmware"
    marcas[(g.eje, 0.0, 0.0, None, None)] = "  <- sin PI"
    for i, k in enumerate(rk[:20]):
        n = len(g.costos[k])
        out("  " + f"{i + 1:>3}  {texto_cand(k):42s} {g.costo(k):7.3f} "
            + "".join(f"  {g.jr(k, v):7.3f}" for v in vels)
            + (f"  ({n} veces)" if n > 1 else "") + marcas.get(k, ""))
    if len(rk) > 20:
        out(f"  ... ({len(rk) - 20} más)")
    for k, m in marcas.items():
        if k in g.costos and rk.index(k) >= 20:
            out(f"  {rk.index(k) + 1:>3}  {texto_cand(k):42s} {g.costo(k):7.3f}{m}")

    out("")
    out("  El mejor a cada velocidad:")
    for v in vels:
        kv = min(g.costos, key=lambda k: g.jr(k, v) if np.isfinite(g.jr(k, v)) else math.inf)
        out(f"    v={v:<5g}: {texto_cand(kv):42s} jrel {g.jr(kv, v):.3f}   (el mejor global da {g.jr(rk[0], v):.3f})")

    out("")
    out("  Métricas del ensayo (mrad, promedio de ida y vuelta):")
    out(f"    {'':14s}{'v':>6} {'rms':>7} {'pico':>7} {'desfase':>8} {'sobrep.':>8} {'t_as ms':>8} "
        f"{'e_fin':>7} {'J':>7}")
    for nombre, k in seleccion(g).items():
        for v in vels:
            m = metricas_medias(g, k, v)
            if m is None:
                continue
            nota = f"  {m['inestables']} desbocados" if m["inestables"] else ""
            out(f"    {ETIQUETA[nombre][:14]:14s}{v:6g} {m['rms']:7.3f} {m['pico']:7.3f} {m['desfase']:8.3f} "
                f"{m['sobrepaso']:8.3f} {m['t_as']:8.0f} {m['e_fin']:7.3f} {m['J']:7.3f}{nota}")
    if g.it:
        out("")
        out("  Búsqueda automática:")
        for d in g.it:
            out(f"    iteración {d['it']:2d}: kp={d['kp']:<8.4g} ki={d['ki']:<8.4g} factor {d['f']:.3f} "
                f"costo {d['costo']:.3f}")
    for d in g.rep:
        out(f"  Repetición de kp={d['kp']:g} ki={d['ki']:g}: costo {d['c1']:.3f} -> {d['c2']:.3f} "
            f"(diferencia {abs(d['c2'] - d['c1']):.3f}: diferencias de costo menores que esto son ruido)")
    mejor = rk[0]
    out("")
    if mejor[3] is None:
        out("  CONCLUSIÓN: ningún PI ensayado mejora el seguimiento respecto de no corregir.")
    else:
        out(f"  CONCLUSIÓN: para config.h:  KP {mejor[1]:g}   KI {mejor[2]:g}   TAU_CORRECCION {mejor[3]:g}"
            f"   (antiwindup {mejor[4]:g} micropasos)  -> costo {g.costo(mejor):.3f}")
        if g.firmware in g.costos:
            out(f"              el firmware actual da costo {g.costo(g.firmware):.3f}")


def seleccion(g):
    sel = {}
    base = (g.eje, 0.0, 0.0, None, None)
    if base in g.costos:
        sel["base"] = base
    if g.firmware in g.costos:
        sel["firmware"] = g.firmware
    mejor = g.ranking()[0]
    if mejor not in sel.values():
        sel["mejor"] = mejor
    return sel


# ------------------------------------------------------------------------------------------------
# Figuras
def estilo(ax):
    ax.tick_params(colors=TINTA2, labelsize=8)
    for lado in ("top", "right"):
        ax.spines[lado].set_visible(False)
    for lado in ("left", "bottom"):
        ax.spines[lado].set_color(GRILLA)
    ax.grid(True, color=GRILLA, linewidth=0.6)
    ax.set_axisbelow(True)


def figura_mapa(g, ruta):
    """Heatmap kp x ki del costo y de jrel a cada velocidad (solo candidatos con el tau/aw más usado)."""
    import matplotlib.pyplot as plt

    if not g.grilla:
        return False  # sin comando g no hay grilla
    kps, kis, tau, aw = g.grilla
    tau_aw = (round(tau, 6), round(aw, 4))
    kps = [round(x, 6) for x in kps]
    kis = [round(x, 6) for x in kis]
    ks = [k for k in g.costos if (k[3] is None or (k[3], k[4]) == tau_aw) and k[1] in kps and k[2] in kis]
    if len(kps) < 2 or len(kis) < 2:
        return False
    vels = g.vels()
    paneles = [("costo", None)] + [(f"jrel a v = {v:g} rad/s", v) for v in vels]
    n = len(paneles)
    cols = min(3, n)
    filas = math.ceil(n / cols)
    fig, axs = plt.subplots(filas, cols, figsize=(4.2 * cols, 3.6 * filas), squeeze=False)
    valores = []
    for titulo, v in paneles:
        Z = np.full((len(kps), len(kis)), np.nan)
        for k in ks:
            Z[kps.index(k[1]), kis.index(k[2])] = g.costo(k) if v is None else g.jr(k, v)
        valores.append(Z)
    finitos = np.concatenate([Z[np.isfinite(Z)] for Z in valores])
    vmax = max(1.0, float(np.percentile(finitos, 95))) if finitos.size else 1.0
    vmin = float(finitos.min()) if finitos.size else 0.0
    for idx, ((titulo, v), Z) in enumerate(zip(paneles, valores)):
        ax = axs[idx // cols][idx % cols]
        im = ax.imshow(np.where(np.isfinite(Z), Z, np.nan), cmap="Blues_r", vmin=vmin, vmax=vmax,
                       origin="lower", aspect="auto")
        best = np.unravel_index(np.nanargmin(np.where(np.isfinite(Z), Z, np.inf)), Z.shape) if np.isfinite(Z).any() else None
        for a in range(len(kps)):
            for b in range(len(kis)):
                z = Z[a, b]
                txt = "—" if np.isnan(z) else ("∞" if np.isinf(z) else f"{z:.2f}")
                claro = np.isfinite(z) and z < vmin + 0.45 * (vmax - vmin)
                peso = "bold" if best is not None and (a, b) == tuple(best) else "normal"
                ax.text(b, a, txt, ha="center", va="center", fontsize=7.5, fontweight=peso,
                        color="white" if claro else TINTA)
        ax.set_xticks(range(len(kis)), [f"{x:g}" for x in kis])
        ax.set_yticks(range(len(kps)), [f"{x:g}" for x in kps])
        ax.set_xlabel("ki (1/s)", fontsize=8, color=TINTA2)
        ax.set_ylabel("kp", fontsize=8, color=TINTA2)
        ax.set_title(titulo, fontsize=9, color=TINTA, loc="left")
        ax.tick_params(colors=TINTA2, labelsize=7.5)
        for s in ax.spines.values():
            s.set_visible(False)
    for idx in range(n, filas * cols):
        axs[idx // cols][idx % cols].axis("off")
    fig.colorbar(im, ax=axs.ravel().tolist(), shrink=0.8, label="relativo a sin PI (< 1 es mejor; más oscuro es mejor)")
    fig.suptitle(f"{NOMBRE[g.eje]}: grilla kp x ki (tau = {tau_aw[0]:g} s, aw = {tau_aw[1]:g} micropasos); "
                 f"en negrita, el mejor de cada panel; ∞ = se desbocó", fontsize=10, color=TINTA, x=0.01, ha="left")
    fig.savefig(ruta, dpi=130)
    plt.close(fig)
    return True


def figura_busqueda(g, ruta):
    import matplotlib.pyplot as plt

    ks = [k for k in g.costos if k[3] is not None and k[1] > 0 and k[2] > 0]
    if len(ks) < 3:
        return False
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.4))
    c = np.array([g.costo(k) for k in ks])
    fin = np.isfinite(c)
    x, y = np.array([k[2] for k in ks]), np.array([k[1] for k in ks])
    vmax = max(1.0, float(np.percentile(c[fin], 95))) if fin.any() else 1.0
    sc = ax1.scatter(x[fin], y[fin], c=c[fin], cmap="Blues_r", vmin=float(c[fin].min()) if fin.any() else 0,
                     vmax=vmax, s=60, edgecolors="white", linewidths=1.5, zorder=3)
    if (~fin).any():
        ax1.scatter(x[~fin], y[~fin], marker="x", color=TINTA2, s=40, zorder=3)
    if g.it:
        px = [d["ki"] for d in g.it]
        py = [d["kp"] for d in g.it]
        ax1.plot(px, py, color=TINTA, linewidth=1.2, zorder=4)
        ax1.annotate("fin", (px[-1], py[-1]), xytext=(-22, 8), textcoords="offset points", fontsize=8, color=TINTA)
    mejor = g.ranking()[0]
    if mejor[3] is not None:
        ax1.scatter([mejor[2]], [mejor[1]], s=180, facecolors="none", edgecolors=TINTA, linewidths=1.5, zorder=5)
        ax1.annotate(f"mejor: kp={mejor[1]:g}, ki={mejor[2]:g}", (mejor[2], mejor[1]), xytext=(8, -14),
                     textcoords="offset points", fontsize=8, color=TINTA)
    from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter

    ax1.set_xscale("log")
    ax1.set_yscale("log")
    for eje in (ax1.xaxis, ax1.yaxis):
        eje.set_major_locator(LogLocator(subs=(1, 2, 5)))
        eje.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
        eje.set_minor_formatter(NullFormatter())
    ax1.set_xlabel("ki (1/s)", fontsize=8, color=TINTA2)
    ax1.set_ylabel("kp", fontsize=8, color=TINTA2)
    ax1.set_title("candidatos (color = costo, más oscuro es mejor; × = se desbocó)", fontsize=9, color=TINTA, loc="left")
    estilo(ax1)
    fig.colorbar(sc, ax=ax1, label="costo")

    orden = [k for k in g.orden if k[3] is not None]
    cs = [g.costos[k][0] for k in orden]
    acum = np.minimum.accumulate([v if np.isfinite(v) else np.inf for v in cs])
    ax2.plot(range(1, len(cs) + 1), [v if np.isfinite(v) else np.nan for v in cs], "o", color=COLOR["base"],
             markersize=4, label="candidato")
    ax2.plot(range(1, len(cs) + 1), acum, color=TINTA, linewidth=2, label="mejor hasta ahí")
    ax2.axhline(1.0, color=TINTA2, linewidth=1, linestyle="--")
    ax2.text(1, 1.0, "sin PI", fontsize=8, color=TINTA2, va="bottom")
    ax2.set_xlabel("candidato medido (en orden)", fontsize=8, color=TINTA2)
    ax2.set_ylabel("costo", fontsize=8, color=TINTA2)
    ax2.set_title("convergencia", fontsize=9, color=TINTA, loc="left")
    fin_cs = [v for v in cs if np.isfinite(v)]
    if fin_cs:
        ax2.set_ylim(0, max(1.2, float(np.percentile(fin_cs, 95)) * 1.1))
    ax2.legend(fontsize=8, frameon=False)
    estilo(ax2)
    fig.suptitle(f"{NOMBRE[g.eje]}: búsqueda de constantes", fontsize=10, color=TINTA, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(ruta, dpi=130)
    plt.close(fig)
    return True


def serie(cap, e, d):
    """Error dir*(q_cmd - q_enc) en mrad del sentido d del ensayo e: movimiento + asentamiento."""
    t, err, t_fin_mov = [], [], None
    offset = 0
    for sid in e["segs"]:
        s = cap.segs.get(sid)
        if not s or not s["medir"] or s["dir"] != d:
            continue
        filas = cap.muestras.get(sid, [])
        if not filas:
            continue
        for f in filas:
            t.append(offset + f[0])
            err.append(d * (f[2] - f[3]) / 1000.0)
        if s["etiqueta"] == "mov":
            t_fin_mov = offset + filas[-1][0] + 1
            offset = t_fin_mov
    return np.array(t), np.array(err), t_fin_mov


def figura_respuesta(g, ruta):
    import matplotlib.pyplot as plt

    sel = seleccion(g)
    vels = g.vels()
    if not vels:
        return False
    # último ensayo con muestras de cada (candidato, velocidad)
    elegido = {}
    for cap, e in g.ensayos:
        k = clave(e)
        for nombre, ks in sel.items():
            if k == ks and any(cap.muestras.get(s) for s in e["segs"]):
                elegido[(nombre, e["vel"])] = (cap, e)
    if not elegido:
        return False
    fig, axs = plt.subplots(len(vels), 2, figsize=(11, 2.4 * len(vels) + 0.6), squeeze=False, sharex="row")
    for a, v in enumerate(vels):
        for b, d in enumerate((1, -1)):
            ax = axs[a][b]
            t_fin = None
            for nombre in ("base", "firmware", "mejor"):
                if (nombre, v) not in elegido:
                    continue
                cap, e = elegido[(nombre, v)]
                t, err, tf = serie(cap, e, d)
                if t.size:
                    k = sel[nombre]
                    lab = ETIQUETA[nombre] + ("" if k[3] is None else f" (kp={k[1]:g}, ki={k[2]:g})")
                    ax.plot(t, err, color=COLOR[nombre], linewidth=1.5, label=lab)
                    t_fin = tf if tf is not None else t_fin
            if t_fin is not None:
                ax.axvline(t_fin, color=TINTA2, linewidth=1, linestyle="--")
                ax.text(t_fin, 1, " se detiene", transform=ax.get_xaxis_transform(), fontsize=7, color=TINTA2,
                        va="top")
            ax.axhline(0, color=TINTA2, linewidth=0.8)
            ax.set_title(f"v = {v:g} rad/s, {'ida' if d > 0 else 'vuelta'}", fontsize=9, color=TINTA, loc="left")
            ax.set_ylabel("error (mrad)", fontsize=8, color=TINTA2)
            estilo(ax)
    for ax in axs[-1]:
        ax.set_xlabel("tiempo desde el inicio del movimiento (ms)", fontsize=8, color=TINTA2)
    manejadores, etiquetas = [], []
    for ax in axs.ravel():
        for h, l in zip(*ax.get_legend_handles_labels()):
            if l not in etiquetas:
                manejadores.append(h)
                etiquetas.append(l)
    fig.legend(manejadores, etiquetas, loc="upper right", ncol=len(etiquetas), fontsize=8, frameon=False)
    fig.suptitle(f"{NOMBRE[g.eje]}: error q_cmd - q_enc (> 0: el encoder va atrasado)", fontsize=10, color=TINTA,
                 x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(ruta, dpi=130)
    plt.close(fig)
    return True


# ------------------------------------------------------------------------------------------------
def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8")  # consola de Windows
    except AttributeError:
        pass
    base = os.path.dirname(os.path.abspath(__file__))
    args = sys.argv[1:] or [os.path.join(base, "datos")]
    rutas = []
    for a in args:
        rutas += sorted(glob.glob(os.path.join(a, "*.csv"))) if os.path.isdir(a) else [a]
    if not rutas:
        print("No hay capturas (.csv). Primero: python calibrar.py COM5 \"g 0\"")
        sys.exit(1)
    carpeta = os.path.dirname(os.path.abspath(rutas[0]))
    salida_dir = os.path.join(carpeta, "analisis")
    os.makedirs(salida_dir, exist_ok=True)

    capturas = [Captura(r) for r in rutas]
    out(f"{len(rutas)} capturas: " + ", ".join(os.path.basename(r) for r in rutas))
    grupos = agrupar(capturas)
    if not grupos:
        print("Las capturas no tienen candidatos terminados (líneas C).")
        sys.exit(1)
    import matplotlib

    matplotlib.use("Agg")
    por_eje = defaultdict(int)
    figuras = []
    for g in sorted(grupos, key=lambda g: (g.eje, -len(g.costos))):
        resumen(g)
        por_eje[g.eje] += 1
        sufijo = NOMBRE[g.eje] + ("" if por_eje[g.eje] == 1 else f"_config{por_eje[g.eje]}")
        for nombre, fn in (("mapa", figura_mapa), ("busqueda", figura_busqueda), ("respuesta", figura_respuesta)):
            ruta = os.path.join(salida_dir, f"{nombre}_{sufijo}.png")
            if fn(g, ruta):
                figuras.append(ruta)
    with open(os.path.join(salida_dir, "resumen.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(salida) + "\n")
    print()
    print("Escrito en", salida_dir)
    for r in figuras:
        print("  ", os.path.basename(r))


if __name__ == "__main__":
    main()
