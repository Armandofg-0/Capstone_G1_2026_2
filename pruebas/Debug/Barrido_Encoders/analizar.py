"""Analiza las capturas del barrido de encoders (capturar.py).

Uso:
    python analizar.py [carpeta]        (por defecto, datos/)

Toma la captura más reciente de cada prueba (estatico, barrido_pan/tilt, continuo_pan/tilt) y
escribe en <carpeta>/analisis/ un resumen en texto y dos figuras.

Cómo se trata cada muestra (eje i):
  - cuentas desenvueltas c = 4096 * vueltas + raw (solo lecturas sin error I2C)
  - residuo r = c - c_ref - signo_enc * k * pasos, con k = cuentas por micropaso del motor.
    En grados del eje: e = signo_enc * r * 360 / 4096 / relacion. e > 0: el encoder va por
    delante de los pasos.
  - lectura suelta mala: se aleja más de UMBRAL_GLITCH cuentas de la mediana de sus 5 vecinas
  - hueco: más de HUECO_US entre dos muestras (el firmware se trabó). Si el residuo cambia más de
    UMBRAL_SALTO cuentas a través de un hueco, el motor perdió pasos ahí: se descuenta ese salto
    (residuo corregido rc) y se informa como pérdida.
Requiere numpy y matplotlib.
"""
import glob
import os
import sys

import numpy as np

UMBRAL_GLITCH = 30   # cuentas
UMBRAL_SALTO = 16    # cuentas (~6 micropasos)
HUECO_US = 3000
TRAS_HUECO = 50      # muestras descartadas después de un hueco
PRUEBAS = ["estatico", "barrido_pan", "barrido_tilt", "continuo_pan", "continuo_tilt"]
NOMBRE = ["PAN", "TILT"]
AZUL, NARANJA = "#257de0", "#f47230"

salida = []


def out(texto=""):
    print(texto)
    salida.append(texto)


# ------------------------------------------------------------------------------------------------
# Carga
def cargar(ruta):
    cfg, refs, bloques = {}, [], []
    t, pasos, raw, err, corr = [], [], [], [], []
    with open(ruta, encoding="utf-8", errors="replace") as f:
        for linea in f:
            c = linea.strip("\x00\r\n ").split(",")  # a veces llegan bytes nulos al inicio
            try:
                if c[0] == "M" and len(c) in (8, 9):
                    v = [int(x) for x in c[1:]]
                    t.append(v[0])
                    pasos.append((v[1], v[4]))
                    raw.append((v[2], v[5]))
                    err.append((v[3], v[6]))
                    corr.append((0, v[7] if len(v) > 7 else 0))  # centésimas de cuenta restadas por el firmware
                elif c[0] == "CFG":
                    cfg[int(c[1])] = dict(rel=float(c[2]), micro=int(c[3]), pv=float(c[4]), sdir=int(c[5]),
                                          senc=int(c[6]), cero=int(c[7]), rad=float(c[10]))
                elif c[0] == "REF":
                    refs.append(dict(n=len(t), q=(float(c[1]), float(c[2])), c=(int(c[3]), int(c[4]))))
                elif c[0] == "B":
                    bloques.append(dict(ini=len(t), tipo=c[1], eje=int(c[2]), idx=int(c[3]), sentido=int(c[4]),
                                        extra=float(c[5])))
            except (ValueError, IndexError):
                continue  # línea cortada
    t = np.array(t, dtype=np.int64)
    tt = np.concatenate([[0], np.cumsum(np.diff(t) % 2**32)]) if len(t) else t
    for k, b in enumerate(bloques):
        b["fin"] = bloques[k + 1]["ini"] if k + 1 < len(bloques) else len(t)
    return dict(ruta=ruta, cfg=cfg, refs=refs, bloques=bloques, tt=tt, pasos=np.array(pasos, dtype=np.int64),
                raw=np.array(raw, dtype=np.int64), err=np.array(err, dtype=np.int64),
                corr=np.array(corr, dtype=float).reshape(-1, 2) / 100.0)


def mediana_movil(x, w):
    from numpy.lib.stride_tricks import sliding_window_view
    return np.median(sliding_window_view(np.pad(x, w // 2, mode="edge"), w), axis=1)


def media_movil(x, w):
    k = np.ones(w) / w
    return np.convolve(np.pad(x, w // 2, mode="edge"), k, mode="valid")


def preparar(d, i, corregir=True):
    """Residuo, lecturas malas, huecos y pérdidas de pasos del eje i. Con corregir, se resta la
    corrección que aplicó el firmware (columna corr de las líneas M; 0 si no la hay)."""
    cfg = d["cfg"][i]
    ref = d["refs"][0]
    n = len(d["tt"])
    k = 4096.0 / (cfg["pv"] * cfg["micro"])
    f = 360.0 / 4096.0 / cfg["rel"]  # grados del eje por cuenta
    ok = (d["err"][:, i] == 0) & (d["raw"][:, i] >= 0)
    idx = np.flatnonzero(ok)
    c = np.full(n, np.nan)
    r = np.full(n, np.nan)
    glitch = np.zeros(n, bool)
    if len(idx):
        rv = d["raw"][idx, i]
        dd = np.diff(rv)
        cc = 4096 * np.concatenate([[0], np.cumsum((dd < -2048).astype(np.int64) - (dd > 2048))]) + rv
        esperado = ref["c"][i] + cfg["senc"] * k * d["pasos"][idx, i]
        cc = cc + 4096 * np.round(np.median((esperado - cc)[:50]) / 4096)
        if corregir:
            # La corrección en la referencia es un desplazamiento constante: se quita su valor ahí.
            cc = cc - d["corr"][idx, i] + d["corr"][idx[0], i]
        c[idx] = cc
        r[idx] = cc - esperado
        glitch[idx] = np.abs(r[idx] - mediana_movil(r[idx], 5)) > UMBRAL_GLITCH
    # Huecos y pérdidas de pasos a través de ellos. Tras un hueco el firmware dispara de golpe los
    # pasos atrasados y el eje oscila: las primeras TRAS_HUECO muestras no se usan.
    hueco = np.concatenate([[False], np.diff(d["tt"]) > HUECO_US])
    seg = np.cumsum(hueco)
    tras = np.zeros(n, bool)
    for h in np.flatnonzero(hueco):
        tras[h:h + TRAS_HUECO] = True
    buenos = ok & ~glitch & ~tras
    corr = np.zeros(n)
    saltos = []
    for s in range(1, int(seg.max(initial=0)) + 1):
        ia = np.flatnonzero(buenos & (seg == s - 1))[-20:]
        ib = np.flatnonzero(buenos & (seg == s))[:20]
        if len(ia) < 5 or len(ib) < 5:
            continue
        j = np.median(r[ib]) - np.median(r[ia])
        if abs(j) > UMBRAL_SALTO:
            saltos.append((ib[0], j))
            corr[ib[0]:] += j
    rc = r - corr

    # Saltos persistentes SIN hueco: medianas de tramos de 50 muestras buenas dentro de un segmento
    sin_hueco = 0
    for s in range(int(seg.max(initial=0)) + 1):
        v = rc[buenos & (seg == s)]
        m = [np.median(v[a:a + 50]) for a in range(0, len(v) - 49, 50)]
        sin_hueco += int(np.sum(np.abs(np.diff(m)) > 40)) if len(m) > 1 else 0

    q = np.degrees(ref["q"][i] + d["pasos"][:, i] * cfg["rad"])
    return dict(cfg=cfg, k=k, f=f, ok=ok, glitch=glitch, buenos=buenos, c=c, r=r, rc=rc, seg=seg,
                e=cfg["senc"] * rc * f, q=q, saltos=saltos, sin_hueco=sin_hueco,
                huecos=np.flatnonzero(hueco))


def bloques(d, tipo, eje=None):
    return [b for b in d["bloques"] if b["tipo"] == tipo and (eje is None or b["eje"] == eje)]


def resumen_eventos(d, i, s, rango=None):
    sl = slice(*rango) if rango else slice(None)
    n = len(d["tt"][sl])
    errs = int(np.sum(~s["ok"][sl]))
    gl = int(np.sum(s["glitch"][sl]))
    lo, hi = rango if rango else (0, len(d["tt"]))
    hs = [h for h in s["huecos"] if lo <= h < hi]
    durs = np.diff(d["tt"])[np.array(hs, dtype=int) - 1] / 1000 if hs else np.array([])
    perdidas = [(a, j) for a, j in s["saltos"] if lo <= a < hi]
    texto = (f"{n} muestras, {errs} errores I2C ({100 * errs / max(n, 1):.3f} %), {gl} lecturas sueltas malas, "
             f"{len(hs)} huecos")
    if len(durs):
        texto += f" ({durs.min():.0f}-{durs.max():.0f} ms)"
    if perdidas:
        mp = [j / s["k"] for _, j in perdidas]
        texto += f", {len(perdidas)} pérdidas de pasos (micropasos: {', '.join(f'{x:+.0f}' for x in mp)})"
    return texto


# ------------------------------------------------------------------------------------------------
# Pruebas
def analizar_estatico(d):
    out("== ESTÁTICO (5 s drivers encendidos, 5 s apagados)")
    for i in range(2):
        s = preparar(d, i)
        out(f"  {NOMBRE[i]}: {resumen_eventos(d, i, s)}")
        medias = {}
        for tipo in ("estatico_on", "estatico_off"):
            for b in bloques(d, tipo):
                # Los primeros 200 ms el eje se acomoda al cambiar la corriente: se informan aparte.
                a = b["ini"] + 200
                c0 = s["c"][b["ini"]:a][s["buenos"][b["ini"]:a]]
                if len(c0) and np.ptp(c0) > 2:
                    out(f"    {tipo:13s} primeros 200 ms: el eje se movió {np.ptp(c0):.0f} cuentas = "
                        f"{np.ptp(c0) * s['f']:.2f}° (de {c0[0]:.0f} a {c0[-1]:.0f}); se excluye del ruido")
                c = s["c"][a:b["fin"]][s["buenos"][a:b["fin"]]]
                if len(c) < 100:
                    continue
                std, p2p = c.std(ddof=1), c.max() - c.min()
                bits = min(12.0, 12 - np.log2(max(std, 1e-9) / (1 / np.sqrt(12))))
                deriva = c[-1000:].mean() - c[:1000].mean()
                medias[tipo] = c.mean()
                out(f"    {tipo:13s} desv {std:.3f} cuentas = {std * s['f'] * 3600:.1f}\" del eje | pico a pico "
                    f"{p2p:.0f} cuentas = {p2p * s['f']:.4f}° | {len(np.unique(c))} valores distintos | "
                    f"{bits:.1f} bits efectivos | deriva {deriva:+.2f} cuentas")
        if len(medias) == 2:
            dm = medias["estatico_off"] - medias["estatico_on"]
            out(f"    al apagar los drivers el eje se movió {dm:+.1f} cuentas = {s['cfg']['senc'] * dm * s['f']:+.3f}° "
                f"({dm / s['k']:+.1f} micropasos)")
    out(f"  (1 cuenta = 360/4096 = 0.0879° del motor; 1 micropaso = {4096 / 1600:.2f} cuentas)")
    out()


def analizar_puntos(d, i):
    s = preparar(d, i)
    out(f"== BARRIDO GRADO A GRADO {NOMBRE[i]}")
    if np.any(d["corr"][:, i]):
        out("  (con la corrección del firmware, correccion_tilt.h)")
    out(f"  {resumen_eventos(d, i, s)}")
    out(f"  pérdidas fuera de los puntos: "
        f"{sum(1 for a, _ in s['saltos'] if not any(b['ini'] <= a < b['fin'] for b in bloques(d, 'punto', i)))}"
        f" | saltos persistentes sin hueco: {s['sin_hueco']}")
    pts = []
    for b in bloques(d, "punto", i):
        sl = slice(b["ini"], b["fin"])
        m = s["buenos"][sl]
        if m.sum() < 20:
            continue
        c = s["c"][sl][m]
        pts.append(dict(idx=b["idx"], sentido=b["sentido"], q=s["q"][b["ini"]], e=s["e"][sl][m].mean(),
                        std=c.std(ddof=1), p2p=c.max() - c.min(), malas=int((~s["buenos"][sl]).sum()),
                        theta=(c.mean() % 4096) * 2 * np.pi / 4096))
    if not pts:
        out("  sin puntos")
        return None
    std = np.array([p["std"] for p in pts])
    p2p = np.array([p["p2p"] for p in pts])
    out(f"  ruido por punto ({len(pts)} puntos, {MUESTRAS(d)} lecturas c/u): desv mediana {np.median(std):.3f} "
        f"cuentas, máx {std.max():.3f} | pico a pico mediano {np.median(p2p):.0f}, máx {p2p.max():.0f} cuentas "
        f"| {sum(p['malas'] > 0 for p in pts)} puntos con lecturas descartadas")

    q = np.array([p["q"] for p in pts])
    e = np.array([p["e"] for p in pts])
    e0 = e - e.mean()
    out(f"  error del encoder respecto de los pasos: pico a pico {np.ptp(e) * 3600:.0f}\" = {np.ptp(e):.3f}° del eje "
        f"= {np.ptp(e) / s['f']:.1f} cuentas, rms {e0.std() * 3600:.0f}\"")

    # Encoder y pasos miden el mismo eje (el del motor): sin pérdidas, el error no tiene pendiente y es
    # periódico en la vuelta del motor (excentricidad e inclinación del imán). Se ajustan armónicos de
    # la vuelta del motor; con menos de 1,5 vueltas de recorrido, solo los dos primeros.
    vueltas = np.ptp(q) * s["cfg"]["rel"] / 360
    nh = 4 if vueltas >= 1.5 else 2
    th = np.array([p["theta"] for p in pts])
    modelo = lambda t: np.column_stack([np.ones_like(t)] + [f(h * t) for h in range(1, nh + 1)
                                                              for f in (np.cos, np.sin)])
    coef = np.linalg.lstsq(modelo(th), e, rcond=None)[0]
    resto = e - modelo(th) @ coef
    amps = [np.hypot(coef[2 * h - 1], coef[2 * h]) / s["f"] for h in range(1, nh + 1)]
    out(f"  armónicos por vuelta del motor ({vueltas:.2f} vueltas recorridas): "
        + ", ".join(f"{h}°: {a:.1f} cuentas ({a * 360 / 4096:.2f}° del motor)" for h, a in enumerate(amps, 1)))
    out(f"  lo que no explican: rms {resto.std() * 3600:.0f}\", máx {np.abs(resto).max() * 3600:.0f}\" del eje "
        f"({np.abs(resto).max() / s['f']:.1f} cuentas)")

    ida = {p["idx"]: p["e"] for p in pts if p["sentido"] > 0}
    vuelta = {p["idx"]: p["e"] for p in pts if p["sentido"] < 0}
    comunes = sorted(set(ida) & set(vuelta))
    h = np.array([ida[k] - vuelta[k] for k in comunes])
    out(f"  histéresis estática (ida - vuelta, {len(comunes)} puntos): media {h.mean() * 3600:+.0f}\" "
        f"({h.mean() / s['f']:+.1f} cuentas = {h.mean() / s['f'] / s['k']:+.1f} micropasos), máx |h| "
        f"{np.abs(h).max():.4f}°")
    out()
    return dict(s=s, pts=pts, media=e.mean(), histeresis=h.mean())


def MUESTRAS(d):
    b = bloques(d, "punto")
    return int(np.median([x["fin"] - x["ini"] for x in b])) if b else 0


def analizar_continuo(d, i, hist_estatica):
    s = preparar(d, i)
    out(f"== BARRIDO CONTINUO {NOMBRE[i]}")
    if np.any(d["corr"][:, i]):
        out("  (con la corrección del firmware, correccion_tilt.h)")
    out(f"  {resumen_eventos(d, i, s)}")
    out(f"  saltos persistentes sin hueco: {s['sin_hueco']}")
    curvas = {}
    for b in bloques(d, "continuo", i):
        sl = slice(b["ini"], b["fin"])
        m = s["buenos"][sl]
        q, e, seg = s["q"][sl][m], s["e"][sl][m], s["seg"][sl][m]
        # Ruido en movimiento: residuo menos su media móvil de 21 muestras, por segmento
        hp = np.concatenate([(e[seg == g] - media_movil(e[seg == g], 21))[10:-10] for g in np.unique(seg)
                             if np.sum(seg == g) > 60])
        curvas[(b["extra"], b["sentido"])] = dict(q=q, e=e, p=d["pasos"][sl, i][m], hp=hp, seg=seg,
                                                   rango=(b["ini"], b["fin"]))
    for v in sorted({k[0] for k in curvas}):
        sub, baj = curvas.get((v, 1)), curvas.get((v, -1))
        if not sub or not baj:
            continue
        linea = f"  {v:4.0f}°/s:"
        for nombre, cv in (("subida", sub), ("bajada", baj)):
            linea += f" {nombre}: ruido {cv['hp'].std() / s['f']:.2f} cuentas rms |"
        # Diferencia subida - bajada en las mismas posiciones (bins de 32 micropasos)
        bins = np.arange(min(sub["p"].min(), baj["p"].min()), max(sub["p"].max(), baj["p"].max()) + 32, 32)
        ms = binned(sub["p"], sub["e"], bins)
        mb = binned(baj["p"], baj["e"], bins)
        ok = ~np.isnan(ms) & ~np.isnan(mb)
        dif = np.mean(ms[ok] - mb[ok])
        atraso = -(dif - (hist_estatica or 0.0)) / 2
        linea += (f" subida-bajada {dif * 3600:+.0f}\" -> atraso {atraso * 3600:+.0f}\" del eje"
                  f" = {atraso / v * 1000:.2f} ms de latencia")
        out(linea)
        for nombre, cv in (("subida", sub), ("bajada", baj)):
            ev = resumen_eventos(d, i, s, cv["rango"])
            if ", 0 huecos" not in ev:
                out(f"         {nombre}: {ev}")
    if hist_estatica is not None:
        out(f"  (la latencia descuenta la histéresis estática del barrido grado a grado: {hist_estatica * 3600:+.0f}\")")

    # Error periódico del micropaso (5°/s: el más fino), contra la posición en micropasos
    lentos = [cv for (v, _), cv in curvas.items() if v == min(k[0] for k in curvas)] if curvas else []
    amps = {8: [], 32: []}
    for cv in lentos:
        p = cv["p"].astype(float)
        x = (cv["q"] - cv["q"].mean()) / (np.ptp(cv["q"]) or 1)
        cols = [x ** g for g in range(8)]
        for per in (32, 8):
            cols += [np.cos(2 * np.pi * p / per), np.sin(2 * np.pi * p / per)]
        coef = np.linalg.lstsq(np.column_stack(cols), cv["e"], rcond=None)[0]
        amps[32].append(np.hypot(coef[8], coef[9]))
        amps[8].append(np.hypot(coef[10], coef[11]))
    if lentos:
        out(f"  error periódico a 5°/s: ciclo eléctrico (4 pasos enteros) {np.mean(amps[32]) / s['f']:.2f} cuentas, "
            f"paso entero {np.mean(amps[8]) / s['f']:.2f} cuentas de amplitud")
    out()
    return dict(s=s, curvas=curvas)


def binned(x, y, bins):
    k = np.digitize(x, bins)
    res = np.full(len(bins) + 1, np.nan)
    for j in np.unique(k):
        res[j] = y[k == j].mean()
    return res


# ------------------------------------------------------------------------------------------------
# Figuras
def estilo(ax):
    for lado in ("top", "right"):
        ax.spines[lado].set_visible(False)
    for lado in ("left", "bottom"):
        ax.spines[lado].set_color("#9c9c9c")
    ax.tick_params(colors="#555555", labelsize=8)
    ax.grid(True, color="#e6e6e6", linewidth=0.6)
    ax.set_axisbelow(True)


def figura_puntos(res, ruta):
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(2, 1, figsize=(8, 6), constrained_layout=True)
    for i, ax in enumerate(axs):
        estilo(ax)
        r = res.get(i)
        if not r:
            ax.set_visible(False)
            continue
        for sentido, color, nombre in ((1, AZUL, "ida"), (-1, NARANJA, "vuelta")):
            p = sorted((x for x in r["pts"] if x["sentido"] == sentido), key=lambda x: x["q"])
            q = np.array([x["q"] for x in p])
            ax.plot(q, (np.array([x["e"] for x in p]) - r["media"]) * 3600, color=color, linewidth=1.5,
                    marker="o", markersize=3, label=nombre)
        ax.set_title(f"{NOMBRE[i]}: error del encoder respecto de los pasos (barrido grado a grado)", fontsize=10,
                     loc="left", color="#222222")
        ax.set_ylabel("error (\" del eje)", fontsize=9)
        ax.legend(frameon=False, fontsize=8)
    axs[-1].set_xlabel("ángulo del eje según los pasos (°)", fontsize=9)
    fig.savefig(ruta, dpi=150)
    plt.close(fig)


def figura_continuo(res, ruta):
    import matplotlib.pyplot as plt
    vels = sorted({k[0] for r in res.values() if r for k in r["curvas"]})
    if not vels:
        return
    fig, axs = plt.subplots(2, len(vels), figsize=(4 * len(vels), 6), constrained_layout=True, squeeze=False)
    for i in range(2):
        r = res.get(i)
        if r:
            # El nivel absoluto arrastra las pérdidas de la prueba anterior: se centra en la mediana.
            centro = np.median(np.concatenate([cv["e"] for cv in r["curvas"].values()]))
        for j, v in enumerate(vels):
            ax = axs[i][j]
            estilo(ax)
            if not r:
                ax.set_visible(False)
                continue
            for sentido, color, nombre in ((1, AZUL, "subida"), (-1, NARANJA, "bajada")):
                cv = r["curvas"].get((v, sentido))
                if cv:
                    paso = max(1, len(cv["q"]) // 3000)
                    x, y, sg = cv["q"][::paso], (cv["e"][::paso] - centro) * 3600, cv["seg"][::paso]
                    y[np.flatnonzero(np.diff(sg)) + 1] = np.nan  # sin unir a través de los huecos
                    ax.plot(x, y, color=color, linewidth=1, label=nombre)
            ax.set_title(f"{NOMBRE[i]} a {v:.0f}°/s", fontsize=10, loc="left", color="#222222")
            if j == 0:
                ax.set_ylabel("error (\" del eje, pérdidas descontadas)", fontsize=9)
            if i == 1:
                ax.set_xlabel("ángulo según los pasos (°)", fontsize=9)
            ax.legend(frameon=False, fontsize=8)
    fig.savefig(ruta, dpi=150)
    plt.close(fig)


# ------------------------------------------------------------------------------------------------
def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    carpeta = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "datos")
    archivos = {}
    for prueba in PRUEBAS:
        lista = sorted(glob.glob(os.path.join(carpeta, f"*_{prueba}.csv")))
        if lista:
            archivos[prueba] = lista[-1]
    if not archivos:
        print(f"No hay capturas en {carpeta}")
        sys.exit(1)
    for prueba, ruta in archivos.items():
        out(f"# {prueba}: {os.path.basename(ruta)}")
    out()

    if "estatico" in archivos:
        analizar_estatico(cargar(archivos["estatico"]))
    puntos, continuo = {}, {}
    for i, eje in enumerate(("pan", "tilt")):
        if f"barrido_{eje}" in archivos:
            puntos[i] = analizar_puntos(cargar(archivos[f"barrido_{eje}"]), i)
    for i, eje in enumerate(("pan", "tilt")):
        if f"continuo_{eje}" in archivos:
            h = puntos[i]["histeresis"] if puntos.get(i) else None
            continuo[i] = analizar_continuo(cargar(archivos[f"continuo_{eje}"]), i, h)

    dest = os.path.join(carpeta, "analisis")
    os.makedirs(dest, exist_ok=True)
    if puntos:
        figura_puntos(puntos, os.path.join(dest, "barrido_puntos.png"))
    if continuo:
        figura_continuo(continuo, os.path.join(dest, "barrido_continuo.png"))
    with open(os.path.join(dest, "resumen.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(salida) + "\n")
    print(f"-> {dest}")


if __name__ == "__main__":
    main()
