"""Analiza una grabacion de nivel 4 (grabar.py): seguimiento con el blanco en movimiento.

Uso: python analizar.py datos/<archivo>.txt [desde_s] [hasta_s]

Reconstruye el angulo del blanco en el mundo (pose del encoder en el instante del cuadro + angulo
del pixel respecto del eje optico) y lo compara con la pose de la torreta:
  - resumen de reactividad: aceleraciones, tiempo saturado, ganancia y retardo torreta/blanco;
  - episodios de deriva: tramos con error > UMBRAL_PX, con una causa probable;
  - grafico <archivo>.png: blanco vs torreta por eje, error en px y aceleracion de la torreta.
Aproximacion: tilt_mundo = q_tilt - atan(dv/fv); pan_mundo = q_pan - atan(du/fu)/cos(q_tilt).
"""
import json, sys, pathlib
import numpy as np

FU, FV = 631.28, 632.98
LAT_CAM = 0.020            # s: la imagen corresponde a la pose de este tiempo antes (medido)
U_MAX, QD_MAX = 100.0, 2.0
LIM = {0: (-1.5892 + 0.05, 1.5727 - 0.05), 1: (-0.7887 + 0.05, 0.9044 - 0.05)}
UMBRAL_PX = 15.0           # error que cuenta como deriva
MIN_DUR = 0.10             # s minimos de un episodio
QUIETO = 0.10              # rad/s: bajo esto el blanco se considera quieto
NOM = ("pan", "tilt")


def cargar(ruta):
    F = []
    for l in open(ruta, encoding="utf-8", errors="replace"):
        if l.startswith("data"):
            try:
                F.append(json.loads(l[6:])["cuadro"])
            except Exception:
                pass
    t = np.array([c["t_captura_ms"] for c in F]) * 1e-3
    keep = np.r_[True, np.diff(t) > 1e-4]      # quita repetidos
    return [c for c, k in zip(F, keep) if k], t[keep] - t[0]


def suave(x, n=5):
    """Media movil centrada que ignora NaN."""
    k = np.ones(n)
    ok = ~np.isnan(x)
    num = np.convolve(np.where(ok, x, 0), k, "same")
    den = np.convolve(ok.astype(float), k, "same")
    with np.errstate(invalid="ignore", divide="ignore"):
        return np.where(den >= n / 2, num / den, np.nan)


def deriv(x, t):
    d = np.full_like(x, np.nan)
    d[1:-1] = (x[2:] - x[:-2]) / (t[2:] - t[:-2])
    return d


def tramos(mask, t):
    """Indices [i0, i1) de tramos True."""
    out, i, n = [], 0, len(mask)
    while i < n:
        if mask[i]:
            j = i
            while j < n and mask[j]:
                j += 1
            if t[j - 1] - t[i] >= MIN_DUR:
                out.append((i, j))
            i = j
        else:
            i += 1
    return out


def main():
    ruta = pathlib.Path(sys.argv[1])
    F, t = cargar(ruta)
    t0 = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    t1 = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9
    for l in open(ruta, encoding="utf-8", errors="replace"):
        if l.startswith("#"):
            print(l.rstrip())
    cu, cv = F[0]["centro"]
    q = np.array([c["esp_q"] for c in F], float)
    z = np.array([[np.nan, np.nan] if c["z"][0] is None else c["z"] for c in F], float)
    acc = np.array([c["aceptada"] for c in F])
    hayz = np.array([c["hay_z"] for c in F])
    busc = np.array([c["estado_perfil"].startswith("BUSCANDO") for c in F])
    qp = np.array([c.get("estado_qp") or 0 for c in F])

    # pose en el instante del cuadro y blanco en el mundo
    qc = np.column_stack([np.interp(t - LAT_CAM, t, q[:, i]) for i in range(2)])
    au = np.arctan((z[:, 0] - cu) / FU)
    av = np.arctan((z[:, 1] - cv) / FV)
    w = np.column_stack([qc[:, 0] - au / np.cos(qc[:, 1]), qc[:, 1] - av])
    e = w - qc                                 # error angular (rad)
    epx = np.hypot(z[:, 0] - cu, z[:, 1] - cv)

    qs = np.column_stack([suave(q[:, i]) for i in range(2)])
    qd = np.column_stack([deriv(qs[:, i], t) for i in range(2)])
    qdd = np.column_stack([deriv(suave(qd[:, i], 3), t) for i in range(2)])
    ws = np.column_stack([suave(w[:, i], 7) for i in range(2)])
    wd = np.column_stack([deriv(ws[:, i], t) for i in range(2)])
    wsp = np.hypot(wd[:, 0] * np.cos(qc[:, 1]), wd[:, 1])     # rapidez del blanco (rad/s)

    # fuera de alcance: el blanco esta mas alla de los topes (la torreta no puede seguirlo)
    fuera = np.zeros(len(t), bool)
    for i in range(2):
        lo, hi = LIM[i]
        fuera |= (w[:, i] < lo - 0.02) | (w[:, i] > hi + 0.02)
    sel = (t >= t0) & (t <= t1) & ~busc & ~fuera
    seg = sel.sum() * 0.02
    print(f"\n{len(F)} cuadros, {t[-1]:.1f} s; analizado {seg:.1f} s enganchado "
          f"({100 * np.mean(acc[sel & (hayz == 1)]) if (sel & (hayz == 1)).any() else 0:.0f} % aceptadas)")

    quieto = sel & (wsp < QUIETO)
    mov = sel & (wsp >= QUIETO)
    print(f"blanco quieto {quieto.sum() / max(sel.sum(), 1) * 100:.0f} % / en movimiento "
          f"{mov.sum() / max(sel.sum(), 1) * 100:.0f} % del tiempo; rapidez del blanco p90 "
          f"{np.nanpercentile(wsp[sel], 90):.2f} rad/s")
    for nombre, m in (("quieto", quieto), ("movimiento", mov)):
        if m.sum() < 10:
            continue
        print(f"  {nombre:10s}: error px p50 {np.nanmedian(epx[m]):5.1f} p90 {np.nanpercentile(epx[m], 90):5.1f}"
              f" | |acel| torreta p50/p90/max pan {np.nanpercentile(abs(qdd[m, 0]), [50, 90, 100]).round(0)}"
              f" tilt {np.nanpercentile(abs(qdd[m, 1]), [50, 90, 100]).round(0)} rad/s^2")

    print("\nReactividad por eje (en movimiento):")
    for i in range(2):
        m = sel & ~np.isnan(wd[:, i]) & ~np.isnan(qd[:, i])
        if m.sum() < 50:
            continue
        sat_v = np.mean(abs(qd[m, i]) > 0.9 * QD_MAX) * 100
        sat_a = np.mean(abs(qdd[m, i]) > 0.8 * U_MAX) * 100
        # retardo y ganancia de la velocidad de la torreta respecto de la del blanco
        a, b = wd[m, i] - np.mean(wd[m, i]), qd[m, i] - np.mean(qd[m, i])
        lags = range(-10, 16)
        cc = [np.corrcoef(a[:len(a) - L] if L > 0 else a[-L:], b[L:] if L > 0 else b[:len(b) + L])[0, 1]
              for L in lags]
        Lb = list(lags)[int(np.nanargmax(cc))]
        aa = a[:len(a) - Lb] if Lb > 0 else a[-Lb:]
        bb = b[Lb:] if Lb > 0 else b[:len(b) + Lb]
        g = np.sum(aa * bb) / np.sum(aa * aa)
        rms_t, rms_q = np.std(a), np.std(b)
        print(f"  {NOM[i]:4s}: torreta/blanco en velocidad: ganancia {g:.2f}, retardo {Lb * 20} ms "
              f"(corr {np.nanmax(cc):.2f}); rms vel blanco {rms_t:.2f} torreta {rms_q:.2f} rad/s; "
              f"|qd|>0,9 QD_MAX {sat_v:.0f} %, |acel|>0,8 U_MAX {sat_a:.0f} %")

    # episodios de deriva
    der = sel & (epx > UMBRAL_PX)
    ep = tramos(der, t)
    print(f"\nEpisodios con error > {UMBRAL_PX:.0f} px durante >= {MIN_DUR * 1e3:.0f} ms: {len(ep)}")
    print("   t(s)  dur   max_px  blanco(rad/s)  torreta(rad/s)  acel_max  causa probable")
    for i0, i1 in ep:
        r = slice(i0, i1)
        causas = []
        for i in range(2):
            lo, hi = LIM[i]
            if np.nanmin(abs(qc[r, i] - lo)) < 0.01 or np.nanmin(abs(qc[r, i] - hi)) < 0.01:
                causas.append(f"tope {NOM[i]}")
        if np.mean(hayz[r] == 0) > 0.3:
            causas.append("sin deteccion")
        elif np.mean(acc[r] == 0) > 0.3:
            causas.append("detecciones rechazadas")
        if np.any((qp[r] != 0) & (qp[r] != -2)):
            causas.append("QP fallo")
        if np.mean(qp[r] == -2) > 0.3:
            causas.append("sin blanco (EKF inactivo)")
        vb = np.nanmax(wsp[r]) if (~np.isnan(wsp[r])).any() else np.nan
        vq = np.nanmax(np.hypot(qd[r, 0], qd[r, 1]))
        if np.nanmax(abs(qd[r])) > 0.9 * QD_MAX:
            causas.append("torreta a QD_MAX")
        # sobrepaso: el error cambia de signo respecto del de entrada en algun eje
        for i in range(2):
            ei = e[r, i][~np.isnan(e[r, i])]
            if len(ei) > 3 and np.sign(ei[0]) != np.sign(ei[-1]) and np.max(abs(ei)) > 0.02:
                causas.append(f"sobrepaso {NOM[i]}")
        if vb < QUIETO and not causas:
            causas.append("blanco quieto: la torreta se fue sola")
        elif vb >= 1.0 and not causas:
            causas.append("blanco rapido (atraso)")
        print(f"  {t[i0]:6.2f} {t[i1 - 1] - t[i0]:4.2f} {np.nanmax(epx[r]):7.0f} {vb:12.2f} {vq:14.2f} "
              f"{np.nanmax(abs(qdd[r])):9.0f}  {', '.join(causas) or '-'}")

    # tramos en que el EKF predice sin detecciones aceptadas: la torreta sigue al blanco predicho
    ek = np.array([c["ekf_activo"] for c in F])
    coast = (ek == 1) & (acc == 0) & (t >= t0) & (t <= t1)
    print("\nEKF prediciendo sin detecciones (>= 4 cuadros): la torreta persigue un blanco extrapolado")
    print("   t(s)   dur  dpan(rad) dtilt(rad) vel_max  termina")
    i, n, desp = 0, len(t), []
    while i < n:
        if coast[i]:
            j = i
            while j < n and coast[j]:
                j += 1
            if j - i >= 4:
                d = q[min(j, n - 1)] - q[i]
                v = np.nanmax(np.abs(np.diff(q[i:j + 1], axis=0)) / np.diff(t[i:j + 1])[:, None])
                fin = "reinicio" if j < n and ek[j] == 0 else "volvio a detectar"
                print(f"  {t[i]:6.2f} {t[j - 1] - t[i]:5.2f} {d[0]:+9.3f} {d[1]:+10.3f} {v:7.2f}  {fin}")
                desp.append(np.hypot(*d))
            i = j
        else:
            i += 1
    if desp:
        print(f"  {len(desp)} tramos; desplazamiento mediano {np.median(desp):.3f} rad, max {max(desp):.3f} rad")
    arr = np.sum((ek[1:] == 1) & (ek[:-1] == 0))
    print(f"  arranques del EKF: {arr}")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(4, 1, figsize=(14, 11), sharex=True)
    for i in range(2):
        ax[i].plot(t, w[:, i], ".", ms=2, color="tab:red", label="blanco (mundo)")
        ax[i].plot(t, qc[:, i], "-", lw=1, color="tab:blue", label="torreta")
        for lim in LIM[i]:
            ax[i].axhline(lim, color="gray", ls=":", lw=0.8)
        ax[i].set_ylabel(f"{NOM[i]} (rad)")
        ax[i].legend(loc="upper right", fontsize=8)
    ax[2].plot(t, epx, lw=0.8, color="k")
    ax[2].axhline(UMBRAL_PX, color="tab:orange", ls="--", lw=0.8)
    ax[2].set_ylabel("error (px)")
    ax[3].plot(t, qdd[:, 0], lw=0.8, label="pan")
    ax[3].plot(t, qdd[:, 1], lw=0.8, label="tilt")
    for s in (U_MAX, -U_MAX):
        ax[3].axhline(s, color="gray", ls=":", lw=0.8)
    ax[3].set_ylabel("acel torreta (rad/s²)")
    ax[3].legend(loc="upper right", fontsize=8)
    for i0, i1 in ep:
        for a in ax:
            a.axvspan(t[i0], t[i1 - 1], color="tab:orange", alpha=0.15)
    for a in ax:
        a.grid(alpha=0.3)
        if t1 < 1e8 or t0 > 0:
            a.set_xlim(t0, min(t1, t[-1]))
    ax[-1].set_xlabel("t (s)")
    fig.tight_layout()
    png = ruta.with_suffix(".png")
    fig.savefig(png, dpi=90)
    print(f"\ngrafico: {png}")


if __name__ == "__main__":
    main()
