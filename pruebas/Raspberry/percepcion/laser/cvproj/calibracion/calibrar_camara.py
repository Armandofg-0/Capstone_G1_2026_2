#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
calibrar_camara.py - Mide el punto del láser con la Pi Camera Rev 1.3 (OV5647) para calibrar la
cámara y el detector (detector.cpp). Corre en la Raspberry con la cámara libre (torreta detenida:
sudo systemctl stop torreta).

Modo normal (por defecto):
  1. Fondo: con el láser APAGADO mide qué tan brillante llega a ser la escena.
  2. Láser: con el láser ENCENDIDO y FIJO mide cada cuadro (brillo, área, halo rojo, redondez,
     posición, metadatos de la cámara) con la misma lógica que el detector, y guarda imágenes
     ampliadas de los momentos en que el punto se pierde (el "parpadeo").
Modo barrido (--barrido): prueba combinaciones de shutter, ganancia, balance de blancos, saturación
y denoise con el láser encendido, y las ordena de mejor a peor.

Todo queda en ~/calibracion/<fecha>_<etiqueta>/ y en un .tar.gz listo para copiar al PC.

Ejemplos:
  python3 calibrar_camara.py --etiqueta pared_2m
  python3 calibrar_camara.py --denoise off --etiqueta denoise_off
  python3 calibrar_camara.py --barrido --etiqueta barrido_2m
  python3 calibrar_camara.py --sensor 1296x972 --fps 40 --etiqueta sensor_grande
"""
import argparse
import csv
import getpass
import itertools
import json
import math
import os
import subprocess
import sys
import tarfile
import time
from collections import Counter
from datetime import datetime

try:
    import numpy as np
    import cv2
    from picamera2 import Picamera2
except ImportError as e:
    sys.exit(f"Falta una librería ({e}).\n"
             "Instálala con: sudo apt install -y python3-picamera2 python3-opencv python3-numpy")

ANCHO, ALTO = 640, 480                                  # igual que ANCHO_TRABAJO del detector
DENOISE = {"off": 0, "fast": 1, "hq": 2, "minimal": 3}  # NoiseReductionMode; "auto" = no se toca
VENTANA_PUNTO = 15                                      # medio lado de la zona que se considera "el punto"


# =================================================================================================
# Argumentos
# =================================================================================================
def lista_floats(texto):
    return [float(v) for v in texto.split(",") if v.strip()]


def lista_awb(texto):
    """'1.6,1.4;1.9,1.4' -> [(1.6, 1.4), (1.9, 1.4)]"""
    pares = []
    for par in texto.split(";"):
        valores = lista_floats(par)
        if len(valores) != 2:
            raise argparse.ArgumentTypeError(f"cada par de awb debe ser rojo,azul: '{par}'")
        pares.append(tuple(valores))
    return pares


def lista_textos(texto):
    return [v.strip() for v in texto.split(",") if v.strip()]


def leer_args():
    p = argparse.ArgumentParser(description="Mide el punto del láser para calibrar cámara y detector.")
    cam = p.add_argument_group("cámara")
    cam.add_argument("--shutter", type=int, default=10000, help="exposición en µs (10000 evita franjas con luz de 50 Hz)")
    cam.add_argument("--gain", type=float, default=1.0, help="ganancia analógica")
    cam.add_argument("--awb", type=lista_floats, default=[1.6, 1.4], help="ganancias de balance de blancos rojo,azul")
    cam.add_argument("--sat", type=float, default=1.5, help="saturación")
    cam.add_argument("--denoise", choices=["auto"] + list(DENOISE), default="auto", help="reductor de ruido")
    cam.add_argument("--fps", type=float, default=50)
    cam.add_argument("--sensor", default="640x480", help="modo del sensor (640x480 o 1296x972); la salida es siempre 640x480")

    det = p.add_argument_group("detector (mismos valores por defecto que gParametros)")
    det.add_argument("--umbral", type=int, default=230, help="umbralGrisMin")
    det.add_argument("--area-min", type=int, default=4, help="candAreaMin")
    det.add_argument("--area-max", type=int, default=150, help="candAreaMax")
    det.add_argument("--max-manchas", type=int, default=10, help="candMaxObjetos")
    det.add_argument("--halo-radio", type=int, default=6, help="colorTamanoCuadrado")
    det.add_argument("--s-min", type=int, default=20, help="colorSMin")
    det.add_argument("--rojo-min", type=int, default=10, help="rojoMinPixeles")

    cap = p.add_argument_group("captura")
    cap.add_argument("--segundos", type=float, default=10, help="duración de la fase con láser")
    cap.add_argument("--fondo-segundos", type=float, default=2, help="duración de la fase sin láser")
    cap.add_argument("--sin-fondo", action="store_true", help="salta la fase con el láser apagado")
    cap.add_argument("--max-eventos", type=int, default=30, help="cuántas pérdidas del punto se guardan como imagen")
    cap.add_argument("--etiqueta", default="prueba", help="nombre corto de la prueba (sin espacios)")
    cap.add_argument("--salida", default="~/calibracion", help="carpeta donde se guardan los resultados")

    bar = p.add_argument_group("barrido (--barrido)")
    bar.add_argument("--barrido", action="store_true", help="prueba todas las combinaciones de las listas --b-*")
    bar.add_argument("--b-shutter", type=lista_floats, default=[10000])
    bar.add_argument("--b-gain", type=lista_floats, default=[1.0, 1.5, 2.0])
    bar.add_argument("--b-awb", type=lista_awb, default=[(1.6, 1.4)], help="pares separados por ';' ej. '1.6,1.4;1.9,1.4'")
    bar.add_argument("--b-sat", type=lista_floats, default=[1.0, 1.5, 2.0])
    bar.add_argument("--b-denoise", type=lista_textos, default=["off", "auto"])
    bar.add_argument("--b-segundos", type=float, default=2, help="segundos por combinación")

    a = p.parse_args()
    if len(a.awb) != 2:
        p.error("--awb debe ser rojo,azul (ej. 1.6,1.4)")
    for d in a.b_denoise:
        if d != "auto" and d not in DENOISE:
            p.error(f"--b-denoise: '{d}' no es válido (usa auto, {', '.join(DENOISE)})")
    return a


# =================================================================================================
# Cámara
# =================================================================================================
def armar_controles(picam2, shutter, gain, awb, sat, denoise, fps, avisar=True):
    periodo = int(round(1e6 / fps))
    c = {
        "AeEnable": False,
        "AwbEnable": False,
        "ExposureTime": int(shutter),
        "AnalogueGain": float(gain),
        "ColourGains": (float(awb[0]), float(awb[1])),
        "FrameDurationLimits": (periodo, periodo),
        "Saturation": float(sat),
    }
    if denoise != "auto":
        c["NoiseReductionMode"] = DENOISE[denoise]
    disponibles = picam2.camera_controls
    faltan = [k for k in c if k not in disponibles]
    if faltan and avisar:
        print(f"Aviso: esta cámara no acepta los controles {faltan}; se ignoran.")
    if shutter > periodo and avisar:
        print(f"Aviso: shutter {shutter} µs es mayor que un cuadro a {fps} fps ({periodo} µs); la cámara lo recortará.")
    return {k: v for k, v in c.items() if k in disponibles}


def abrir_camara(a):
    picam2 = Picamera2()
    sw, sh = (int(v) for v in a.sensor.lower().split("x"))
    ctrl = armar_controles(picam2, a.shutter, a.gain, a.awb, a.sat, a.denoise, a.fps)
    kw = dict(main={"size": (ANCHO, ALTO), "format": "RGB888"}, buffer_count=6, controls=ctrl)
    try:
        config = picam2.create_video_configuration(sensor={"output_size": (sw, sh)}, **kw)
    except TypeError:
        print("Aviso: esta versión de Picamera2 no permite elegir el modo del sensor; se usa el automático.")
        config = picam2.create_video_configuration(**kw)
    picam2.configure(config)
    picam2.start()
    return picam2, ctrl


def capturar(picam2):
    """Un cuadro (BGR, porque RGB888 de Picamera2 viene ordenado B,G,R) y sus metadatos."""
    req = picam2.capture_request()
    try:
        img = req.make_array("main")
        md = req.get_metadata()
    finally:
        req.release()
    return img, md


def descartar(picam2, n):
    for _ in range(n):
        capturar(picam2)


def esperar_controles(picam2, shutter, gain, max_cuadros=40):
    """Descarta cuadros hasta que la cámara ya esté usando la exposición y ganancia pedidas."""
    for _ in range(max_cuadros):
        _, md = capturar(picam2)
        exp, ag = md.get("ExposureTime", 0), md.get("AnalogueGain", 0)
        if abs(exp - shutter) <= 0.05 * shutter and abs(ag - gain) <= 0.05 * gain:
            break
    descartar(picam2, 3)


def metadatos(md):
    cg = md.get("ColourGains", (0, 0)) or (0, 0)
    return {
        "exp_us": md.get("ExposureTime", ""),
        "gan_analog": round(md.get("AnalogueGain", 0), 3),
        "gan_digital": round(md.get("DigitalGain", 0), 3),
        "awb_r": round(cg[0], 3),
        "awb_b": round(cg[1], 3),
        "lux": round(md.get("Lux", 0), 1),
    }


# =================================================================================================
# Análisis de un cuadro (misma lógica que el detector, sin morfología ni puntaje)
# =================================================================================================
def brillo_de(img):
    b, g, r = cv2.split(img)
    return cv2.max(cv2.max(b, g), r)       # igual que umbralizar() en detector.cpp


def analizar(img, a):
    alto, ancho = img.shape[:2]
    brillo = brillo_de(img)
    _, pico, _, (px, py) = cv2.minMaxLoc(brillo)
    _, mascara = cv2.threshold(brillo, a.umbral, 255, cv2.THRESH_BINARY)
    n, etiq, stats, _ = cv2.connectedComponentsWithStats(mascara, connectivity=8)

    d = {"pico": int(pico), "px": px, "py": py, "n_manchas": n - 1, "area": 0, "x": "", "y": "",
         "redondez": "", "saturados": 0, "area50": 0, "halo": -1, "tono": "", "fondo_max": 0}

    # Zona del punto: ventana alrededor del píxel más brillante
    R = VENTANA_PUNTO
    y0, y1 = max(0, py - R), min(alto, py + R + 1)
    x0, x1 = max(0, px - R), min(ancho, px + R + 1)
    # Área a mitad del pico: tamaño del punto sin depender del umbral
    d["area50"] = int(np.count_nonzero(brillo[y0:y1, x0:x1] >= max(1, pico * 0.5)))
    # Fondo: lo más brillante fuera de esa ventana
    tapado = brillo.copy()
    tapado[y0:y1, x0:x1] = 0
    d["fondo_max"] = int(tapado.max())

    cx, cy = px, py
    if pico > a.umbral:
        k = etiq[py, px]
        l, t, w, h = (int(v) for v in stats[k, :4])
        ys, xs = np.nonzero(etiq[t:t + h, l:l + w] == k)
        ys, xs = ys + t, xs + l
        area = int(stats[k, cv2.CC_STAT_AREA])
        cx, cy = float(xs.mean()), float(ys.mean())
        _, radio = cv2.minEnclosingCircle(np.column_stack((xs, ys)).astype(np.float32))
        radio += 0.5                                   # igual que buscarCandidatos()
        d.update(area=area, x=round(cx, 2), y=round(cy, 2),
                 redondez=round(min(area / (math.pi * radio * radio), 1.0), 3))
        d["saturados"] = int(np.count_nonzero(np.all(img[ys, xs] >= 250, axis=1)))

    # Halo rojo: igual que contarColor() (cuadrado de 2T x 2T, H 0-10 o 170-180, S >= s_min)
    T = a.halo_radio
    if T < cx < ancho - T and T < cy < alto - T:
        xi, yi = int(cx) - T, int(cy) - T
        zona = cv2.cvtColor(img[yi:yi + 2 * T, xi:xi + 2 * T], cv2.COLOR_BGR2HSV)
        m = cv2.inRange(zona, (0, a.s_min, 0), (10, 255, 255)) | cv2.inRange(zona, (170, a.s_min, 0), (180, 255, 255))
        d["halo"] = int(cv2.countNonZero(m))
        con_color = zona[..., 1] >= a.s_min
        if con_color.any():
            tonos = zona[..., 0][con_color].astype(np.int16)
            tonos = np.where(tonos >= 90, tonos - 180, tonos)   # rojo cerca de 0: <0 magenta, >0 naranjo
            d["tono"] = int(np.median(tonos))

    if pico <= a.umbral:
        estado = "bajo_umbral"
    elif d["n_manchas"] >= a.max_manchas:
        estado = "muchas_manchas"
    elif d["area"] < a.area_min:
        estado = "muy_chico"
    elif d["area"] >= a.area_max:
        estado = "muy_grande"
    else:
        estado = "ok"
    d["estado"] = estado
    d["con_halo"] = int(d["halo"] > a.rojo_min)     # nivelColor > 1 en el detector
    return d


# =================================================================================================
# Imágenes
# =================================================================================================
def zoom(img, cx, cy, lado=48, escala=8):
    h, w = img.shape[:2]
    x0 = int(min(max(cx - lado // 2, 0), w - lado))
    y0 = int(min(max(cy - lado // 2, 0), h - lado))
    rec = img[y0:y0 + lado, x0:x0 + lado]
    return cv2.resize(rec, (lado * escala, lado * escala), interpolation=cv2.INTER_NEAREST)


def rotular(img, texto):
    img = img.copy()
    cv2.rectangle(img, (0, 0), (img.shape[1], 22), (0, 0, 0), -1)
    cv2.putText(img, texto, (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    return img


def texto_fila(f):
    return f"#{f['i']} {f['estado']} pico {f['pico']} area {f['area']} halo {f['halo']}"


def guardar_evento(carpeta, num, previo, actual, pos):
    cx, cy = pos
    paneles = []
    if previo is not None:
        paneles.append(rotular(zoom(previo[0], cx, cy), "ANTES " + texto_fila(previo[1])))
    paneles.append(rotular(zoom(actual[0], cx, cy), "AHORA " + texto_fila(actual[1])))
    cv2.imwrite(os.path.join(carpeta, f"evento_{num:02d}_cuadro_{actual[1]['i']:04d}_zoom.png"), np.hstack(paneles))
    completo = actual[0].copy()
    cv2.circle(completo, (int(cx), int(cy)), 12, (0, 255, 0), 1)
    cv2.imwrite(os.path.join(carpeta, f"evento_{num:02d}_cuadro_{actual[1]['i']:04d}_completo.png"), completo)


# =================================================================================================
# Estadística
# =================================================================================================
def resumen_serie(valores):
    v = np.array([x for x in valores if x != "" and x is not None], dtype=float)
    if v.size == 0:
        return None
    return {k: round(float(np.percentile(v, q)), 2)
            for k, q in (("min", 0), ("p5", 5), ("p50", 50), ("p95", 95), ("max", 100))}


def percentil_hist(hist, q):
    acum = np.cumsum(hist)
    return int(np.searchsorted(acum, q / 100.0 * acum[-1]))


def frecuencias(serie, periodo_s, n=3):
    """Frecuencias dominantes (Hz) de una serie: sirve para ver si el parpadeo es periódico."""
    x = np.asarray([v if v != "" else np.nan for v in serie], dtype=float)
    if np.isnan(x).all() or len(x) < 32:
        return []
    x = np.nan_to_num(x - np.nanmean(x))
    if not x.any():
        return []
    ventana = np.hanning(len(x))
    esp = np.abs(np.fft.rfft(x * ventana))
    f = np.fft.rfftfreq(len(x), periodo_s)
    esp[0] = 0
    idx = np.argsort(esp)[::-1][:n]
    return [{"hz": round(float(f[i]), 2), "amplitud": round(float(2 * esp[i] / ventana.sum()), 2)} for i in idx]


def rachas(malos, t_ms, estados):
    """Secuencias seguidas de cuadros con problema: (inicio, largo, estado más común)."""
    out, i = [], 0
    while i < len(malos):
        if malos[i]:
            j = i
            while j < len(malos) and malos[j]:
                j += 1
            comun = Counter(estados[i:j]).most_common(1)[0][0]
            out.append({"cuadro": i, "t_ms": t_ms[i], "largo": j - i, "estado": comun})
            i = j
        else:
            i += 1
    return out


# =================================================================================================
# Fases del modo normal
# =================================================================================================
def fase_fondo(picam2, a, n):
    hist = np.zeros(256, np.int64)
    maximos, manchas = [], []
    img = None
    for _ in range(n):
        img, _ = capturar(picam2)
        brillo = brillo_de(img)
        hist += cv2.calcHist([brillo], [0], None, [256], [0, 256]).ravel().astype(np.int64)
        maximos.append(int(brillo.max()))
        _, m = cv2.threshold(brillo, a.umbral, 255, cv2.THRESH_BINARY)
        manchas.append(cv2.connectedComponents(m, connectivity=8)[0] - 1)
    fondo = {
        "cuadros": n,
        "brillo_max": int(max(maximos)),
        "brillo_p99": percentil_hist(hist, 99),
        "brillo_p99_9": percentil_hist(hist, 99.9),
        "brillo_p99_99": percentil_hist(hist, 99.99),
        "manchas_sobre_umbral_max": int(max(manchas)),
        "pct_cuadros_con_manchas": round(100.0 * sum(1 for m in manchas if m > 0) / n, 1),
    }
    return fondo, img


def fase_laser(picam2, a, n):
    filas, eventos, t_proc = [], [], []
    previo, ejemplo, pos_ok, brillante = None, None, None, None
    t0, problema_antes = None, False
    for i in range(n):
        img, md = capturar(picam2)
        t = time.perf_counter()
        d = analizar(img, a)
        t_proc.append((time.perf_counter() - t) * 1000)

        ts = md.get("SensorTimestamp", 0) / 1e6
        if t0 is None:
            t0 = ts
        salto = 0
        if pos_ok is not None and d["x"] != "":
            if math.hypot(d["x"] - pos_ok[0], d["y"] - pos_ok[1]) > 20:
                salto = 1
        fila = {"i": i, "t_ms": round(ts - t0, 3), **metadatos(md), **d, "salto": salto}
        filas.append(fila)

        problema = fila["estado"] != "ok" or salto == 1
        if problema and not problema_antes and len(eventos) < a.max_eventos:
            pos = pos_ok if pos_ok is not None else (d["px"], d["py"])
            eventos.append((previo, (img, fila), pos))
        problema_antes = problema
        if fila["estado"] == "ok":
            pos_ok = (d["x"], d["y"])
            if ejemplo is None:
                ejemplo = (img, fila)
        if brillante is None or fila["pico"] > brillante[1]["pico"]:
            brillante = (img, fila)
        previo = (img, fila)
    return filas, eventos, ejemplo, brillante, t_proc


def resumen_laser(filas, a, fondo, t_proc):
    t = np.array([f["t_ms"] for f in filas], dtype=float)
    dt = np.diff(t)
    periodo = float(np.median(dt)) if dt.size else 1000.0 / a.fps
    perdidos = int(sum(round(x / periodo) - 1 for x in dt if x > 1.5 * periodo))
    ok = [f for f in filas if f["estado"] == "ok"]
    malos = [f["estado"] != "ok" for f in filas]
    lista_rachas = rachas(malos, [f["t_ms"] for f in filas], [f["estado"] for f in filas])
    inicios = [r["t_ms"] for r in lista_rachas]

    r = {
        "cuadros": len(filas),
        "fps_real": round(1000.0 * (len(t) - 1) / (t[-1] - t[0]), 2) if len(t) > 1 else None,
        "intervalo_ms": resumen_serie(dt.tolist()),
        "cuadros_perdidos_por_camara": perdidos,
        "proceso_ms": resumen_serie(t_proc),
        "pct_ok": round(100.0 * len(ok) / len(filas), 1),
        "pct_ok_con_halo": round(100.0 * sum(f["con_halo"] for f in ok) / len(filas), 1),
        "estados": dict(Counter(f["estado"] for f in filas)),
        "saltos_de_posicion": sum(f["salto"] for f in filas),
        "rachas_de_perdida": {
            "cantidad": len(lista_rachas),
            "largo_cuadros": resumen_serie([x["largo"] for x in lista_rachas]),
            "ms_entre_inicios": resumen_serie(np.diff(inicios).tolist()) if len(inicios) > 1 else None,
            "primeras": lista_rachas[:15],
        },
        "pico": resumen_serie([f["pico"] for f in filas]),
        "area": resumen_serie([f["area"] for f in ok]),
        "area50": resumen_serie([f["area50"] for f in filas]),
        "redondez": resumen_serie([f["redondez"] for f in ok]),
        "saturados": resumen_serie([f["saturados"] for f in ok]),
        "halo": resumen_serie([f["halo"] for f in filas if f["halo"] >= 0]),
        "tono": resumen_serie([f["tono"] for f in filas]),
        "fondo_max_con_laser": resumen_serie([f["fondo_max"] for f in filas]),
        "n_manchas": resumen_serie([f["n_manchas"] for f in filas]),
        "posicion_x": resumen_serie([f["x"] for f in ok]),
        "posicion_y": resumen_serie([f["y"] for f in ok]),
        "metadatos": {
            "exp_us": resumen_serie([f["exp_us"] for f in filas]),
            "gan_analog": resumen_serie([f["gan_analog"] for f in filas]),
            "gan_digital": resumen_serie([f["gan_digital"] for f in filas]),
            "awb_r": resumen_serie([f["awb_r"] for f in filas]),
            "awb_b": resumen_serie([f["awb_b"] for f in filas]),
        },
        "frecuencias_hz": {
            "pico": frecuencias([f["pico"] for f in filas], periodo / 1000),
            "area50": frecuencias([f["area50"] for f in filas], periodo / 1000),
            "halo": frecuencias([f["halo"] if f["halo"] >= 0 else "" for f in filas], periodo / 1000),
        },
    }

    # Sugerencias (puntos de partida; el área depende del umbral usado en esta prueba)
    sug = {}
    pico_p5 = r["pico"]["p5"] if r["pico"] else None
    ref_fondo = fondo["brillo_max"] if fondo else (r["fondo_max_con_laser"] or {}).get("p95")
    if pico_p5 is not None and ref_fondo is not None:
        if pico_p5 > ref_fondo + 5:
            sug["umbralGrisMin"] = int(min(254, (pico_p5 + ref_fondo) / 2))
        else:
            sug["umbralGrisMin"] = (f"SIN MARGEN: el fondo llega a {ref_fondo} y el láser baja a {pico_p5} "
                                    f"en el 5% de los cuadros")
    if r["area"]:
        sug["areaEsperada"] = int(round(r["area"]["p50"]))
        sug["candAreaMin"] = max(1, int(r["area"]["p5"] * 0.6))
        sug["candAreaMax"] = int(r["area"]["max"] * 2) + 1
    halos_ok = [f["halo"] for f in ok if f["halo"] >= 0]
    if halos_ok:
        sug["rojoMinPixeles"] = max(1, int(np.percentile(halos_ok, 10) * 0.6))
    r["sugerencias"] = sug
    return r


def escribir_csv(ruta, filas):
    if not filas:
        return
    with open(ruta, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(filas[0].keys()))
        w.writeheader()
        w.writerows(filas)


def texto_resumen(info, fondo, r):
    L = ["=== RESUMEN DE CALIBRACIÓN ===",
         f"Prueba: {info['nombre']}",
         f"Cámara: {info['modelo']}  sensor: {info['sensor']}",
         f"Pedido: {info['pedido']}", ""]
    if fondo:
        L += ["--- Fondo (láser apagado) ---",
              f"Brillo máx {fondo['brillo_max']} | p99.9 {fondo['brillo_p99_9']} | p99.99 {fondo['brillo_p99_99']}",
              f"Manchas sobre umbral {info['detector']['umbral']}: máx {fondo['manchas_sobre_umbral_max']} "
              f"({fondo['pct_cuadros_con_manchas']}% de los cuadros)", ""]
    L += ["--- Láser encendido ---",
          f"Cuadros {r['cuadros']} | fps real {r['fps_real']} | perdidos por la cámara {r['cuadros_perdidos_por_camara']}",
          f"Proceso por cuadro (ms): {r['proceso_ms']}",
          f"Detectable (estado ok): {r['pct_ok']}%  | ok y con halo rojo: {r['pct_ok_con_halo']}%",
          f"Estados: {r['estados']}  | saltos de posición: {r['saltos_de_posicion']}",
          f"Rachas de pérdida: {r['rachas_de_perdida']['cantidad']} | largo (cuadros) {r['rachas_de_perdida']['largo_cuadros']}",
          f"   ms entre inicios de pérdida: {r['rachas_de_perdida']['ms_entre_inicios']}",
          f"Pico de brillo: {r['pico']}",
          f"Área (umbral): {r['area']}",
          f"Área a 50% del pico: {r['area50']}",
          f"Redondez: {r['redondez']}",
          f"Píxeles saturados en el punto: {r['saturados']}",
          f"Halo rojo (px): {r['halo']}  | tono (0=rojo, <0 magenta, >0 naranjo): {r['tono']}",
          f"Fondo máx con láser: {r['fondo_max_con_laser']}",
          f"Manchas por cuadro: {r['n_manchas']}",
          f"Metadatos: {r['metadatos']}",
          f"Frecuencias dominantes: {r['frecuencias_hz']}", "",
          "--- Sugerencias (punto de partida) ---"]
    L += [f"  {k}: {v}" for k, v in r["sugerencias"].items()]
    return "\n".join(L)


def modo_normal(picam2, a, carpeta, info):
    fondo = None
    if not a.sin_fondo:
        input("\n[1/2] APAGA el láser (o tápalo) y presiona Enter...")
        descartar(picam2, 10)
        fondo, img_fondo = fase_fondo(picam2, a, int(a.fondo_segundos * a.fps))
        cv2.imwrite(os.path.join(carpeta, "fondo.png"), img_fondo)
        print(f"  Fondo: brillo máx {fondo['brillo_max']}, manchas sobre umbral (máx) {fondo['manchas_sobre_umbral_max']}")

    input(f"\n[2/2] ENCIENDE el láser, apúntalo FIJO (láser y cámara sin moverse) y presiona Enter.\n"
          f"      Se graban {a.segundos:g} s...")
    descartar(picam2, 10)
    filas, eventos, ejemplo, brillante, t_proc = fase_laser(picam2, a, int(a.segundos * a.fps))
    print("  Captura lista, guardando...")

    escribir_csv(os.path.join(carpeta, "cuadros.csv"), filas)
    if ejemplo is not None:
        img, fila = ejemplo
        cv2.imwrite(os.path.join(carpeta, "ejemplo_ok.png"), img)
        cv2.imwrite(os.path.join(carpeta, "ejemplo_ok_zoom.png"), rotular(zoom(img, fila["x"], fila["y"]), texto_fila(fila)))
        _, masc = cv2.threshold(brillo_de(img), a.umbral, 255, cv2.THRESH_BINARY)
        cv2.imwrite(os.path.join(carpeta, "ejemplo_mascara.png"), masc)
    else:
        print("  Aviso: en ningún cuadro el punto quedó en estado ok.")
    if brillante is not None:
        # El cuadro más brillante siempre se guarda; la versión "estirada" lleva el brillo a 0-255 para
        # poder ver el punto aunque la imagen salga muy oscura
        img, fila = brillante
        cx, cy = (fila["x"], fila["y"]) if fila["x"] != "" else (fila["px"], fila["py"])
        cv2.imwrite(os.path.join(carpeta, "mas_brillante.png"), img)
        cv2.imwrite(os.path.join(carpeta, "mas_brillante_zoom.png"), rotular(zoom(img, cx, cy), texto_fila(fila)))
        estirada = cv2.normalize(img, None, 0, 255, cv2.NORM_MINMAX)
        cv2.circle(estirada, (int(cx), int(cy)), 12, (0, 255, 0), 1)
        cv2.imwrite(os.path.join(carpeta, "mas_brillante_estirada.png"), estirada)
        cv2.imwrite(os.path.join(carpeta, "mas_brillante_zoom_estirada.png"),
                    rotular(zoom(estirada, cx, cy), "estirada " + texto_fila(fila)))
    carpeta_ev = os.path.join(carpeta, "eventos")
    os.makedirs(carpeta_ev, exist_ok=True)
    for num, (previo, actual, pos) in enumerate(eventos, 1):
        guardar_evento(carpeta_ev, num, previo, actual, pos)

    r = resumen_laser(filas, a, fondo, t_proc)
    if r["proceso_ms"] and r["proceso_ms"]["p95"] > 0.8 * 1000.0 / a.fps:
        print("  Aviso: el análisis tarda casi un cuadro; los cuadros perdidos pueden ser del script y no de la cámara.")
    with open(os.path.join(carpeta, "resumen.json"), "w", encoding="utf-8") as f:
        json.dump({"info": info, "fondo": fondo, "laser": r}, f, indent=2, ensure_ascii=False, default=str)
    texto = texto_resumen(info, fondo, r)
    with open(os.path.join(carpeta, "resumen.txt"), "w", encoding="utf-8") as f:
        f.write(texto + "\n")
    print("\n" + texto)


# =================================================================================================
# Modo barrido
# =================================================================================================
def modo_barrido(picam2, a, carpeta, info):
    combos = list(itertools.product(a.b_shutter, a.b_gain, a.b_awb, a.b_sat, a.b_denoise))
    n = int(a.b_segundos * a.fps)
    print(f"\n{len(combos)} combinaciones x {a.b_segundos:g} s (~{len(combos) * (a.b_segundos + 1):.0f} s en total)")
    input("ENCIENDE el láser, apúntalo FIJO y presiona Enter...")
    carpeta_img = os.path.join(carpeta, "barrido")
    os.makedirs(carpeta_img, exist_ok=True)

    resultados = []
    for j, (sh, g, awb, sat, dn) in enumerate(combos, 1):
        ctrl = armar_controles(picam2, sh, g, awb, sat, dn, a.fps, avisar=(j == 1))
        picam2.set_controls(ctrl)
        esperar_controles(picam2, sh, g)
        filas, ejemplo = [], None
        for _ in range(n):
            img, _ = capturar(picam2)
            d = analizar(img, a)
            filas.append(d)
            if ejemplo is None and d["estado"] == "ok":
                ejemplo = (img, d)
        ok = [f for f in filas if f["estado"] == "ok"]
        pico = resumen_serie([f["pico"] for f in filas])
        fondo = resumen_serie([f["fondo_max"] for f in filas])
        area = resumen_serie([f["area"] for f in ok]) or {}
        res = {
            "num": j, "shutter": int(sh), "gain": g, "awb_r": awb[0], "awb_b": awb[1], "sat": sat, "denoise": dn,
            "pct_ok": round(100.0 * len(ok) / n, 1),
            "pct_halo": round(100.0 * sum(f["con_halo"] for f in ok) / n, 1),
            "pico_p5": pico["p5"], "pico_p50": pico["p50"],
            "fondo_max_p95": fondo["p95"],
            "margen": round(pico["p5"] - fondo["p95"], 1),
            "area_p5": area.get("p5", ""), "area_p50": area.get("p50", ""),
            "redondez_p50": (resumen_serie([f["redondez"] for f in ok]) or {}).get("p50", ""),
            "halo_p50": (resumen_serie([f["halo"] for f in filas if f["halo"] >= 0]) or {}).get("p50", ""),
            "tono_p50": (resumen_serie([f["tono"] for f in filas]) or {}).get("p50", ""),
            "saturados_p50": (resumen_serie([f["saturados"] for f in ok]) or {}).get("p50", ""),
        }
        resultados.append(res)
        if ejemplo is not None:
            img, d = ejemplo
            nombre = f"{j:02d}_s{int(sh)}_g{g:g}_r{awb[0]:g}_b{awb[1]:g}_sat{sat:g}_{dn}.png"
            cv2.imwrite(os.path.join(carpeta_img, nombre),
                        rotular(zoom(img, d["x"], d["y"]), f"g{g:g} sat{sat:g} {dn} area {d['area']} halo {d['halo']}"))
        print(f"  [{j}/{len(combos)}] shutter {int(sh)} gain {g:g} awb {awb[0]:g},{awb[1]:g} sat {sat:g} {dn:7s}"
              f" -> ok {res['pct_ok']:5.1f}%  halo {res['pct_halo']:5.1f}%  margen {res['margen']:6.1f}  área {res['area_p50']}")

    resultados.sort(key=lambda x: (x["pct_ok"], x["pct_halo"], x["margen"]), reverse=True)
    escribir_csv(os.path.join(carpeta, "barrido.csv"), resultados)
    with open(os.path.join(carpeta, "resumen.json"), "w", encoding="utf-8") as f:
        json.dump({"info": info, "barrido": resultados}, f, indent=2, ensure_ascii=False, default=str)
    L = ["=== BARRIDO (mejor primero) ===", f"Prueba: {info['nombre']}", ""]
    for x in resultados[:10]:
        L.append(f"#{x['num']:02d} shutter {x['shutter']} gain {x['gain']:g} awb {x['awb_r']:g},{x['awb_b']:g} "
                 f"sat {x['sat']:g} {x['denoise']:7s} | ok {x['pct_ok']}% halo {x['pct_halo']}% "
                 f"margen {x['margen']} área {x['area_p50']} redondez {x['redondez_p50']} tono {x['tono_p50']}")
    texto = "\n".join(L)
    with open(os.path.join(carpeta, "resumen.txt"), "w", encoding="utf-8") as f:
        f.write(texto + "\n")
    print("\n" + texto)


# =================================================================================================
# Principal
# =================================================================================================
def empaquetar(carpeta):
    ruta_tar = carpeta + ".tar.gz"
    with tarfile.open(ruta_tar, "w:gz") as tar:
        tar.add(carpeta, arcname=os.path.basename(carpeta))
    try:
        ips = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
    except OSError:
        ips = []
    ip = ips[0] if ips else "<IP_DE_LA_PI>"
    print(f"\nResultados en: {carpeta}")
    print(f"Paquete:       {ruta_tar}")
    print("Para copiarlo al PC (en PowerShell, desde la carpeta del repo):")
    print(f"  scp {getpass.getuser()}@{ip}:{ruta_tar} pruebas/Raspberry/percepcion/laser/cvproj/calibracion/resultados/")


def main():
    a = leer_args()
    nombre = f"{datetime.now():%Y%m%d_%H%M%S}_{a.etiqueta}"
    carpeta = os.path.join(os.path.expanduser(a.salida), nombre)
    os.makedirs(carpeta, exist_ok=True)

    try:
        picam2, ctrl = abrir_camara(a)
    except Exception as e:
        sys.exit(f"No se pudo abrir la cámara: {e}\n"
                 "¿Sigue corriendo la torreta u otro programa con la cámara? -> sudo systemctl stop torreta")
    try:
        config = picam2.camera_configuration()
        info = {
            "nombre": nombre,
            "fecha_pi": datetime.now().isoformat(timespec="seconds"),
            "modelo": picam2.camera_properties.get("Model"),
            "sensor": str(config.get("sensor")),
            "pedido": {"shutter": a.shutter, "gain": a.gain, "awb": a.awb, "sat": a.sat,
                       "denoise": a.denoise, "fps": a.fps, "sensor": a.sensor},
            "controles_enviados": ctrl,
            "detector": {"umbral": a.umbral, "area_min": a.area_min, "area_max": a.area_max,
                         "max_manchas": a.max_manchas, "halo_radio": a.halo_radio,
                         "s_min": a.s_min, "rojo_min": a.rojo_min},
        }
        print(f"Cámara {info['modelo']} lista. Sensor: {info['sensor']}")
        descartar(picam2, 30)                       # que se apliquen los controles
        if a.barrido:
            modo_barrido(picam2, a, carpeta, info)
        else:
            modo_normal(picam2, a, carpeta, info)
    finally:
        picam2.stop()
        picam2.close()
    empaquetar(carpeta)


if __name__ == "__main__":
    main()
