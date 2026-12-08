"""Corre las pruebas de suavidad de los pasos (src/main.cpp) y guarda cada una en un CSV.

Uso:
    python ensayar.py COM5 "b 0"
    python ensayar.py COM5 "s filtro 3" "b pan" "b tilt"
    python ensayar.py COM5 "s hist 0" "r 0 1 20" "s hist 0.3" "r 0 1 20"

Envía cada comando en orden (una línea cada uno), espera su línea FIN y guarda todo lo recibido
en datos/<fecha>_<comando>.csv (líneas P, M, R, Q, F, T... tal como llegan). Los comandos que no
son pruebas (s, p, i, d) no se guardan: solo se muestra la respuesta. Por la consola muestra el
texto (#) con el resumen de cada pase.
Ctrl+C aborta la prueba en curso (envía 'q') y termina.

OJO: al abrir el puerto la ESP32 se reinicia y vuelve a los parámetros de partida: pasa los "s"
en la misma llamada que las pruebas.
Después: python analizar.py
Requiere pyserial (pip install pyserial).
"""
import os
import re
import sys
import time
from datetime import datetime

import serial

BAUDIOS = 921600
CARPETA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "datos")
PRUEBAS = "bvrz"  # comandos que mueven la torreta y terminan con FIN


def leer_linea(puerto):
    linea = puerto.readline()
    return linea.decode("utf-8", errors="replace").strip("\x00\r\n") if linea else None


def esperar_listo(puerto, segundos=5.0, mostrar=True):
    """Espera la línea LISTO (al abrir el puerto la ESP32 suele reiniciarse)."""
    fin = time.time() + segundos
    while time.time() < fin:
        linea = leer_linea(puerto)
        if linea is None:
            continue
        if mostrar:
            print(linea)
        if linea == "LISTO":
            return True
    return False


def mostrar(linea, n_m):
    c = linea.split(",")
    if c[0] in ("ABORT", "INICIO") or c[0].startswith("#"):
        print("  ", linea)
    elif c[0] == "FIN":
        print("  ", linea, f"({n_m} líneas de datos)")


def nombre_archivo(cmd):
    limpio = re.sub(r"[^0-9A-Za-z.]+", "_", cmd.strip()).strip("_")
    return f"{datetime.now():%Y%m%d_%H%M%S}_{limpio}.csv"


def capturar(puerto, cmd):
    os.makedirs(CARPETA, exist_ok=True)
    ruta = os.path.join(CARPETA, nombre_archivo(cmd))
    n_m = 0
    with open(ruta, "w", encoding="utf-8", newline="\n") as f:
        puerto.reset_input_buffer()
        puerto.write((cmd + "\n").encode())
        print(f"== {cmd} -> {ruta}")
        try:
            while True:
                linea = leer_linea(puerto)
                if linea is None:
                    continue
                f.write(linea + "\n")
                if linea[:2] in ("M,", "F,", "R,", "Q,", "T,", "P,"):
                    n_m += 1
                    continue
                mostrar(linea, n_m)
                if linea.startswith("FIN,"):
                    return linea.endswith(",ok")
        except KeyboardInterrupt:
            puerto.write(b"q")
            print("   abortando...")
            fin = time.time() + 5
            while time.time() < fin:
                linea = leer_linea(puerto)
                if linea:
                    f.write(linea + "\n")
                    if linea.startswith("FIN,"):
                        break
            raise


def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8")  # consola de Windows
    except AttributeError:
        pass
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)
    with serial.Serial(sys.argv[1], BAUDIOS, timeout=0.5) as puerto:
        if not esperar_listo(puerto):
            puerto.write(b"h\n")  # si no se reinició al abrir, pide la ayuda para sincronizar
            if not esperar_listo(puerto, 2.0):
                print("La ESP32 no responde (¿puerto o velocidad?)")
                sys.exit(1)
        try:
            for cmd in sys.argv[2:]:
                if cmd.strip()[:1] in PRUEBAS:
                    if not capturar(puerto, cmd):
                        print(f"La prueba '{cmd}' no terminó bien: se detiene la secuencia")
                        break
                    esperar_listo(puerto, 2.0, mostrar=False)
                else:
                    puerto.write((cmd + "\n").encode())
                    print(f"== {cmd}")
                    esperar_listo(puerto, 3.0)
        except KeyboardInterrupt:
            print("Interrumpido")


if __name__ == "__main__":
    main()
