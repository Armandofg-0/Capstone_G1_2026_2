"""Captura las pruebas del barrido de encoders (src/main.cpp) a archivos CSV.

Uso:
    python capturar.py COM5 e p t P T

Envía cada comando en orden, espera su línea FIN y guarda todo lo recibido en
datos/<fecha>_<comando>.csv (las líneas M, P, B, REF... tal como llegan). Por la consola muestra
el texto (#), los resúmenes de punto (P, abreviados) y el final de cada prueba.
Ctrl+C aborta la prueba en curso (envía 'q') y termina.

Comandos: e estático, p/t barrido grado a grado pan/tilt, P/T continuo pan/tilt.
Requiere pyserial (pip install pyserial).
"""
import os
import sys
import time
from datetime import datetime

import serial

BAUDIOS = 921600
CARPETA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "datos")
NOMBRES = {"e": "estatico", "p": "barrido_pan", "t": "barrido_tilt", "P": "continuo_pan", "T": "continuo_tilt"}


def leer_linea(puerto):
    linea = puerto.readline()
    return linea.decode("utf-8", errors="replace").rstrip("\r\n") if linea else None


def esperar_listo(puerto, segundos=5.0):
    """Espera la línea LISTO (al abrir el puerto la ESP32 suele reiniciarse)."""
    fin = time.time() + segundos
    while time.time() < fin:
        linea = leer_linea(puerto)
        if linea is None:
            continue
        print(linea)
        if linea == "LISTO":
            return True
    return False


def capturar(puerto, cmd):
    os.makedirs(CARPETA, exist_ok=True)
    nombre = f"{datetime.now():%Y%m%d_%H%M%S}_{NOMBRES.get(cmd, cmd)}.csv"
    ruta = os.path.join(CARPETA, nombre)
    n_m = 0
    with open(ruta, "w", encoding="utf-8", newline="\n") as f:
        puerto.reset_input_buffer()
        puerto.write(cmd.encode())
        print(f"== {cmd} -> {ruta}")
        try:
            while True:
                linea = leer_linea(puerto)
                if linea is None:
                    continue
                f.write(linea + "\n")
                if linea.startswith("M,"):
                    n_m += 1
                    if n_m % 5000 == 0:
                        print(f"   {n_m} muestras")
                elif linea.startswith("P,"):
                    c = linea.split(",")
                    print(f"   punto eje={c[1]} idx={c[2]} sentido={c[3]} media={c[7]} desv={c[8]} "
                          f"rango={float(c[10]) - float(c[9]):.2f} agc={c[12]}")
                elif linea.startswith(("#", "ABORT", "REF", "INICIO")):
                    print("  ", linea)
                elif linea.startswith("FIN,"):
                    print("  ", linea, f"({n_m} muestras)")
                    return linea.endswith(",ok")
        except KeyboardInterrupt:
            puerto.write(b"q")
            print("   abortando...")
            fin = time.time() + 3
            while time.time() < fin:
                linea = leer_linea(puerto)
                if linea:
                    f.write(linea + "\n")
                    if linea.startswith("FIN,"):
                        break
            raise


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)
    with serial.Serial(sys.argv[1], BAUDIOS, timeout=0.5) as puerto:
        if not esperar_listo(puerto):
            # Si no se reinició al abrir, pide la ayuda para sincronizar.
            puerto.write(b"h")
            if not esperar_listo(puerto, 2.0):
                print("La ESP32 no responde (¿puerto o velocidad?)")
                sys.exit(1)
        try:
            for cmd in sys.argv[2:]:
                if not capturar(puerto, cmd):
                    print(f"La prueba {cmd} no terminó bien: se detiene la secuencia")
                    break
                esperar_listo(puerto, 2.0)
        except KeyboardInterrupt:
            print("Interrumpido")


if __name__ == "__main__":
    main()
