"""Corre la calibración del PI (src/main.cpp) y guarda cada prueba en un CSV.

Uso:
    python calibrar.py COM5 "g 0" "a 0"
    python calibrar.py COM5 "s vel 0.25 0.5 1 2" "s acel 80" "g pan" "a pan"

Envía cada comando en orden (una línea cada uno), espera su línea FIN y guarda todo lo recibido
en datos/<fecha>_<comando>.csv (líneas E, B, M, R, S, C... tal como llegan). Los comandos que no
son pruebas (s, p, i, c, d) no se guardan: solo se muestra la respuesta. Por la consola muestra
el texto (#), un resumen de cada ensayo (R) y de cada candidato (C).
Ctrl+C aborta la prueba en curso (envía 'q') y termina.

OJO: al abrir el puerto la ESP32 se reinicia y pierde lo medido en la sesión (la memoria de
candidatos y la base). Por eso conviene pasar todos los comandos en una sola llamada.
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
PRUEBAS = "gaxuz"  # comandos que mueven la torreta y terminan con FIN
NOMBRE = {"0": "PAN", "1": "TILT", "-1": "?"}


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
    if c[0] == "R" and len(c) >= 14:
        sentido = {"1": "ida   ", "-1": "vuelta", "0": "trasl."}.get(c[3], c[3])
        print(f"   R {sentido} {c[4]:9s} rms={c[5]:>8s} pico={c[6]:>8s} desfase={c[7]:>8s} "
              f"sobrepaso={c[10]:>7s} t_as={c[11]:>4s}ms J={c[13]} mrad")
    elif c[0] == "E" and len(c) >= 9:
        print(f"  E{c[1]} {NOMBRE.get(c[2], c[2])} kp={c[3]} ki={c[4]} tau={c[5]} aw={c[6]} v={c[7]} rad/s")
    elif c[0] == "C":
        print(f"== C kp={c[2]} ki={c[3]} tau={c[4]} aw={c[5]} -> costo {c[6]} (peor {c[7]}, media {c[8]}) [{c[9]}]")
    elif c[0] in ("IT", "REP", "MEJOR", "MEJOR_V", "ABORT", "INICIO") or c[0].startswith("#"):
        print("  ", linea)
    elif c[0] == "FIN":
        print("  ", linea, f"({n_m} muestras)")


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
                if linea.startswith("M,"):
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
