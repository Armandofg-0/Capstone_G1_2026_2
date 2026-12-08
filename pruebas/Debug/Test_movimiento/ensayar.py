"""Corre pruebas del banco del lazo interno (src/main.cpp) y guarda cada una en un CSV.

Uso:
    python ensayar.py COM9 "quieto 1 10" "barrido 1" "escalon 1 0.3" "seno 1 2.8 0.19 10"
    python ensayar.py COM9 "s jitter 5" "s perdida 0.1" "seno 1 2.8 0.05"

Envía cada comando en orden, espera su línea FIN y guarda todo lo recibido en
datos/<fecha>_<comando>.csv. Los comandos que no son pruebas (s, p, i, d) solo muestran la
respuesta. Ctrl+C aborta la prueba en curso (envía 'q') y termina.
El modo "manual" (medir la relación a mano) es interactivo: úsalo con el monitor de PlatformIO.
OJO: al abrir el puerto la ESP32 se reinicia y vuelve a los parámetros de partida, así que los
"s ..." van en la misma llamada que las pruebas.
Después: python analizar.py   (requiere pyserial; analizar.py usa numpy y matplotlib)
"""
import os
import re
import sys
import time
from datetime import datetime

import serial

BAUDIOS = 921600
CARPETA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "datos")
PRUEBAS = ("quieto", "seno", "barrido", "escalon")
NOMBRE = {"0": "PAN", "1": "TILT"}


def leer_linea(puerto):
    linea = puerto.readline()
    return linea.decode("utf-8", errors="replace").strip("\x00\r\n") if linea else None


def esperar_listo(puerto, segundos=5.0, mostrar=True):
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
    if c[0] == "R" and len(c) >= 16:
        print(f"   R {c[1]:>2} {c[2]:9s} {NOMBRE.get(c[3], c[3]):4s} rms_e={c[5]:>7} max_e={c[6]:>7} "
              f"pp_enc={c[9]:>7} sobrepaso={c[10]:>6} t_as={c[11]:>4}ms cruces={c[12]:>3} "
              f"upasos/s={c[13]:>7} deriva neta={c[15]:>6}")
    elif c[0] == "F" and len(c) >= 12:
        print(f"   F {NOMBRE.get(c[2], c[2]):4s} f={float(c[3]):4.2f} Hz amp_cmd={c[5]:>7} ganancia={c[7]} "
              f"fase={c[8]:>7} deg retardo={c[9]:>6} ms")
    elif c[0] in ("T", "ABORT", "INICIO", "CFG") or c[0].startswith("#"):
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
        iniciada = False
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
                if linea.startswith("INICIO,"):
                    iniciada = True
                if linea.startswith("FIN,"):
                    return linea.endswith(",ok")
                if linea == "LISTO" and not iniciada:
                    print("   la ESP32 no arranco la prueba (ver mensajes de arriba)")
                    return False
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
        sys.stdout.reconfigure(encoding="utf-8")
    except AttributeError:
        pass
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)
    with serial.Serial(sys.argv[1], BAUDIOS, timeout=0.5) as puerto:
        if not esperar_listo(puerto):
            puerto.write(b"h\n")
            if not esperar_listo(puerto, 2.0):
                print("La ESP32 no responde (¿puerto o velocidad?)")
                sys.exit(1)
        try:
            for cmd in sys.argv[2:]:
                if cmd.split()[0] in PRUEBAS:
                    if not capturar(puerto, cmd):
                        print(f"La prueba '{cmd}' no terminó bien: se detiene la secuencia")
                        break
                    esperar_listo(puerto, 3.0, mostrar=False)
                else:
                    puerto.write((cmd + "\n").encode())
                    print(f"== {cmd}")
                    esperar_listo(puerto, 3.0)
        except KeyboardInterrupt:
            print("Interrumpido")


if __name__ == "__main__":
    main()
