"""Graba el stream /eventos del dashboard de la Pi (nivel 4) a datos/<fecha>_<nombre>.txt.

Uso: python grabar.py [segundos=60] [nombre=mov]
Guarda tambien los parametros de ajuste vigentes en la Pi (cabecera '# ...').
Requiere dashboard.hz_paneles = 50 en la Pi para tener todos los cuadros.
"""
import subprocess, sys, time, pathlib

PI = "armandofg-0@10.12.194.1"
seg = int(sys.argv[1]) if len(sys.argv) > 1 else 60
nombre = sys.argv[2] if len(sys.argv) > 2 else "mov"
dir_ = pathlib.Path(__file__).parent / "datos"
dir_.mkdir(exist_ok=True)
out = dir_ / f"{time.strftime('%Y%m%d_%H%M%S')}_{nombre}.txt"

claves = r"^W_u\|^sigma_m\|^tau_m\|^latencia_camara\|^latencia \|^u_max\|^qd_max\|^hz_paneles\|^r_fov"
cmd = (f"grep '{claves}' ~/Torreta_Final/config/parametros.ini | sed 's/^/# /'; "
       f"ps -o lstart= -C torreta | sed 's/^/# arranque /'; "
       f"timeout {seg} curl -sN http://127.0.0.1:8080/eventos")
print(f"grabando {seg} s en {out} ...", flush=True)
with open(out, "wb") as f:
    subprocess.run(["ssh", "-o", "ConnectTimeout=5", PI, cmd], stdout=f)
txt = out.read_text(encoding="utf-8", errors="replace")
print("".join(l + "\n" for l in txt.splitlines() if l.startswith("#")), end="")
print(f"{sum(l.startswith('data') for l in txt.splitlines())} cuadros -> {out}")
