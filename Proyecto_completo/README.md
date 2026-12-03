# Torreta pan-tilt: seguimiento visual con MPC

Mantiene un puntero láser centrado en la imagen de una cámara montada en una torreta de dos ejes.

## Flujo

```
cámara → 1_percepcion → 2_estimacion → 3_control → 4_torreta ═UART═► esp32 → motores
                                                       ▲                 │
                                                       └──── estado ◄────┘
             5_dashboard: muestra todo lo anterior en una página web (puerto 8080)
```

| Carpeta | Qué hace |
|---|---|
| `pi/main.cpp` | El programa de la Raspberry: une 1 → 5 por cada cuadro, según el nivel (`vivo.nivel`) |
| `pi/1_percepcion/` | Detector del láser (cvproj): píxel del blanco. Estado y pruebas: [docs/DETECTOR_LASER.md](docs/DETECTOR_LASER.md) |
| `pi/2_estimacion/` | EKF con modelo de Singer: dónde está el blanco y cómo se mueve |
| `pi/3_control/` | MPC lineal (acados): aceleraciones de pan y tilt |
| `pi/4_torreta/` | Reloj de la ESP32, UART y EKF → MPC → trama del plan |
| `pi/5_dashboard/` | Servidor web y página |
| `pi/geometria/` | Proyección cámara-torreta (la usan 2 y 3) |
| `esp32/` | Firmware (PlatformIO): ejecuta los planes y reporta el estado |
| `config/` | `parametros.ini` (todo lo ajustable), `cvproj.txt` y el servicio de systemd |
| `docs/` | [DISENO.md](docs/DISENO.md) (modelo, interfaz, calibración), [LATENCIA_VARIABLE.md](docs/LATENCIA_VARIABLE.md) y el dashboard |
| `tests/` | Pruebas |

Las carpetas `codegen/` tienen código generado (no se edita a mano) y el script que lo genera.

## Compilar y probar

```sh
cmake -B build -DACADOS_DIR=<acados> [-DOpenCV_DIR=<opencv>/build]
cmake --build build --config Release
ctest --test-dir build -C Release
```

El programa (`build/torreta`) se compila solo si hay OpenCV. En Windows, `<acados>/lib` y `<acados>/bin` tienen que estar en el `PATH`.

## En la Raspberry

Con el proyecto en `~/Torreta_Final` y compilado: `sudo cp config/torreta.service /etc/systemd/system/ && sudo systemctl enable --now torreta`. El firmware se graba con `pio run -t upload` en `esp32/`.

## Regenerar el código

```sh
ACADOS_SOURCE_DIR=<acados> <acados>/venv/Scripts/python -I pi/3_control/codegen/mpc.py
python -I pi/geometria/codegen/geometria.py
python -I pi/2_estimacion/codegen/singer.py
```
