# Capstone G1 2026-2 — Torreta pan-tilt

| Carpeta | Qué tiene |
|---|---|
| [`Proyecto_completo/`](Proyecto_completo/README.md) | **El sistema completo**: programa de la Raspberry (percepción, EKF, MPC, enlace y dashboard), firmware de la ESP32, configuración, servicio de systemd, documentación y pruebas automáticas. Es lo único que hace falta para operar la torreta. |
| `pruebas/` | Códigos para probar cosas puntuales, independientes del sistema completo. |
| `pruebas/Debug/` | Sketches de Arduino de la ESP32 (un `.ino` cada uno): pines DIR, movimiento de los motores, diagnóstico de los encoders y prueba de lazo cerrado con movimiento circular. `Barrido_Encoders/` (PlatformIO + `capturar.py`) registra el encoder contra los pasos, grado a grado, para medir ruido, resolución y saltos. |
| `pruebas/Raspberry/` | Detector del láser en desarrollo (`percepcion/laser/cvproj`, con su herramienta de calibración de cámara y sus documentos en `docs/`) y los seguidores KCF/CFAR (`seguidores/`). |

El detector de `Proyecto_completo/pi/1_percepcion/` nació de `pruebas/Raspberry/percepcion/laser/cvproj/`, pero son
copias separadas: cambiar uno no cambia el otro.
