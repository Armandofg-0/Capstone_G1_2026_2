# Capstone G1 2026-2 — Torreta pan-tilt

Torreta de dos ejes que mantiene un blanco (puntero láser, avión u objeto elegido) centrado en la
imagen de una cámara: Raspberry Pi con percepción, EKF y MPC, y una ESP32 que mueve los motores.

| Carpeta | Para qué |
|---|---|
| [`Proyecto_completo/`](Proyecto_completo/README.md) | **El proyecto**: programa de la Raspberry (`pi/`), firmware de la ESP32 (`esp32/`), configuración (`config/`), pruebas automáticas (`tests/`) y el log del proyecto (`LOG.md`). Es lo único que hace falta para operar la torreta. |
| [`pruebas/`](pruebas/README.md) | **Debug**: pruebas cortas e independientes para revisar una parte por separado (pines DIR, motores, encoders, lazo interno, grabar el nivel 4 y el detector del láser con fotos). |

Cada carpeta tiene su README. Las carpetas `codegen/` tienen código generado por un script y las
explica el README de la carpeta que las contiene.
