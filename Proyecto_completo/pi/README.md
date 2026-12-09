# Raspberry Pi

El programa `torreta`, que corre en la Raspberry. Cada carpeta numerada es un paso del lazo que se
ejecuta en cada cuadro de la cámara, y cada una tiene su README:

| Carpeta | Qué hace |
|---|---|
| `main.cpp` | Programa principal: lee la configuración, abre la cámara y la UART, y por cada cuadro llama a los pasos 1 a 5 según el nivel (`vivo.nivel`) |
| [`1_percepcion/`](1_percepcion/) | Encuentra el blanco en la imagen (láser, avión o un objeto elegido con KCF) |
| [`2_estimacion/`](2_estimacion/) | EKF con modelo de Singer y su supervisor: dónde está el blanco y hacia dónde va |
| [`3_control/`](3_control/) | MPC (acados): plan de aceleraciones de pan y tilt |
| [`4_torreta/`](4_torreta/) | Une 2 y 3 con la ESP32: reloj, UART y trama del plan |
| [`5_dashboard/`](5_dashboard/) | Página web con el video y el estado del lazo (puerto 8080) |
| [`geometria/`](geometria/) | Modelo cámara-torreta que usan 2 y 3 |

**Niveles de operación:** 0 video y telemetría de la ESP32; 1 + detección; 2 + EKF; 3 + MPC sin
enviar los planes; 4 envía los planes y mueve la torreta.

Se compila con el `CMakeLists.txt` de `Proyecto_completo/` (ver su README). El programa solo se
compila si hay OpenCV; las bibliotecas de los pasos 2 a 5 también se usan en las pruebas de `tests/`.
