# Pruebas automáticas

Pruebas del código del proyecto que corren en el PC, sin cámara, sin ESP32 y sin torreta. Se
compilan con el `CMakeLists.txt` de `Proyecto_completo/` y se corren con:

```sh
ctest --test-dir build -C Release
```

| Prueba | Qué comprueba |
|---|---|
| `test_geometria.c` | Proyección cámara-torreta y sus derivadas (`pi/geometria`) |
| `test_mpc.c` | MPC en lazo cerrado con una torreta ideal y un blanco que se mueve |
| `test_ekf_mpc.c` | EKF conectado al MPC con detecciones simuladas |
| `test_seguimiento.c` | Supervisor del EKF: blanco que se detiene, se tapa, reaparece o se pierde |
| `test_reloj.c` | Estimación del reloj de la ESP32 desde la Raspberry |
| `test_raspberry.c` | Lado de la Raspberry completo con una ESP32 simulada con el código del firmware |
| `test_registrar.c` | Datos que el dashboard muestra en cada nivel |
| `test_esp32.c` | Código portable del firmware: ejecutor de planes, protocolo y generador de pasos |
| `test_kcf.cpp` | Seguidor KCF sobre video sintético (solo con OpenCV) |
| `test_general.cpp` | Perfil general: oclusiones, salidas de cuadro y selección (solo con OpenCV) |

Archivos de apoyo: `prueba.h` (macros de prueba mínimas, sin dependencias), `blanco_singer.c / .h`
(blanco simulado con el modelo de Singer) y `video_sintetico.h` (cuadros sintéticos para los
seguidores).

Las pruebas que necesitan hardware están en `pruebas/`, en la raíz del repositorio.
