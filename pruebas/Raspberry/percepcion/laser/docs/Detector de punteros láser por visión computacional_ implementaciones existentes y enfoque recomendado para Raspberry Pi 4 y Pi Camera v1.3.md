# Detector de punteros láser por visión computacional: implementaciones existentes y enfoque recomendado para Raspberry Pi 4 + Pi Camera v1.3

La forma más sencilla y robusta de detectar un punto láser en una Raspberry Pi 4 con la Pi Camera v1.3 (OV5647) usa OpenCV clásico, sin redes neuronales. Primero se bloquea la cámara en exposición muy corta, con ganancia y balance de blancos fijos. Después se umbraliza un núcleo saturado unido a un halo del color del láser, se obtienen las componentes conectadas y se calcula un centroide ponderado. Si hace falta más robustez, se añade parpadeo del láser con resta de frames. Así funcionan casi todos los proyectos abiertos que revisé, y el resto de técnicas (Hough circular, flujo óptico, CNN) solo compensa en escenas exteriores o con cámara en movimiento.

## TL;DR

- **Qué copiar:** no existe un repositorio "llave en mano" para RPi4 + picamera2 + pan-tilt jjRobots. Los proyectos abiertos (python-laser-tracker, OpenCV-Laser-Tracker, CVproj, sanette/laser, Laser-Pointer de syedfaizan06, sentry-turret) resuelven partes del problema con el mismo patrón: umbral de color/brillo, contornos y centroide. La única pieza que marca diferencia de verdad es controlar la exposición de la cámara.
- **Qué implementar:** usar picamera2 a 640×480, que en el kernel estándar da ≈58,9 fps con la OV5647, con ExposureTime de ~0,5–2 ms, AnalogueGain 1.0 y ColourGains fijos. La detección combina dos máscaras, "núcleo casi blanco" Y "halo rojo/verde alrededor", y elige entre los candidatos con un filtro de Kalman o alfa-beta. Para superficies blancas, reflejos y luces fuertes, la solución definitiva es modular el láser (encendido/apagado sincronizado) y restar frames. El control por software del puerto AUX de la placa jjRobots lo hace viable.
- **Lazo cerrado:** el software de jjRobots no trae visión; solo envía ángulos de azimut y altitud (sendAngles2) por serial o Wi-Fi. El lazo visual hay que escribirlo: error en píxeles → corrección en grados con un controlador P/PI, previa calibración píxel↔grado. Esto encaja bien con la repetibilidad de 0,1° de sus motores paso a paso.

## Key Findings

1. **Casi todo el código abierto usa la misma receta:** convertir a HSV o canales RGB, umbralizar, aplicar morfología, buscar contornos o componentes y calcular el centroide por momentos.\[1\] Las diferencias reales están en cómo se filtran los falsos positivos: AND de tres canales HSV, puntuación de candidatos por área y brillo, sustracción de fondo con "suavidad" del movimiento, o parpadeo del láser.\[2\]\[3\]
2. **El problema número uno es la saturación del sensor.** Con exposición automática, el centro del punto láser satura los tres canales y aparece **blanco**, no rojo o verde.\[4\]\[5\] Por eso los detectores que solo buscan tono fallan sobre superficies blancas. La revisión de Zakaria et al. (JATIT, 2014) concluye que la mayoría de los sistemas fallan cuando cambia la iluminación y que el punto "es difícil de detectar cuando está sobre un fondo blanco". También documenta que los investigadores **desactivan la exposición y el balance de blancos automáticos**: por ejemplo, obturación de 1/600 s más filtro rojo para poder umbralizar solo por intensidad, mientras que 1/30 s deja un rastro borroso.\[4\]
3. **El hardware óptico ayuda mucho y cuesta poco.** Un filtro pasabanda en la longitud de onda del láser (650 nm para el rojo típico, 532 nm para el verde) deja la escena casi negra salvo el punto.\[6\] El trabajo de Soetedjo et al. sobre un simulador de tiro con Raspberry Pi usó un filtro rojo de 630–650 nm y logró 27 fps con la Pi Camera frente a 17 fps con webcam, con una tasa de detección de disparos superior al 85 %.\[7\]
4. **La técnica más robusta frente a reflejos y lámparas es la modulación.** Si el láser se enciende en frames pares y se apaga en impares, la resta de frames aísla el punto con cualquier fondo. Esta idea aparece en patentes de luz estructurada, que encienden el láser "en cada frame par" mediante un microcontrolador sincronizado.\[8\]\[9\] También la usa la torreta *Autonomous_Face_Tracking_Laser_Turret*, que apaga y enciende el láser y resta ambos frames "para aislar el punto independientemente del fondo".\[10\] Su punto débil es el movimiento: la resta deja artefactos en bordes de alto contraste si la cámara o la escena se mueven.\[8\]
5. **ML/CNN no conviene para empezar en RPi4.** Existen trabajos con CNN para detectar el punto láser con fondo dinámico, por ejemplo Zhong et al., "Assistive Grasping Based on Laser-point Detection with Application to Wheelchair-mounted Robotic Arms" (*Sensors* 19(2):303, 2019, doi:10.3390/s19020303), que usa YOLOv3 en un PC con cámara ASUS Xtion y brazo Kinova Jaco y reporta que el punto láser "se detecta con casi 100 % de precisión en un entorno complejo". Pero un objeto de pocos píxeles es el peor caso para YOLO, y el coste de cómputo en una Pi 4 sin acelerador es alto. El método académico robusto más citado para exteriores con cámara móvil (Krstinić et al., *Sensors* 2014: Hough circular modificada + Lucas–Kanade) alcanzó solo 8–10 fps en un móvil y 20–24 fps en una estación de escritorio.\[11\]\[12\]
6. **La OV5647 entrega en el kernel estándar 640×480 a 58,92 fps**, 1296×972 a 46,34 fps, 1080p a 32,81 fps y 2592×1944 a 15,63 fps.\[13\]\[14\] El modo VGA a 90 fps de la cámara antigua no está en el driver estándar de libcamera.\[15\] Hay una propuesta en el foro de Raspberry Pi y un PR "Add 90fps support for VGA mode" en raspberrypi/linux, pero no pude confirmar que se haya fusionado.\[16\]\[17\]

## Tabla comparativa de implementaciones

| Proyecto | Lenguaje / licencia | Método de detección | Rendimiento / hardware reportado | Utilidad para tu caso |
|---|---|---|---|---|
| bradmontgomery/python-laser-tracker (https://github.com/bradmontgomery/python-laser-tracker) | Python 2 + OpenCV / MIT | HSV → umbral en H, S y V por separado → AND de las tres máscaras | Sin cifras; probado en Linux/macOS | Base mínima y didáctica; habría que portarla a Python 3/picamera2\[1\] |
| Ankur/OpenCV-Laser-Tracker (https://github.com/Ankur/OpenCV-Laser-Tracker) | Python 2.7, OpenCV 2.4.5 / sin licencia visible | Umbral de color + coordenadas; envío opcional por serial a Arduino para servos | Webcam USB | Muestra el puente visión→serial→servos; código antiguo\[18\] |
| JMare/CVproj (https://github.com/JMare/CVproj) | C++ / OpenCV | Cada blob brillante dentro de un rango de área pasa a ser candidato ("laserInfo") con puntuación ponderada; trackbars para ajustar umbrales, pesos y ganancias del controlador de gimbal | Muestra fps en modo debug | El mejor ejemplo de **puntuación de candidatos** + control de gimbal; buena referencia para C++\[3\] |
| sanette/laser (https://github.com/sanette/laser) | Python 3, OpenCV ≥3 / GPL-3.0 | Sustracción de fondo promediado + "detector de suavidad" (el movimiento de la mano no es errático); utilidad de calibración | Fondo estático, iluminación estable (sala de presentaciones) | Útil si la cámara está fija; no sirve si la cámara va montada en el pan-tilt en movimiento\[19\] |
| syedfaizan06/Laser-Pointer (https://github.com/syedfaizan06/Laser-Pointer) | Python + OpenCV + ESP32 (Arduino) | Umbral de color + filtro de contornos; calibración guardada en calibration.json; corrección de alineación en lazo cerrado | Cámara USB, dos servos, ESP32 | **El más parecido a tu objetivo** (apuntar y corregir con visión); su autor advierte que la luz y otros objetos rojos afectan la detección\[20\] |
| justinmulhall13/sentry-turret (https://github.com/justinmulhall13/sentry-turret) | Python + OpenCV, RPi 5 + ESP32-S3 | Detecta caras (YuNet/SFace) y **localiza el punto láser en el frame para corregir la puntería**; láser KY-008 de 650 nm y 5 mW; motores NEMA 17 | ~30 fps, ~10 ms de procesamiento por frame (RPi 5) | Demuestra corrección visual en tiempo real con steppers, como el jjRobots\[21\] |
| 999003252/Autonomous_Face_Tracking_Laser_Turret (https://github.com/999003252/Autonomous_Face_Tracking_Laser_Turret) | Python + OpenCV + Arduino | **Parpadeo del láser + resta de frames** para aislar el punto; luego, error cara↔láser → corrección de servos | Webcam + 3 servos | Implementación concreta de la modulación on/off\[10\] |
| MIT Media Lab – LaserVision (https://www.media.mit.edu/projects/laser-face/overview/) | Python | Filtro de color + umbral → máscara binaria; centroide por primer momento; dispara cuando el punto "parpadea" | Torreta 2-DOF con servos | Valida máscara de color + momentos y el uso del parpadeo como señal\[22\] |
| mirzasadbaig/Laser-Tracking-Pan-Tilt-Turret (https://github.com/mirzasadbaig/Laser-Tracking-Pan-Tilt-Turret) | Python + OpenCV, ESP32 + PCA9685 | Detecta un láser verde (objetivo) y uno rojo (propio); calibración píxel→ángulo | Lazo **abierto**; el error rojo-verde se mide pero no se usa | Buen ejemplo de calibración; muestra por qué hace falta cerrar el lazo\[23\] |
| wwwlinux79/omni-vision-laser-tracking (https://github.com/wwwlinux79/omni-vision-laser-tracking) | Python, **RPi 4 + OV5647 CSI** | ArUco para el blanco; prueba de pulso láser + detección del punto | RPi4 + Pico (MicroPython) | Mismo hardware de cámara que el tuyo\[24\] |
| danielmundi/laser-tracking (https://github.com/danielmundi/laser-tracking) | Python 3.4, OpenCV 3.1, RPi 2 | Transformación de coordenadas cámara→ángulos de servo (lazo abierto) | RPi 2 + PiCamera | Su "mejora futura" es justo detectar el láser para cerrar el lazo\[25\] |
| Adafruit pi-catlaser (Tony DiCola) | Python, RPi + controlador PWM I2C | Calibración manual de esquinas; clic → servo | RPi + 2 servos | Lista como mejora futura la calibración automática detectando el punto\[26\] |
| noshbar/LaserGunTargetCaster (https://github.com/noshbar/LaserGunTargetCaster) | Python + OpenCV | Detecta la primera aparición del impacto láser ("trigger on change") | Webcam | Útil para impactos discretos (tipo tiro), no para seguimiento continuo\[27\] |
| Krstinić et al., *Sensors* 2014 (doi:10.3390/s141120112) | Paper | Hough circular modificada para candidatos + análisis de movimiento con Lucas–Kanade | 8–10 fps en un Galaxy Note 3; 20–24 fps en escritorio; 96 % de precisión a <5 m | Para exteriores con cámara en movimiento; demasiado pesado como primera opción en una Pi\[11\]\[12\]\[28\] |
| Soetedjo et al. (ICEECS 2014; simulador de tiro) | Paper, RPi + OpenCV | Umbral de intensidad/HSI; filtro rojo de 630–650 nm | 18 fps con webcam en una RPi montada en el arma ("The processing speed of 18 fps could be achieved for real time implementation"); 27 fps con Pi Camera vs 17 fps con webcam | La referencia académica más cercana a RPi + Pi Camera |
| Wang, Yang, Gupta y Bai (2020), capítulo de Springer (doi:10.1007/978-3-030-17795-9_43) | Paper | Flujo óptico Lucas–Kanade piramidal (PLK) para detección + filtro de Kalman extendido para seguimiento en video de baja resolución y fondo variable | — | Base teórica para el seguimiento con Kalman |

## Details

### 1. Técnicas y cuándo usar cada una

**a) Control de exposición (obligatorio).** Es la técnica de mayor impacto. Con exposición corta el fondo se oscurece, el punto láser (mucho más brillante por unidad de área) sigue visible y el halo conserva su color. En el foro de OpenCV la recomendación estándar es "subexponer la imagen", porque el láser es más potente que la luz ambiente, y luego binarizar, limpiar con morfología y usar `connectedComponentsWithStats` para los centroides.\[29\]\[30\] La revisión de JATIT documenta que los sistemas fiables apagan la exposición y el balance de blancos automáticos, ya que esos algoritmos cambian los parámetros de forma impredecible.\[4\]

**b) Núcleo saturado + halo de color (en lugar de buscar solo el tono).** El centro del punto suele salir blanco por saturación.\[5\] Nate Hough, en "Detection and Location System for Laser Interference with Aircraft" (diciembre de 2016, cámara de 1024×1024), describe exactamente esto: el medio del punto láser "aparece blanco", mientras que el borde "no está saturado y el color del láser es detectable"; su criterio de confirmación declara un impacto láser si el valor medio del canal verde es significativamente mayor que el de los canales azul y rojo. Para tu detector: máscara A = píxeles con V (o el máximo de RGB) cerca de la saturación; máscara B = píxeles con dominancia de color (rojo: R − max(G,B) > umbral; en HSV el tono rojo envuelve 0/180, así que hay que unir dos rangos).\[31\] Un candidato válido es un blob de A cuyo anillo dilatado contiene suficientes píxeles de B. Esto descarta lámparas y reflejos blancos (núcleo blanco sin halo rojo) y objetos rojos mate (halo sin núcleo saturado).

**c) Espacio de color.** El artículo "Webcam-based Laser Dot Detection Technique in Computer Remote Control" (Journal of Science and Technology, Vietnam, vol. 48, n.º 4, 2010, pp. 73-81) reporta que HSI describe mejor el punto láser que RGB: redujo los falsos positivos por ruido de luz en un factor de 10 y alcanzó un 82 % de precisión media. En la práctica, HSV de OpenCV o una métrica R − max(G,B) sobre BGR rinden parecido y son más baratas.

**d) Diferencia de frames / sustracción de fondo.** Funciona si la cámara está quieta (sanette/laser), pero con cámara montada en el pan-tilt, que es tu caso probable, cada movimiento cambia el fondo entero.\[19\] Úsala solo en la variante sincronizada con el láser (punto e) o con la cámara fija y separada del mecanismo.

**e) Modulación / parpadeo del láser.** Se enciende el láser en frame N y se apaga en N+1. El punto es |N − (N+1)| filtrado por umbral. Una patente de detección de obstáculos con luz estructurada describe un microcontrolador que cuenta pulsos de sincronismo de la cámara y "pulsa el láser durante el tiempo apropiado en cada frame par", y advierte que la diferencia de frames sola deja artefactos brillantes en bordes de alto contraste si hay pequeños movimientos.\[8\]\[9\] Con picamera2 no tienes una señal de sincronismo de hardware sencilla en la v1.3, pero puedes alternar el láser por GPIO, o por el comando AUX de la placa jjRobots, y etiquetar cada frame según el estado vigente usando `SensorTimestamp` de los metadatos. La placa DEVIA de jjRobots puede controlar por software un láser o luz de 12 V y hasta 0,5 A en su puerto AUX, así que la modulación es viable sin hardware extra.\[32\] Si el pan-tilt se mueve rápido, aplica la resta solo cuando el mecanismo esté quieto o en una ROI pequeña alrededor de la predicción.

**f) Filtro óptico pasabanda.** Un pasabanda de 650 nm para el láser rojo (por ejemplo, el MidOpt BN650: rango útil de 638–672 nm, FWHM de 50 nm, transmisión ≥85 %) o de 532 nm para el verde vuelve la escena casi negra.\[6\] El blog de un escáner láser DIY estima unos 50 CAD por filtro de marca y menciona filtros genéricos de 650 nm en Amazon/eBay.\[33\] Hay un problema práctico: la Pi Camera v1.3 tiene lente M6 fija muy pequeña, así que el filtro debe ir delante del módulo, sujeto con un soporte impreso. Un trozo de gel o acrílico rojo es una alternativa barata y parcial.

**g) Blob detection y centroide subpíxel.** Usa `cv2.connectedComponentsWithStats` (más rápido que `findContours` para esto), filtra por área (p. ej. 2–400 px a 640×480, según distancia y potencia) y por circularidad o relación de aspecto.\[30\]\[34\] Los punteros en movimiento con exposición larga dejan trazos alargados, otro motivo para usar exposición corta. El centroide subpíxel se obtiene con momentos ponderados por intensidad (`cv2.moments` sobre la ROI en escala de grises, no sobre la máscara binaria). En el foro de Raspberry Pi se recuerda que un punto de varios píxeles permite precisión subpíxel del centro.\[35\]

**h) Seguimiento.** Krstinić et al. señalan que normalmente el seguimiento se hace "concatenando detecciones secuenciales sin explotar relación temporal".\[12\] Con un Kalman de velocidad constante (`cv2.KalmanFilter`, 4 estados) o un filtro alfa-beta puedes (1) limitar la búsqueda a una ROI alrededor de la predicción, lo que baja el coste y los falsos positivos, (2) elegir el candidato más cercano a la predicción cuando hay varios y (3) mantener una estimación durante uno o dos frames de oclusión. CVproj implementa la idea complementaria de puntuar candidatos con pesos configurables.\[3\]

**i) ML/CNN (YOLO, etc.).** Reservar para escenas abiertas con fondo dinámico donde fallen las técnicas anteriores. Si se intenta, conviene un detector ligero sobre una ROI pequeña, entrenado con datos propios capturados con la misma exposición fija. No es lo más simple ni lo más rápido en una RPi4 sin acelerador.

### 2. Problemas típicos y su solución

| Problema | Causa | Solución recomendada |
|---|---|---|
| Punto blanco sobre superficie blanca | Saturación del sensor; el tono se pierde | Exposición corta + regla núcleo+halo; filtro pasabanda; modulación on/off |
| Lámparas, ventanas, sol | Fuentes más brillantes que el láser | Exigir halo de color; filtro de área/circularidad; ROI por Kalman; filtro óptico; modulación |
| Reflejos especulares del propio láser | Superficies brillantes o metálicas | Elegir el blob más cercano a la predicción o el de mayor puntuación; ignorar blobs secundarios débiles |
| Objetos rojos (o verdes) | Color sin brillo excesivo | Exigir núcleo casi saturado; con exposición corta, los objetos mates quedan oscuros |
| Láser verde vs rojo | El verde de 532 nm se percibe mucho más brillante; según la revisión de JATIT, es "50 veces más brillante" que el rojo de igual potencia; satura más el sensor\[4\] | Con verde, exposición aún más corta y halo en el canal G; con rojo de 650 nm la señal es menor; filtro de 650 nm si hay luz ambiente fuerte |
| Motion blur / trazos | Exposición larga | ExposureTime ≤1–2 ms; aceptar blobs elípticos si el movimiento es rápido |
| Parpadeo de iluminación (50 Hz en Chile) | Luz fluorescente o LED a 100 Hz | Con exposición manual, usar múltiplos de 10 ms solo si hace falta exponer largo; con exposición corta, filtrar por halo |
| Falsos positivos aislados | Ruido, píxeles calientes | Apertura morfológica 3×3, área mínima, confirmación en 2–3 frames consecutivos |

### 3. Raspberry Pi 4 + Pi Camera v1.3 (OV5647) con picamera2/libcamera

**Modos y fps.** `rpicam-hello --list-cameras` en una Pi 4B reporta para la ov5647: 640×480 a 58,92 fps, 1296×972 a 46,34 fps, 1920×1080 a 32,81 fps y 2592×1944 a 15,63 fps\[14\] (kernels antiguos dan 43,25 y 30,62 fps en los dos modos intermedios).\[36\] El datasheet de la OV5647 dice VGA a 90 fps, y la cámara antigua (stack legacy) tenía ese modo.\[37\]\[38\] En el driver actual el modo VGA va a menor tasa de píxel.\[39\] En el foro de Raspberry Pi un usuario propuso reponer los 90 fps, y un ingeniero confirmó que con 0x3036 = 0x69 y tasa de píxel de 87,5 MHz se obtienen "90,16 fps".\[17\] Hay un PR "media: i2c: ov5647: Add 90fps support for VGA mode" en raspberrypi/linux, pero no pude confirmar que se haya fusionado.\[16\] **Planifica con ~59 fps (≈17 ms por frame)** salvo que compiles un kernel parcheado.

**Rangos de control.** Para el modo completo, libcamera reporta `ExposureTime: [130..969249]` µs, `AnalogueGain: [1.0..63.94]` y `ColourGains: [0..32]`.\[40\] Los límites cambian por modo, así que hay que leer `picam2.camera_controls` después de `configure()`. El manual oficial indica que AnalogueGain, ExposureTime, FrameDurationLimits y ScalerCrop dependen del modo.\[41\]

**Bloquear exposición, ganancia y AWB.** Según el manual de picamera2 y los ingenieros de Raspberry Pi:
- Llamar a `set_controls` **después** de `configure()`, porque `configure` borra los ajustes previos.\[42\]
- Fijar `ExposureTime` y `AnalogueGain` desactiva el AE automáticamente; fijar `ColourGains` desactiva el AWB. Un ingeniero desaconseja poner además `AeEnable=False` por problemas de secuenciación.\[42\]
- En versiones nuevas de libcamera hay un issue (#1269) donde `AeEnable` no se respeta. El workaround es `ExposureTimeMode=1` y `AnalogueGainMode=1` (manual).\[43\]
- La ganancia analógica puede aplicarse un frame después del tiempo de exposición.\[44\] Descarta unos frames tras cambiar controles y verifica con `capture_metadata()`.

**FPS reales y latencia.** No encontré una medición publicada de latencia captura→procesamiento con OV5647 + picamera2 + OpenCV en una Pi 4. Las referencias indirectas:
- La configuración de video de picamera2 viene a 30 fps por defecto si no se pide otra cosa (issue #880; con IMX219 se midieron 29,97 fps hasta fijar `FrameRate`).\[45\]
- `capture_array` copia la imagen completa y es relativamente lenta.\[45\]\[46\] A 640×480 no es un cuello de botella serio: en el foro se reportaron ~119 fps a 640×480 con conversión cv2 en una Pi 4 con la cámara HQ, y hasta ~180 fps sin preview.\[47\]\[48\]
- Para medir tu latencia real, compara `SensorTimestamp` de los metadatos con `time.monotonic_ns()` al terminar el procesamiento.
- Con 58,9 fps y un detector de umbral + componentes en ROI, que en NumPy/OpenCV ronda pocos milisegundos a 640×480 en una Pi 4, el lazo visual puede ir a la tasa de cámara. La latencia dominante será probablemente la mecánica de los steppers.

### 4. Pan-tilt en lazo cerrado y el proyecto jjRobots

**Qué trae jjRobots.** El "Remotely controlled laser pointer" de jjRobots es un robot de dos ejes (azimut/altitud) con dos motores NEMA 17 de 1,8° y correas, placa DEVIA (compatible con Arduino M0/Zero), repetibilidad de 0,1° y hasta 360°/s. El firmware es Arduino y el control, una app en Python 3.8 (pygame, serial, tkinter) que envía `sendAngles2(azimut, altitud, tiempo)` por USB-serial o Wi-Fi, más `sendCommand(b'JJAS', ...)` para velocidad y aceleración máximas.\[32\] **No incluye ningún software de visión**; los movimientos son por ángulos absolutos, patrones preprogramados o mando Xbox/PS4.\[49\] Tu RPi4 puede reemplazar al PC y hablar con la DEVIA por USB-serial usando las mismas funciones.

**Arquitectura recomendada del lazo:**
1. **Calibración:** mover el robot a una rejilla de ángulos conocidos (p. ej. 5×5), detectar el punto en cada posición y ajustar una homografía o un modelo lineal píxel↔(az, alt). Si la cámara está fija y separada del robot, la relación depende de la distancia a la superficie; si va montada junto al láser, el punto debería quedar casi fijo en la imagen y conviene una cámara fija externa. syedfaizan06/Laser-Pointer y mirzasadbaig muestran esta calibración guardada en JSON.
2. **Lazo abierto + corrección visual:** objetivo en píxeles → ángulos estimados por calibración → movimiento → medir el punto → error en píxeles → corrección incremental con P o PI y zona muerta de ~1–2 px, iterando hasta converger. Es el esquema de la "corrección de alineación en lazo cerrado" de syedfaizan06 y de la corrección de puntería de sentry-turret.\[20\]\[21\]
3. **Seguimiento (si el láser debe seguir otro punto, p. ej. otro puntero):** Kalman sobre el objetivo, anticipación de la latencia (predicción ~2–3 frames) y comandos con tiempo corto en `sendAngles2` para que los steppers no se queden atrás.
4. **Seguridad:** usar láser de clase 2 (≤1 mW) o 3R (≤5 mW) y nunca apuntar a personas, vehículos o aeronaves. En Chile también conviene revisar la normativa local sobre punteros láser.

## Recommendations

**Implementación por etapas (de lo simple a lo robusto):**

1. **Etapa 1 (un día):** picamera2 a 640×480 con `create_video_configuration(main={"size": (640, 480), "format": "RGB888"}, controls={"FrameRate": 58})`. El formato RGB888 de picamera2 queda en orden BGR en memoria, compatible con OpenCV. Después de `configure()`/`start()`, llamar a `set_controls({"ExposureTime": 1000, "AnalogueGain": 1.0, "ColourGains": (1.5, 1.5)})`. Ajusta ExposureTime entre ~200 y 3000 µs hasta que la escena quede oscura y el punto nítido.
2. **Etapa 2:** detector núcleo+halo:
   - `core = max(B,G,R) > T_sat` (p. ej. 230–250).
   - `halo = (R - max(G,B)) > T_col` para rojo (canal G para verde).
   - Apertura morfológica 3×3 → `connectedComponentsWithStats` → filtrar por área y relación de aspecto → exigir que el anillo dilatado del núcleo tenga ≥N píxeles de halo → centroide ponderado por intensidad en la ROI.
   - Si no hay núcleo saturado (láser débil a gran distancia), aceptar el blob de halo más intenso.
3. **Etapa 3:** Kalman de velocidad constante + ROI de búsqueda de ~80×80 px alrededor de la predicción; búsqueda global solo si se pierde el punto durante más de 3 frames.
4. **Etapa 4 (si hay reflejos/luces que aún engañan):** modular el láser por GPIO o por AUX de la DEVIA a la mitad de la tasa de frames y restar frames on−off dentro de la ROI. Si eso no basta, añadir un filtro pasabanda de 650 o 532 nm delante de la cámara.
5. **Etapa 5:** lazo cerrado con jjRobots: calibración píxel↔grados, control P/PI con zona muerta, envío por serial de `sendAngles2` desde la Pi.
6. **Solo si todo lo anterior falla en exteriores:** evaluar el enfoque de Krstinić (Hough circular + Lucas–Kanade) o un detector CNN ligero sobre ROI, aceptando bajar a ~10–20 fps.

**Lenguaje:** Python + NumPy + OpenCV basta para 59 fps a 640×480 en una Pi 4 si se trabaja sobre ROI y se evita mostrar la ventana de preview en cada frame. Pasa a C++ (como CVproj) solo si el perfilado muestra que el procesamiento supera ~10 ms por frame.

**Proyectos para leer primero:** syedfaizan06/Laser-Pointer (estructura de lazo cerrado y calibración), JMare/CVproj (puntuación de candidatos y ganancias de gimbal), Autonomous_Face_Tracking_Laser_Turret (parpadeo + resta) y el paper de Krstinić (estado del arte clásico y métricas).

## Caveats

- Ninguno de los repositorios revisados publica benchmarks rigurosos. Las cifras de fps vienen de READMEs o papers con hardware distinto (RPi 5, PC, móviles) y no se trasladan directamente a una RPi4 con OV5647.
- El estado del modo VGA a 90 fps en el kernel de Raspberry Pi OS no está confirmado; las citas del foro de Raspberry Pi provienen de fragmentos de búsqueda sin fecha visible.
- Los rangos de ExposureTime/AnalogueGain citados corresponden al modo de resolución completa; el modo 640×480 tiene límites propios que hay que leer en tiempo de ejecución.
- Varios repositorios (Ankur, bradmontgomery) usan Python 2 y OpenCV 2.x; sirven como referencia algorítmica, no como código reutilizable directo. Revisa la licencia antes de copiar: MIT (bradmontgomery), GPL-3.0 (sanette, que obliga a liberar derivados); otros no declaran licencia.\[19\]
- No verifiqué el contexto del usuario (jjRobots adaptado a RPi4); las recomendaciones de lazo cerrado asumen que la RPi se comunica por USB-serial con la placa DEVIA usando el protocolo de la app Python original.

## Sources

1. [python laser tracker](https://github.com/bradmontgomery/python-laser-tracker)
2. [GitHub - chenalan02/LaserPointerMotionDetection: An arduino laser pointer turret that aims at and tracks moving objects within its view. Uses a custom made background subtraction motion detection algorithm using OpenCV. · GitHub](https://github.com/chenalan02/LaserPointerMotionDetection)
3. [GitHub - JMare/CVproj: OpenCV codebase with goal of tracking laser pointer · GitHub](https://github.com/JMare/CVproj)
4. [A REVIEW ON LASER SPOT DETECTION SYSTEM ...](http://www.jatit.org/volumes/Vol70No2/18Vol70No2.pdf)
5. [(PDF) Laser pointers as interaction devices for collaborative pervaseve computing](https://www.researchgate.net/publication/244354938_Laser_pointers_as_interaction_devices_for_collaborative_pervaseve_computing)
6. [MidOpt® BN650 Narrow Red Bandpass Filter for Machine Vision](https://midopt.com/filters/bn650/)
7. [(PDF) Detecting Laser Spot In Shooting Simulator Using An Embedded Camera](https://www.researchgate.net/publication/297361011_Detecting_laser_spot_in_shooting_simulator_using_an_embedded_camera)
8. [Methods and systems for obstacle detection using structured light](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9002511)
9. [Methods and systems for obstacle detection using structured light](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9632505)
10. [GitHub - 999003252/Autonomous\_Face\_Tracking\_Laser\_Turret: A pan-tilt-tilt robotics project combining computer vision, Python, and Arduino · GitHub](https://github.com/999003252/Autonomous_Face_Tracking_Laser_Turret)
11. [Laser Spot Tracking Based on Modified Circular Hough Transform and Motion Pattern Analysis](https://dx.doi.org/10.3390/s141120112)
12. [Laser Spot Tracking Based on Modified Circular Hough Transform and Motion Pattern Analysis](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC4279473/)
13. [Raspberry Pi Camera vcgencmd Fix: Use rpicam-hello Instead](https://industrialmonitordirect.com/blogs/knowledgebase/raspberry-pi-ov5647-camera-not-detected-with-vcgencmd)
14. [Can't use rpicam - Raspberry Pi Forums](https://forums.raspberrypi.com/viewtopic.php?t=393026)
15. [Camera Module V1 (OV5647) 640×480 @ 90 FPS mode not available](https://github.com/raspberrypi/linux/issues/5309)
16. [Pull requests · raspberrypi/linux · GitHub](https://github.com/raspberrypi/linux/pulls)
17. [Proposal to add 640×480@90 FPS mode to OV5647 driver - Raspberry Pi Forums](https://forums.raspberrypi.com/viewtopic.php?p=2364893)
18. [GitHub - Ankur/OpenCV-Laser-Tracker: Track a laser pointer with OpenCV in Python](https://github.com/Ankur/OpenCV-Laser-Tracker)
19. [GitHub - sanette/laser: Laser pointer tracker · GitHub](https://github.com/sanette/laser)
20. [GitHub - syedfaizan06/Laser-Pointer: A pan-tilt tracking system that uses a camera and computer vision to aim at a target and control a two-axis mechanism. · GitHub](https://github.com/syedfaizan06/Laser-Pointer)
21. [GitHub - justinmulhall13/sentry-turret: Pan/tilt face-tracking turret running on a RaspberryPi 5 and ESP32-S3 · GitHub](https://github.com/justinmulhall13/sentry-turret)
22. [Project Overview ‹ LaserVision](https://www.media.mit.edu/projects/laser-face/overview/)
23. [GitHub - mirzasadbaig/Laser-Tracking-Pan-Tilt-Turret: Computer vision-based laser tracking system using Python, OpenCV, ESP32, PCA9685, and dual-axis servo control. · GitHub](https://github.com/mirzasadbaig/Laser-Tracking-Pan-Tilt-Turret)
24. [GitHub - wwwlinux79/omni-vision-laser-tracking: An indoor robotics project on closed-loop laser pointing and tracking. The design uses a three-wheeled omnidirectional base for yaw and a single-axis gimbal for pitch, with camera feedback to align a low-power laser spot with the center of a stationary or slowly moving marked target. · GitHub](https://github.com/wwwlinux79/omni-vision-laser-tracking)
25. [GitHub - danielmundi/laser-tracking · GitHub](https://github.com/danielmundi/laser-tracking)
26. [Raspberry Pi Wifi-Controlled Cat Laser Toy Created by Tony DiCola](https://cdn-learn.adafruit.com/downloads/pdf/raspberry-pi-wifi-controlled-cat-laser-toy.pdf)
27. [GitHub - noshbar/LaserGunTargetCaster: A tool to detect a laser pointer beam pointer on a target and send the result to a Chromecast device. · GitHub](https://github.com/noshbar/LaserGunTargetCaster)
28. [Laser Spot Tracking Based on Modified Circular Hough Transform and Motion Pattern Analysis - PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC4279473)
29. [Camera Calibration and Laser Detection - Uncategorized - OpenCV](https://forum.opencv.org/t/camera-calibration-and-laser-detection/20660)
30. [How to detect many small red laser dots correctly using CV? - Python - OpenCV](https://forum.opencv.org/t/how-to-detect-many-small-red-laser-dots-correctly-using-cv/4421)
31. [Red color Detector using opencv](https://github.com/sankalpsatpute/Red-color-Detector-using-opencv)
32. <https://jjrobots.com/remotely-controlled-laser-pointer/>
33. [Optical filtering](https://kionokitse.wordpress.com/diy-3d-laser-scanner/optical-filtering/)
34. [Range Finding](https://chmodux.wordpress.com/2012/04/16/range-finding/)
35. [2-wheel balancing (fast) line following robot - Raspberry Pi Forums](https://forums.raspberrypi.com/viewtopic.php?t=299797)
36. [It is not easy with raspi-cams \[SOLVED\] - Raspberry Pi Forums](https://forums.raspberrypi.com/viewtopic.php?t=365020)
37. [Confidential for truly Only datasheet PRELIMINARY SPECIFICATION 1/4" color CMOS](https://cdn.sparkfun.com/datasheets/Dev/RaspberryPi/ov5647_full.pdf)
38. [low-level interfacing to OV5647 - Page 3 - Raspberry Pi Forums](https://forums.raspberrypi.com/viewtopic.php?t=47798&start=50)
39. [How to modify a ko module? - Raspberry Pi Forums](https://forums.raspberrypi.com/viewtopic.php?t=383783)
40. [\[BUG\] RPi V1 camera's reported maximum ExposureTime incorrect? · Issue #562 · raspberrypi/rpicam-apps · GitHub](https://github.com/raspberrypi/rpicam-apps/issues/562)
41. [The Picamera2 Library](https://pip.raspberrypi.com/documents/RP-008156-DS-picamera2-manual.pdf)
42. [How to lock AWB with Picamera2 API - Raspberry Pi Forums](https://forums.raspberrypi.com/viewtopic.php?t=365052)
43. [\[BUG\] AeEnable control parameter is not respected · Issue #1269 · raspberrypi/picamera2 · GitHub](https://github.com/raspberrypi/picamera2/issues/1269)
44. [Raspberry Pi](https://datasheets.raspberrypi.com/camera/picamera2-manual.pdf)
45. [\[OTHER\] Achieve High FPS with Pi Camera v2 on Pi4: Is It Feasible?](https://github.com/raspberrypi/picamera2/issues/880)
46. [github.com](https://github.com/raspberrypi/picamera2/issues/740)
47. [High frame rate image acquisition for tracking purposes - Raspberry Pi Forums](https://forums.raspberrypi.com/viewtopic.php?t=369637)
48. [Picamera2 FPS - Raspberry Pi Forums](https://forums.raspberrypi.com/viewtopic.php?t=344880)
49. [Laser pointer robot (Remotelly controlled + Arduino + Python control APP + EXTRAS) by jjrobots - Thingiverse](https://www.thingiverse.com/thing:4917505/comments)
