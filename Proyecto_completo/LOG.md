# Log del proyecto

Único lugar para registrar aprendizajes, compromisos e ideas. Cada entrada lleva fecha; lo más nuevo
va arriba dentro de cada sección. El código no cita este archivo: los comentarios se explican solos.

## Aprendizajes

- **2026-12-09: Láser: con la sala iluminada el denoise de color borraba el halo rojo.** Con luz el
  autoajuste baja la cámara a ~6600 µs y ganancia 1 (con 10000 µs y 8, la exposición validada en
  penumbra, todo queda quemado). El láser sobre el papel queda en 2x2 px, contraste 55 a 75 y gris
  (R, G y B suben igual): `--denoise auto` le borra el color a un punto tan chico, sin halo no pasa de
  ~58 puntos (mínimo 63) y se detectaba en 1 de 179 cuadros. Con `--denoise cdn_off` el halo vuelve
  (8 a 52 píxeles rojos) y se detecta con 80 a 100 puntos: 90 de 239 cuadros en vivo, ninguno fuera
  del punto. Para no tocar lo validado, el autoajuste apaga el denoise de color solo con ganancia
  hasta `cdnOffGananciaMax` (2, en cvproj.txt; 0 = nunca): en penumbra (ganancia 8) la cámara queda
  igual que antes, donde el ruido de color sí podría inventar halos. Visto de paso (ya pasaba con
  `--denoise auto`, ~1 cuadro de 180): una pareja de manchas sobre el reflejo de una lámpara en el
  borde izquierdo gana con el bono de pareja sin tener halo.
- **2026-12-09: General: los colores separan "se movió rápido" de "se fue y quedó el fondo".** Al
  elegir se anotan los colores del centro del recuadro que casi no están en su entorno (histograma
  HSV: 18 tonos x 3 saturaciones + 4 grises); una caja se acepta solo si su centro comparte
  `parecido_min` (0,30) de ellos. Va como veto en `KCFTracker::update()` (`verificar`), antes de
  mover y entrenar, así el modelo no aprende el fondo, y también filtra los candidatos de la grilla.
  Primero probé "fracción del centro con colores distintivos" con 2 saturaciones: la piel cae en las
  casillas del rojo poco saturado y el seguidor se enganchaba a la mano al reaparecer el avión. Con 3
  saturaciones e intersección de histogramas (cada casilla cuenta a lo más lo que pesaba al elegir)
  quedó: avión ≥ 0,4 en el 95 % de los cuadros; fondo y mano ≤ 0,21. Con `psr_caida` 0,25: 597/598 y
  474/532 bien, 0 falsos en las dos grabaciones (antes, el mejor umbral solo daba 299/598 o 211
  falsos). Un blanco sin colores distintivos (cubren < 15 % del centro) no se verifica y usa
  `psr_caida_sin_colores` 0,40. Costo: no se nota frente al ruido de medición (~3 a 5 ms en el PC).
- **2026-12-09: General: el blanco se perdía apenas elegido (primera prueba en la Pi).** `main.cpp`
  elige y procesa el mismo cuadro; el KCF contra su propia imagen da PSR ~5000 (lo normal en la
  cámara: 100 a 250) y ese primer PSR era la referencia, así que el cuadro siguiente caía bajo
  `psr_caida` y quedaba perdido para siempre, en búsqueda amplia. Los tests no lo veían porque
  procesaban desde el cuadro siguiente. Ahora `SeguidorGeneral` se salta el procesar() si recibe
  el mismo cuadro de la selección (test `seleccion_y_proceso_en_el_mismo_cuadro`). Ojo: el ruido
  de `video_sintetico.h` sale de un generador compartido, así que el orden de los tests cambia sus
  cuadros y `sale_y_vuelve_opuesto` es sensible a eso.
- **2026-12-09: General: la búsqueda amplia no cabe en 20 ms en la Pi.** En el PC cuesta ~10 ms por
  cuadro (7 detecciones: update con 3 escalas + 2 ventanas x 2 pruebas); en la Pi, 3 a 5 veces más.
  La cámara se lee en orden desde el pipe de rpicam-vid: un cuadro lento atrasa los siguientes, y
  el video se traba. Palancas: `ventanas_por_cuadro` 1 y `scale_step` 1. Falta medirlo en la Pi.
  Medido: siguiendo 13 ms, buscando 23,5 ms (2 ventanas) y 24 cuadros de cámara perdidos en 20 s.
  `ventanas_por_cuadro` = 1 no retrasa el re-enganche en la grabación; `scale_step` = 1 sí empeora
  (el avión pasó de ~160 a ~90 px).
- **2026-12-09: General: los umbrales del PSR sintéticos no sirven con la cámara.** Repetido sobre
  una grabación real (el avión rojo da la verdad de terreno): un blanco grande (~160 px, ventana
  512x394) aprende su entorno, y al reaparecer en otro lugar da 0,17 a 0,38 de la referencia (en
  los tests, ~1); el fondo da hasta 0,15. Con `psr_reenganche` 0,75 nunca se re-enganchaba: 0,30
  (re-engancha en ~4 s, sin falsos). En un movimiento rápido el PSR cae a ~0,28 y `psr_caida` 0,32
  lo daba por perdido: 0,25 no lo pierde, pero falta probar que siga detectando oclusiones.
  Segunda grabación (el avión pasa junto a la marca negra de la pizarra y sale): con 0,25 (y con
  0,32) el KCF se queda en el fondo con PSR normal (211 de 532 cuadros falsos); con 0,40, 7. Un
  movimiento rápido y "se fue y quedó el fondo" bajan el PSR igual (~0,3): ningún umbral sirve para
  las dos grabaciones. Queda 0,40 (enganchar el fondo es peor que perder el blanco). Lo resolvió
  la verificación de colores (entrada de arriba).
- **2026-12-09: Avión: con la exposición del láser el rojo se ve magenta.** El perfil avion usa
  `vivo.shutter`/`vivo.ganancia` (10000 µs, 8, pensados para el láser en penumbra): en el lab con
  luz la imagen queda sobreexpuesta y, contra los focos, el avión cae a tono 162..175 y saturación
  ~100. Con `tono_min` 172 se perdía 1 de cada 6 cuadros; con 162 y `tono_max` 4 se detecta en
  722/749 (simulado) y 95 % en vivo, a ~4 ms por cuadro. La mano llega a tono +4 y saturación ~124:
  por eso `saturacion_min` queda en 120. El palo también es rojo: corre el centroide ~8 px. Si
  hace falta más margen, la palanca es una exposición propia del perfil avion (sin tocar la del
  láser).
  Lejos (unos metros) el avión ocupa 56 a 320 px y `area_min_milesimas` 1 (307 px) lo descartaba
  (23/299 cuadros): con 0,1 (31 px), 279/299 simulado y 100 % en vivo. El área mínima no es lo que
  protege de la mano (da manchas de hasta ~1100 px): lo hace la elección por cercanía.
- **2026-12-09: KCF: el PSR cae rápido si la ventana está corrida.** La ventana coseno lo baja de
  ~120 a ~5 con 25 px de desvío diagonal, pero el pico ya ubica el blanco a menos de 2 px. Por eso
  la búsqueda amplia prueba cada ventana dos veces: en la grilla y re-centrada en el pico.
- **2026-12-09: KCF: el criterio relativo del PSR debe regir desde el primer cuadro.** Sin él solo
  queda el piso absoluto (5), y el fondo donde estaba el blanco da 5 a 10: recién elegido, una
  oclusión hacía que el KCF siguiera y aprendiera el fondo. El primer PSR no es atípico (~107
  contra ~120 después), así que el calentamiento de 12 cuadros del prototipo no protegía de nada.
- **2026-12-09: KCF: un objeto parecido da ~0,6 de la referencia del PSR y el blanco ~1.** Para
  re-engancharse lejos de donde se esperaba se exige `psr_reenganche` = 0,75.
- **2026-12-09: KCF en el PC:** `probar` ~2,1 ms, `update` ~8,5 ms (3 escalas + reentrenar). En la
  Pi puede ser 3 a 5 veces más lento. `scale_step = 1` deja `update` en ~1/3.
- **2026-12-09: Pruebas sintéticas de seguidores necesitan ruido de sensor por cuadro.** Con
  cuadros idénticos la referencia del PSR llega a ~5000 y nada calza.
- **2026-12-08: Supervisor del EKF.** Antes, una sola detección fuera de la puerta tras 3 cuadros
  sin corregir reiniciaba el EKF (un falso positivo bastaba para saltar), y Singer extrapolaba sin
  tope de deriva hasta reiniciarse a los 17 cuadros y frenar donde estuviera. El supervisor
  (`seguimiento.c`) lo resuelve con certeza, predicción acotada, confirmación de candidatas, volver
  y a cero. Con `radio_confirmar` = 8 px un blanco que reaparece en movimiento (~15 px por cuadro)
  nunca se confirmaba: se mide contra la extrapolación a velocidad constante y 30 px sigue
  descartando el ruido. La aceleración estimada por el EKF es ruidosa (~0,3 rad/s²) y frenaba la
  predicción a ciegas: se predice con aceleración cero.
- **2026-12-07: Oscilación del tilt en nivel 4 (~2,8 Hz, ±0,2 rad).** El firmware usaba
  `RELACION` 4,0 y la real es 3,2: la cámara medía 1,25 a 1,29 veces el giro del encoder. Se
  descartaron la latencia de la cámara (~10–20 ms), el backlash del tilt (~0,017 rad) y la ganancia
  del pan (≈ 0,94 tras corregir por cos).
- **2026-12-07: Planes que no llegaban a la ESP32.** La red del GPIO4 (RX de la ESP32) estaba en
  corto a bajo en la PCB; el RX pasó a GPIO34 con cable directo. El tilt aparecía con una vuelta de
  error: `vuelta_inicial()` elige la única vuelta que deja el ángulo dentro de los límites.
- **2026-12-07: Los motores encendían al arrancar.** La ESP32 arranca con EN en alto (DRV8825: EN
  activo en bajo) y los enciende con el primer plan; los apaga tras 2 s sin planes.
- **2026-12-07: El firmware de la ESP32 no usa consola USB.** Desde el PC solo se comprueba que
  grabó, no que corre. Montada en la PCB llegó a no enumerar por USB ("Device Descriptor Request
  Failed"); sola por USB funcionaba.
- **2026-12-02: Detector del láser por contraste local.** Umbralizar el brillo fallaba con
  lámparas: el umbral quedaba a su altura y la cámara bajaba la exposición hasta perder el láser.
  El top-hat del brillo (ventana de 25 px) deja lámparas y paredes en ~0 y el láser completo. En
  vivo sin láser: ~46–47 cuadros/s y 0 falsos positivos en 30 s. Con el láser en movimiento se
  detectó en el 46 al 74 % de los cuadros. Cada cambio de exposición reinicia `rpicam-vid` y pierde
  cuadros: como mucho uno por segundo y tras 10 cuadros fuera de rango.
- **2026-12-02: Calibración del MPC a 50 fps.** N = 10 (56 µs por ciclo en PC; con EKF el error
  crece con N), arranque en caliente 2, 3 bloques de condensación, `qp_tol` 10⁻⁴, `escala_costo`
  10⁻⁴, cotas de estado blandas con `W_cota` = 10 (exacta desde ~2). Con cotas duras, un QP
  infactible no frenaba al eje y una secuencia de ellos dejó a HPIPM en un bucle sin fin (por eso
  el tope de 40 iteraciones). 2000 corridas de Monte Carlo: 0 fallos de QP.
- **2026-12-02: W_u = 3.** Con 10⁻² el lazo era casi deadbeat: oscilaba con poco error de ganancia
  o de latencia y pasaba el ruido de detección a los motores. Con 3 tolera 3,2–4× de ganancia y
  ≥ 20 ms de error de latencia; con blancos que maniobran el error medio sube ~35 %. W_u = 1 es el
  punto intermedio si importa más la rapidez.
- **2026-12-02: EKF a 50 fps.** `sigma_m` 4 rad/s² y `tau_m` 0,5 s: con 0,5 rad/s² un blanco a
  5 rad/s² hacía reiniciar el filtro ~23 veces en 6 s. Los parámetros que cuentan cuadros
  (`max_fallos` 17, `ventana` 8) se escalan con la tasa. Con un 15 % de detecciones falsas
  repartidas ninguna configuración sigue al blanco.
- **Sin declarar la latencia, un solo ciclo de retardo basta para que el lazo oscile.** Lo que da
  estabilidad con latencia variable es el sello de tiempo: cada plan viaja con su instante de
  inicio en el reloj de la ESP32.

## Compromisos

- **2026-12-09: `pruebas/` simplificada.** Seis pruebas numeradas en orden de puesta en marcha, cada
  una con su README, todas sketches de Arduino salvo `6_Grabar_nivel4`. Se retiraron los bancos
  grandes con captura y `analizar.py` (Barrido_Encoders, Calibracion_PI, Suavidad_Pasos y el banco
  PlatformIO de Test_movimiento) y `generar_correccion.py`; quedan en el historial de git. Los
  sketches usan ahora `RELACION` {4,0; 3,2} y `CERO_ENC` {2198; 3609} (los viejos tenían los
  valores de antes del 2026-12-07). La prueba manual del detector del láser con capturas pasó de
  `tests/detector_laser` a `pruebas/7_Detector_laser`: `tests/` queda solo con lo que corre `ctest`.
- **2026-12-09: Perfil general (KCF + FHOG).** El usuario elige el blanco con un recuadro en el
  dashboard. Al perderlo: ventana anclada a la predicción del EKF y, tras `perdidos_ampliar`
  cuadros, búsqueda en grilla con el mismo filtro congelado (no un segundo modelo de apariencia).
  No se rinde: busca hasta re-engancharse o hasta otra selección. Un re-enganche falso es peor que
  quedarse perdido. El supervisor no se reinicia al elegir otro blanco: su confirmación rearranca
  el EKF. Sección `[kcf]` (no `[general]`, que es la sección implícita del ini).
- **2026-12-08: Supervisor del EKF genérico para los 3 perfiles** (laser, avion, general), con
  parámetros por perfil en `[seguimiento.<perfil>]`. Los valores son iniciales y se ajustan con
  grabaciones reales. Los falsos positivos persistentes se resuelven en el detector, no en el
  supervisor. El modo del supervisor va en la barra del dashboard, no sobre el video.
- **2026-12-07: El nivel 4 (motores) solo lo activa el usuario desde el dashboard.** Los `sudo` en
  la Pi los corre el usuario. Antes de cambiar archivos en la Pi, respaldarlos.
- **Rotación pura y planta cinemática.** El centro óptico está sobre la intersección de los ejes;
  estado [q; q̇], entrada q̈, la capacidad del motor solo entra por |u| ≤ u_max. Los límites de los
  ejes viven en `esp32/src/parametros.h`, compartido con el firmware, para que no queden distintos.
- **No se commitea sin autorización explícita del usuario.**

## Ideas y pendientes

- **2026-12-09: Perfil general: medir en la Pi** `ms_percepcion` siguiendo y buscando (nivel 1:
  tapar el objeto, sacarlo de cuadro). Riesgo: siguiendo podría pasar los 20 ms del cuadro.
- **2026-12-09: Perfil general: la selección se aplica a un cuadro más nuevo que el que vio el
  usuario.** Con un blanco rápido o la torreta girando, el KCF arranca corrido. Idea: congelar el
  lienzo al arrastrar, enviar el índice del cuadro y guardar los últimos ~15 cuadros en `main.cpp`.
- **2026-12-09: Perfil general, menores:** el barrido es lento con blancos chicos (~14 s con
  16 px); la grilla se reinicia mientras la predicción se mueve; un blanco que reaparece muy
  cambiado no se re-engancha (la referencia del PSR queda congelada); el estado alterna
  BUSCANDO/PERDIDO en el cuadro del candidato; las pruebas no imprimen nada al pasar; un `update`
  perdido igual evalúa las dos escalas que no puede aplicar.
- **2026-12-08: Falso positivo persistente** (un reflejo fijo varios cuadros) pasa la
  confirmación del supervisor: resolverlo en el detector.
- **2026-12-07: Verificar la ESP32 montada en la PCB y conectada a la Pi:** `esp_ok` = 1 en
  `/eventos`, tilt ≈ −0,65 en el tope inferior, `pinctrl lev 14` = 1. Si deja de enumerar por USB,
  revisar el cable al GPIO34 (que no toque 3V3, GND, VIN o VMOT) y la continuidad 3V3–GND.
- **2026-12-07: Grabar 30 s en nivel 4 con el láser fijo** y comparar con la grabación anterior
  (oscilación por eje y ganancia cámara/encoder, que en el tilt debería dar ≈ 1). Si queda
  oscilación, ajustar `W_u`, `u_max` o el PI de la ESP32 (`KP` 0,1, `KI` 5).
- **2026-12-07: Corregir `RELACION` del tilt de 4,0 a 3,2 en `pruebas/Debug`** (Barrido_Encoders,
  Calibracion_PI, Suavidad_Pasos). Propuesto, no hecho.
- **2026-12-07: En la Pi, devolver `hz_paneles` de 50 a 10** en `parametros.ini` (cambio temporal
  que solo existe allá).
- **2026-12-02: LED rojo del techo**, indistinguible del láser y quieto, así que el EKF no lo
  filtra. Opciones sin decidir: ignorar una zona de la imagen (solo con la cámara quieta) o
  descartar puntos rojos quietos por varios segundos (descartaría también el láser quieto).
- **2026-12-02: Mejorar la tasa de detección del láser en movimiento:** bajar el umbral mientras
  se sigue a 1/3 del camino entre el fondo y el láser, en vez de la mitad.
- **EKF con muchas detecciones falsas:** descartar el arranque de dos puntos si implica una
  velocidad inverosímil.
- **La FOV no se impone:** nada obliga a mantener el blanco en la imagen, salvo el peso W_s. El
  costo angular aproxima el error de imagen solo cerca del centro.
- **Cerca de los topes la ESP32 tiene un freno de seguridad que el MPC no modela.**
