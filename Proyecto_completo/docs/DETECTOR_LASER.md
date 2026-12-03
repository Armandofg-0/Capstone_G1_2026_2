# Detector del láser: estado, cómo armarlo y cómo seguir

Estado al 2026-12-02. El detector de `pi/1_percepcion/` está reescrito con el método probado en vivo
en la Pi. Está instalado en la Pi en `~/Torreta_Final`, compilado, con las 7 pruebas pasando, y
probado en vivo **sin láser** (ver "Prueba en vivo en la Pi"). Falta probarlo con el láser.

## Qué cambió y por qué

El detector anterior umbralizaba el **brillo**. Con lámparas en la imagen fallaba de dos maneras:

- El umbral quedaba a la altura de las lámparas y el láser no pasaba.
- La cámara bajaba la exposición por las lámparas hasta que el láser casi desaparecía.

El detector nuevo usa el **contraste local**: el top-hat del brillo, es decir, cuánto más brilla cada
píxel que lo que tiene alrededor en una ventana de 25 px. Una lámpara o una pared es grande y queda
en ~0. El láser es un punto chico y queda completo.

Cada cuadro, `DetectorLaser::procesar` hace cinco pasos:

1. **Contraste local**: top-hat del brillo (máximo de B, G, R).
2. **Manchas**: umbral sobre el contraste, dilatación y una ficha por mancha. Se descartan las
   manchas pegadas a algo grande y claro (esquinas de lámparas, `contrasteFondoMaxPct`).
3. **Puntaje**: halo rojo, tamaño y redondez. Dos manchas cercanas forman una pareja (punto y reflejo).
4. **Ganador**: el mejor solitario o la mejor pareja, si supera su puntaje mínimo. Desde el nivel 2
   usa la puerta del EKF (ver "Integración con el EKF").
5. **Autoajuste**:
   - **Umbral**: buscando, se pone sobre el fondo del contraste, medido lejos de las lámparas.
     Siguiendo, se pone a mitad de camino entre el fondo y el láser.
   - **Exposición**: si la escena se sale de rango, el detector pide otra exposición. `main.cpp`
     reinicia `rpicam-vid` con ella.

### Integración con el EKF (puerta)

Desde el nivel 2, la información va en los dos sentidos:

- **Del EKF al detector:** antes de procesar cada cuadro, `main.cpp` llama a `torreta_puerta`
  (`pi/4_torreta/`). Esta función entrega el píxel donde el EKF espera el láser y su covarianza,
  calculados para el instante de captura con la pose del encoder interpolada. Es la misma elipse
  χ² al 99 % que dibuja el dashboard. Con eso el detector:
  1. Marca los candidatos que caen dentro de la puerta (en el estado del detector, "LASER … P").
  2. Elige primero entre ellos, con los mínimos de puntaje rebajados en `puertaRebajaMin` (10). Los
     distractores que están fuera de la puerta no compiten.
  3. Si dentro no hay ninguno, aplica la regla de siempre en toda la imagen. Así el EKF decide qué
     hacer con una detección lejana: la rechaza, o se reinicia desde ella tras 3 cuadros sin el
     blanco.
- **La puerta se ignora** si su radio mayor supera `puertaRadioMax` (60 px), porque el EKF está
  inseguro. También se ignora sin estado de la ESP32 o con el EKF sin iniciar.
- **Del detector al EKF:** sigue igual. `torreta_cuadro` recibe el píxel y `vivo.sigma_px`.

`puertaRebajaMin` se eligió con `tests/detector_laser` (columna "con puerta"). Esa columna pone la
puerta sobre el láser, o sobre el mejor distractor en las capturas sin láser (el peor caso):

| `puertaRebajaMin` | `laser_cerca_s10000_g2` | falsos en `sin_laser_s10000_g4` | falsos en `sin_laser_s1000_g1` |
|---|---|---|---|
| 0 (sin efecto) | 5/60 | 1/60 | 0/60 |
| **10** | **60/60** | **3/60** | **0/60** |
| 20 | 60/60 | 18/60 | 1/60 |
| 25 | 60/60 | 20/60 | 5/60 |

Riesgo conocido: si el EKF se engancha en un falso, la puerta lo sigue favoreciendo. La rebaja
chica y el tope de radio lo acotan. Además, el EKF necesita dos detecciones para iniciarse.

### Valores base y autoajuste

El parámetro `autoajuste` de `config/cvproj.txt` elige entre dos modos. Se puede cambiar con el
programa corriendo, porque el archivo se recarga solo:

- **`autoajuste 0`:** se usan los valores encontrados a mano. El umbral del contraste queda fijo en
  `umbralInicial` (105) y la cámara en la exposición de `vivo.shutter` y `vivo.ganancia` (10000 µs,
  ganancia 8). Si el autoajuste había movido la cámara, vuelve a esa exposición.
- **`autoajuste 1`** (el valor que queda en el archivo): se parte de esos mismos valores y el paso 5
  los ajusta. Al activarlo, el detector vuelve a medir la escena.

Decisiones tomadas con el equipo:

- **Solo rojo.** El azul y el verde solo daban falsos positivos (un LED, bordes de paneles, equipos
  del mesón). En todas las capturas el láser se ve con un núcleo blanco y un anillo rojo.
- **`ganadorMinPareja` = 65.** Con 50 ganaban parejas de manchas débiles del mesón.
- **`autoFondoMax` = 80.** Con 120, en una escena clara la cámara no bajaba la exposición.
- **Las pérdidas cuando el láser se mueve rápido las cubre el EKF.** Con 8 ms de exposición el
  láser sale como una raya, no como un punto.

## Archivos

| Archivo | Qué es |
|---|---|
| `pi/1_percepcion/detector.h`, `detector.cpp` | El detector. Solo hay un modo, sin herramientas de debug. |
| `pi/main.cpp` | `Camara::reabrir` y el bucle que aplica `exposicionPedida`. La exposición inicial sale de `vivo.shutter` y `vivo.ganancia`. |
| `config/parametros.ini` | `vivo.camara` ya no lleva `--shutter` ni `--gain`, que pasaron a `vivo.shutter = 10000` y `vivo.ganancia = 8`. Si `vivo.camara` los trae, el programa no arranca y lo avisa. |
| `config/cvproj.txt` | Parámetros del detector, con los valores probados. Se recarga en caliente si cambia. |
| `tests/detector_laser/` | `prueba_capturas.cpp` (prueba sin cámara) y 13 capturas reales de la Pi. |

La versión de desarrollo, con su modo sin ventanas y sus herramientas de debug, sigue en
`pruebas/Raspberry/percepcion/laser/cvproj/`. Con las 13 capturas de `tests/detector_laser/` más 2 de la
cámara apuntando sin láser (15 en total, 60 cuadros cada una) se comparó cuadro a cuadro con el
detector de este proyecto. Las dos versiones dan exactamente lo mismo.

## Armarlo en la Raspberry

Datos de la Pi:

- Dirección: `armandofg-0@10.12.194.1`. Desde el PC del equipo entra por ssh con clave.
- No tiene internet.
- `sudo` lo corre el usuario.
- El reloj está atrasado: hay que hacer `touch` a los archivos copiados antes de compilar, o make
  no los recompila.
- Hoy `torreta.service` corre el proyecto anterior (`~/control/build/torreta`). Mientras corre, la
  cámara está ocupada.

1. **Respaldar** lo que haya en la Pi antes de tocarlo (es la costumbre del equipo):
   ```sh
   cd ~ && tar czf respaldo_Torreta_Final_$(date +%F).tgz Torreta_Final   # si ya existe
   ```
2. **Copiar** el proyecto desde el PC. En CMD, desde la carpeta del repo:
   ```
   scp -r Proyecto_completo armandofg-0@10.12.194.1:Torreta_Final_nuevo
   ```
   Después, en la Pi, se reemplaza o se compara con `~/Torreta_Final`. Lo mínimo es
   `pi/1_percepcion/`, `pi/main.cpp`, `config/parametros.ini` y `config/cvproj.txt`.
3. **Revisar la configuración** en la Pi:
   - `config/cvproj.txt` debe ser el nuevo. El viejo trae `candAreaMax 40` y `areaEsperada 12`, que
     son del modo brillo y pisarían los valores buenos.
   - Si existe `config/ajustes.ini` (lo escribe el dashboard) y tiene `vivo.camara=... --shutter ...`,
     hay que sacarle `--shutter` y `--gain`. Si no, el programa lo aparta como
     `ajustes.ini.rechazado`.
4. **Compilar.** Falta confirmar dónde está acados en la Pi; búscalo con
   `find ~ -name libacados.so 2>/dev/null`.
   ```sh
   cd ~/Torreta_Final && find pi config CMakeLists.txt -type f -exec touch {} +   # reloj atrasado
   cmake -B build -DACADOS_DIR=<acados>
   cmake --build build -j3
   ctest --test-dir build
   ```
5. **Probar a mano, con la cámara libre.** El usuario detiene el servicio: `sudo systemctl stop torreta`.
   ```sh
   cd ~/Torreta_Final && ./build/torreta vivo.nivel=1
   ```
   Abre el dashboard en `http://10.12.194.1:8080` (o con un túnel ssh si `dashboard.escucha` es
   127.0.0.1). Revisa:
   - **Registro:** las líneas `camara: shutter … ganancia … (motivo)`. Al partir en ganancia 8
     debería bajar en 1 a 3 pasos (por ejemplo, a ganancia 2 y después a ~8000 µs con ganancia 1)
     y quedarse ahí.
   - **Estado del detector:** "LASER nn pts" cuando el láser está a la vista, y "BUSCANDO" sin él.
   - **Video:** sin círculo verde en lámparas, LEDs ni el mesón.
6. **Dejarlo como servicio**, cuando funcione: ver los comentarios de `config/torreta.service`.
   Ese servicio reemplaza al de `~/control`; los dos no pueden convivir.

## Prueba en vivo en la Pi (2026-12-02, sin láser)

Proyecto en `~/Torreta_Final`, ESP32 conectada y `torreta.service` sin instalar, así que la cámara
estaba libre. Comando: `./build/torreta vivo.nivel=1`.

- **Con `autoajuste 0` (15 s):** la cámara no cambió.
- **Al cambiar a `autoajuste 1` en marcha:** un solo cambio, `shutter 10000 us, ganancia 2.8
  (buscando, escena clara)`, y después estable.
- **Rendimiento:** ~46 a 47 cuadros/s.
- **Falsos positivos:** 296 muestras del estado (30 s a 10 Hz), todas "BUSCANDO".
- **Al detenerlo con SIGTERM** se imprime "la camara dejo de entregar cuadros". Es la forma normal
  de salir: el `fread` del pipe se interrumpe.

## Probar sin cámara (en el PC, solo hace falta OpenCV)

```sh
cd Proyecto_completo/tests/detector_laser
g++ -O2 -std=c++17 prueba_capturas.cpp ../../pi/1_percepcion/detector.cpp -I../../pi/1_percepcion \
    -o prueba $(pkg-config --cflags --libs opencv4)
./prueba capturas/*.png
```

En Windows sirve WSL (Ubuntu con `libopencv-dev`). Resultado esperado al 2026-12-02:

```
captura                           laser  posicion     con puerta  camara pediria
laser_cerca_s10000_g1.png         60/60  (408,278)         60/60  -
laser_cerca_s10000_g2.png          5/60  (449,252)         60/60  shutter 10000, ganancia 1.1 (buscando, escena clara)
laser_cerca_s10000_g4.png         60/60  (432,279)         60/60  -
laser_cerca_s10000_g8.png          0/60  -                  0/60  shutter 10000, ganancia 2.0 (buscando, escena clara)
laser_cerca_s1000_g1.png          60/60  (427,266)         60/60  -
laser_cerca_s3000_g1.png          60/60  (407,271)         60/60  -
laser_cerca_s364_g1.png           60/60  (420,280)         60/60  -
laser_panel_s10000_g1.png         60/60  (131,409)         60/60  -
sin_laser_s10000_g1.png            0/60  -                  0/60  -
sin_laser_s10000_g4.png            1/60  (535,449)          3/60  shutter 10000, ganancia 1.3 (buscando, escena clara)
sin_laser_s1000_g1.png             0/60  -                  0/60  shutter 4000, ganancia 1.0 (buscando, escena oscura)
sin_laser_s3000_g1.png             0/60  -                  0/60  shutter 7894, ganancia 1.0 (buscando, escena oscura)
sin_laser_s300_g1.png              0/60  -                  0/60  shutter 1200, ganancia 1.0 (buscando, escena oscura)
```

Cómo leerlo:

- **Captura que importa:** `laser_panel` es la escena real a la exposición donde la cámara se
  estabiliza en vivo (~10 ms, ganancia 1).
- **Capturas `laser_cerca` con ganancia 2, 4 y 8:** son sobreexpuestas. Ahí el láser se corre en
  una mancha de más de 100 px, y en vivo la cámara sale de esas exposiciones sola.
- **Exposición simulada:** la prueba no cambia la imagen cuando el detector pide otra exposición,
  así que después de un pedido los números no representan lo que pasaría en vivo.

Si cambias el detector, esta tabla debería seguir igual. Si cambia, revisa que sea a propósito.

## Pendientes y problemas conocidos

- **Puerta del EKF sin probar en vivo.** En la corrida en nivel 2 (2026-12-02) la ESP32 no mandó
  ningún reporte (`0 reportes`, `esp_ok 0`). Sin su pose y su reloj, `torreta_cuadro` no llega al
  EKF, así que el filtro no se inició y no hubo puerta. Hay que revisar la ESP32 (alimentación,
  firmware, cable a `/dev/serial0`) y repetir: con el láser a la vista debería aparecer "LASER … P".
- **Falta la prueba con el láser.** Hay que revisar que se detecte con la exposición a la que
  llega el autoajuste (ganancia ~2,8 en la sala).
- **LED rojo del techo.** En la sala hay un LED rojo pequeño en el techo, cerca de una lámpara.
  Es indistinguible del láser por forma y color, y no se mueve, así que el EKF no lo filtra. Hay
  dos opciones, todavía sin decidir:
  - Ignorar una zona de la imagen. Solo sirve si la cámara no se mueve.
  - Descartar puntos rojos que no se mueven por varios segundos. El problema es que también
    descartaría el láser si se deja quieto.
- **Pérdidas con el láser en movimiento.** En vivo el detector lo vio en el 46 al 74 % de los
  cuadros, según la corrida. Se decidió dejarlo así y confiar en el EKF. Si hace falta mejorar,
  el cambio más simple es bajar el umbral mientras se sigue el láser: a 1/3 del camino entre el
  fondo y el láser, en vez de la mitad (`ajustarUmbral`).
- **Cada cambio de exposición reinicia `rpicam-vid`** y se pierden unos cuadros. Por eso se cambia
  como mucho una vez por segundo, y solo tras 10 cuadros seguidos fuera de rango.
- **Sin commit.** Al 2026-12-02 todo esto está en la carpeta de trabajo, sin commit.

## Para seguir en otra conversación

Pega algo así:

> Lee `Proyecto_completo/docs/DETECTOR_LASER.md`. Quiero [compilar y probar el detector nuevo en la
> Pi / resolver el LED rojo del techo / …]. La Pi está en `armandofg-0@10.12.194.1`; los `sudo` los
> corro yo.

Para cualquier cambio al detector, corre antes y después `tests/detector_laser/prueba_capturas.cpp`
y compara con la tabla de arriba.
