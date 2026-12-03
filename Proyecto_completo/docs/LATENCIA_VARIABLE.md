# Latencia variable, UART y relojes distintos

Este documento describe el problema, lo que se midió y lo que quedó implementado: el MPC ([pi/3_control/](../pi/3_control/)), el firmware de la ESP32 ([esp32/](../esp32/)) y el lado de la Raspberry ([pi/4_torreta/](../pi/4_torreta/)). La sección 7 lista lo que se descartó de la especificación original y por qué. La 9, lo que falta hacer en el sistema real.

## 1. Contexto

- **El sistema.** Una torreta pan-tilt sigue un blanco a 50 fps:
  - un **lazo externo en la Raspberry**: cámara → detección → EKF ([pi/2_estimacion/ekf.c](../pi/2_estimacion/ekf.c)) → MPC ([pi/3_control/mpc.c](../pi/3_control/mpc.c), acados/HPIPM, Ts = 0,02 s, N = 10, horizonte de 0,2 s);
  - una **ESP32** que recibe por UART el plan de aceleraciones `U[N][2]` y mueve los motores.
- **El problema.** La latencia entre la medición y la ejecución del plan **no es constante**:
  - varía con el costo de cómputo del lazo externo;
  - la UART añade un retardo;
  - la Raspberry y la ESP32 tienen **relojes distintos**.

  Antes, el MPC compensaba una latencia **fija** (`cfg.latencia`) y suponía que el actuador aplicaba cada plan exactamente ese tiempo después.

## 2. Qué se midió

Las mediciones se hicieron en un banco de estrés a 50 fps, con la configuración por defecto del EKF y del MPC, promediando 6 semillas. La tabla da el error en imagen en px rms.

| Latencia real por ciclo | Sin sello: el actuador aplica el plan al llegar y el MPC declara la media | Con sello: cada plan lleva su instante de inicio t_a + L y el MPC declara L |
|---|---|---|
| 10–50 ms | 4,6 | 2,5 (L = 60 ms) |
| 5–80 ms | 11,3 | 3,2 (L = 90 ms) |
| 5–150 ms | 118: oscila y pierde el blanco | 4,9 (L = 160 ms), sin oscilación |
| 5–250 ms | 873: diverge | 55 (L = 200 ms, el tope actual): degradado, sin divergir |

Con latencia fija **no declarada** (`cfg.latencia = 0`):

| Latencia real | Error | Comportamiento |
|---|---|---|
| 20 ms | 2,5 px | bien |
| 40 ms | 61 px | oscila |
| 60 ms | 203 px | oscila |
| 100 ms | 453 px | oscila |

**Conclusión:** la estabilidad no exige una latencia constante. Exige que **el instante en que empieza cada plan sea conocido por ambos lados**.

**Costo del esquema con sello:** siempre se paga la latencia L completa. Por eso L debe ser el p99 de la latencia real, no su peor caso.

**Margen de robustez medido del MPC por defecto (W_u = 3):**
- tolera un error en la latencia declarada de al menos ±20 ms;
- tolera una ganancia del actuador de hasta 3× lo pedido.

## 3. El esquema implementado

1. **Una sola base de tiempo: el reloj de la ESP32** (`esp_timer_get_time()`, en µs).
2. **La ESP32 reporta su estado cada 10 ms**, con su `t_estado`.
3. **La Raspberry resuelve el MPC desde el último reporte:** `t_a = t_estado` y `x0 = (q, q̇)` comandados.
4. **Cada plan viaja con `t_inicio = t_estado + L`.** Como `t_estado` ya está en el reloj de la ESP32, los planes no necesitan conversión de reloj.
5. **El instante de captura de la cámara** (reloj de la Raspberry) se convierte al reloj de la ESP32. Se usa para el EKF y para interpolar la pose de la torreta.

**Qué cubre L.** L se cuenta desde `t_estado`, no desde la captura. Solo cubre la edad del último reporte (≤ 10 ms), el cálculo y la UART. El retardo de la cámara no entra en L: lo absorbe el EKF, que predice desde el instante de captura. En la simulación de lazo completo bastó **L = 20 ms**, en vez de los 160 ms de la tabla de la sección 2.

## 4. Contrato con el actuador

Está documentado en [pi/3_control/mpc.h](../pi/3_control/mpc.h). El MPC lo modela al adelantar x0 (`adelantar_x0`), y la ESP32 lo ejecuta ([esp32/src/plan.c](../esp32/src/plan.c)). Cualquier cambio tiene que hacerse en los dos lados.

- **Plan vigente en el instante s:** entre los planes que ya empezaron (`t_inicio ≤ s`) y ya llegaron, el de mayor `t_inicio`.
  - Un plan que llega antes de su `t_inicio` espera.
  - Uno que llega tarde entra en el nodo que le toca, `k = floor((s − t_inicio)/Ts)`. No se reinicia en k = 0.
  - Se descarta al recibirlo un plan con `t_inicio` no posterior al del vigente.
  - Se descarta también uno con `t_inicio` a más de 0,5 s en el futuro (`EJ_FUTURO_MAX`). Es un plan calculado con el reloj de antes de un reinicio de la ESP32: esperaría segundos y después bloquearía a los planes nuevos.
- **Fin de plan:** pasado `t_inicio + N·Ts` sin otro plan, cada eje frena por separado con `cfg.frenado·u_max` hasta velocidad 0 y queda quieto. Si se corta la comunicación, la torreta se detiene sola.
  - Antes, el MPC suponía u = 0 pasado el horizonte, es decir, velocidad constante sin fin. Este es el único cambio en la semántica del MPC.
  - `adelantar_x0` lo integra exacto por tramos, cortando el tramo en el instante en que la velocidad llega a 0.
- **Antes del primer plan:** u = 0.
- **El MPC supone que cada plan llega a tiempo.** Un plan tardío es un error que no se modela. Por eso L debe cubrir el p99.

## 5. Implementación

### 5.1 MPC ([pi/3_control/mpc.c](../pi/3_control/mpc.c), [pi/3_control/mpc.h](../pi/3_control/mpc.h))

- `adelantar_x0` modela el frenado de fin de plan.
- La deceleración sale de `aceleracion_de_frenado`: `cfg.frenado·u_max`, o `u_max` si `frenado` no está en (0, 1]. La usan también el plan de frenado sin blanco y la ESP32 (`A_FIN`).
- El contrato de la sección 4 está documentado en `mpc.h`.
- No cambiaron el QP, el solver generado ni la configuración por defecto.

### 5.2 Firmware de la ESP32 ([esp32/](../esp32/), proyecto de PlatformIO)

| Archivo | Qué hace |
|---|---|
| [src/main.cpp](../esp32/src/main.cpp) | Encoders AS5600, ISR de pasos de 50 µs, lazo interno (`ciclo_eje`) y límites de recorrido. Sale del sketch anterior, sin la referencia sinusoidal de prueba ni el observador alfa-beta |
| [src/plan.c](../esp32/src/plan.c) | Ejecutor de planes: la regla de la sección 4. C portable: lo prueban también las pruebas del PC |
| [src/protocolo.c](../esp32/src/protocolo.c) | Tramas de la UART (sección 5.4). El mismo archivo lo compila la Raspberry |
| [src/parametros.h](../esp32/src/parametros.h) | Límites de recorrido, `QD_MAX`, `U_MAX`, `FRENADO`, `TS_PLAN_US` y `BAUDIOS`: lo que comparten la ESP32 y el MPC (la Raspberry arma su configuración con `torreta_config_mpc()`) |
| [src/config.h](../esp32/src/config.h) | Pines, ejes y lazo interno de la ESP32 |

Una sola tarea de 1 ms, en el núcleo 1, hace todo en orden. Así no hacen falta colas ni candados:
1. lee los planes de la UART;
2. lee los encoders;
3. pide la aceleración al ejecutor;
4. cada 10 ms envía el estado;
5. avanza la referencia de cada eje: `q̇_ref = q̇_cmd + u·dt`, con el limitador y los topes de `ciclo_eje`.

La hora de cada tick se redondea a una grilla de 1 ms. Así los `t_inicio` (en ms enteros) y los nodos de los planes caen justo en un tick.

### 5.3 Raspberry ([pi/4_torreta/](../pi/4_torreta/))

| Archivo | Qué hace |
|---|---|
| [torreta.c](../pi/4_torreta/torreta.c) | Une EKF, MPC y enlace con la ESP32 en dos funciones: `torreta_recibir` y `torreta_cuadro` |
| [torreta.c](../pi/4_torreta/torreta.c), `reloj_*` | Convierte los instantes del reloj de la Raspberry al de la ESP32 (sección 5.5) |
| [torreta.c](../pi/4_torreta/torreta.c), `uart_*` | Solo Linux: abrir, leer y escribir el puerto serie, y `uart_ahora()` con CLOCK_BOOTTIME, el reloj de los timestamps de libcamera |

`torreta_cuadro(t_captura, z, sigma, trama, &largo)` hace, por cada cuadro:
1. lleva `t_captura` al reloj de la ESP32;
2. interpola la pose del encoder en ese instante con los últimos reportes;
3. corrige el EKF;
4. resuelve el MPC desde el último reporte;
5. arma la trama del plan.

Si dos cuadros usan el mismo reporte (cuadros que terminan casi juntos), el segundo plan empieza 1 ms después del primero. La ESP32 lo toma en ese instante y el MPC lo modela exacto. Si se usara el mismo `t_inicio`, la ESP32 descartaría el plan nuevo una vez empezado el anterior.

Si la ESP32 se reinicia, su reloj vuelve atrás. La Raspberry lo detecta y empieza de cero: EKF, planes recordados y reloj.

La cámara y la detección son del programa principal. Uso:
```c
torreta_iniciar(&t, &cfg_mpc, &cfg_ekf);   // cfg_mpc.latencia en ms enteros, p. ej. 0.020
fd = uart_abrir("/dev/serial0");   // GPIO14/15 de la Pi <-> GPIO4/15 de la ESP32 (Serial2)
// cada vez que haya bytes:   n = uart_leer(fd, buf, sizeof buf); torreta_recibir(&t, buf, n, uart_ahora());
// por cada cuadro:           torreta_cuadro(&t, t_captura, hay_det ? z : NULL, sigma, trama, &largo);
//                            if (largo) uart_escribir(fd, trama, largo);
```

### 5.4 UART

- **Velocidad:** 921600 baudios, 8N1.
- **Pines:** UART2 de la ESP32, RX = GPIO4 (desde TXD de la Pi, GPIO14, pin 8) y TX = GPIO15 (hacia RXD de la Pi, GPIO15, pin 10), más GND común. En la Pi, `/dev/serial0`. La UART0 de la ESP32 (USB) queda como consola a 115200.
- **Trama:** `A5 5A | tipo | carga de largo fijo según el tipo | CRC-16/CCITT` sobre el tipo y la carga, en little-endian. El largo fijo evita un campo de largo. La marca y el CRC bastan para resincronizarse.
- **Plan** (Raspberry → ESP32), 55 bytes (~0,6 ms):
  - `id` (2);
  - `t_inicio` en µs del reloj de la ESP32 (8);
  - `U[10][2]` en `int16` escalados por `u_max` (40).
- **Estado** (ESP32 → Raspberry), cada 10 ms, 40 bytes:
  - `t_estado` (8), `id` del plan vigente (2) y banderas (1);
  - `q` y `q̇` comandados: el x0 del MPC;
  - `q` del encoder: la pose real, la que necesita el EKF.
- **Banderas:** sin plan, frenando por fin de plan, encoder de pan o de tilt sin respuesta.

### 5.5 Sincronización de relojes

Hace falta convertir ~1 ms: con la torreta a 2 rad/s, 1 ms de error en la pose es ~1 px.

- Cada reporte trae su `t_estado`. La Raspberry anota cuándo llegó.
- `t_estado − t_llegada` es el desfase menos el retardo del reporte, y ese retardo nunca baja del tiempo de transmisión de la trama.
- El reporte con la mayor diferencia en una ventana de 2 s es el de menor retardo. De ahí: `desfase = max(t_estado − t_llegada) + retardo_min`.
- **Error que queda:**
  - el retardo mínimo del USB-UART que no se conoce (se puede medir una vez y sumar a `retardo_min`);
  - la deriva, que con 40 ppm y 2 s de ventana es a lo más 0,08 ms.
- Si la ESP32 se reinicia, se olvidan las muestras.

## 6. Pruebas

Las 7 suites corren con `ctest` (ver [README.md](../README.md) para compilar en Windows).

| Suite | Qué prueba |
|---|---|
| `mpc` | Las 29 pruebas anteriores, más dos nuevas. **`fin_de_plan_frena`**: el x0 adelantado coincide con el frenado en forma cerrada, con un eje que se detiene y otro que no. **`latencia_variable_con_sello_estable`**: lazo cerrado de 6 s con latencia de 5 a 150 ms y L = 0,16 s, donde el actuador es el ejecutor y el protocolo del firmware; resultado < 8 px, sin fallos del QP y sin vaivén |
| `ekf_mpc`, `geometria` | Sin cambios |
| `esp32` | Ejecutor: plan pendiente, tardío que entra en su nodo, descarte de viejos y del futuro lejano, frenado hasta quedar quieto. Protocolo: ida y vuelta, con basura y una trama corrupta en el flujo |
| `reloj` | Desfase de 3,7 s, deriva de 30 ppm y retardo de 0,25 a 2,5 ms: error < 0,5 ms tras 10 s. Con 10 % de reportes atascados 50 ms: < 1 ms. Además, reinicio de la ESP32 y entradas no finitas |
| `raspberry` | Lazo completo (ver detalle abajo) |

Detalle de la prueba `raspberry`:
- **Montaje:** la ESP32 se simula con el código del firmware, con el reloj desfasado 3,7 s. Los mensajes viajan entre 0,5 y 3 ms y cada cuadro tarda entre 10 y 60 ms en procesarse. El blanco se mueve a 0,3 rad/s y L = 20 ms.
- **Resultados:** ningún plan tardío, sin fallos del QP, un plan por cuadro, reloj a menos de 1 ms y 3,5 px rms (1,8 px si cada cuadro se procesa siempre a los 20 ms).
- **Reinicio de la ESP32 a mitad de la corrida:** el lazo se recupera solo.

El firmware compila con `pio run` en [esp32/](../esp32/). El puerto serie (`uart_*` en `torreta.c`) solo funciona en Linux y no se probó allí.

## 7. Qué se descartó de la especificación original, y por qué

- **`mpc_plan_ejecutado` (informar al MPC cuándo empezó de verdad un plan tardío).** La ESP32 solo puede informar la llegada de un plan después de recibirlo, con `t_llegada ≤ t_estado = t_a`. Pero el MPC integra desde `t_a` hacia adelante, así que esa información ya está en el estado medido. En lazo cerrado los resultados fueron idénticos con y sin informes. Se sacó del MPC y del protocolo, y no se implementó la variante de marcar un plan como "todavía no llega".
- **Ping/pong a 10 Hz con ajuste de recta (Cristian).** Ganaría menos de 1 ms frente al reporte de menor retardo, a cambio de un mensaje más en el protocolo y unas tres veces más código.
- **`t_llegada` en el reporte de estado.** Solo servía para `mpc_plan_ejecutado`.
- **Monitoreo en operación de la fracción de planes tardíos.** Necesitaba `t_llegada`. Para medir L basta una medición fuera de línea (sección 9).
- **Prueba `latencia_no_declarada_oscila`** (era opcional). Solo dejaba registrado el comportamiento de la tabla de la sección 2 y no verificaba código nuevo.

## 8. Límites de la garantía

- **No es una prueba formal de estabilidad.** El esquema convierte la latencia variable en una latencia fija y compensada exactamente, siempre que los planes lleguen antes de su `t_inicio`.
- **Errores que quedan:**
  - los planes tardíos (más allá del p99), que entran en el nodo que les toca;
  - el error de sincronización (~1 ms);
  - la diferencia entre la referencia que sigue la ESP32 y el doble integrador del MPC cuando actúan el limitador de aceleración o el frenado ante los límites de recorrido, que el MPC no modela. Ninguno debería actuar con un plan normal: `A_LIM` = 120 ≥ `U_MAX` y `A_FRENADO` = `U_MAX`, así que solo frenan si el plan mismo fuera a pasar un tope.
- **Para una garantía formal** se puede analizar el lazo cerrado lineal frente a un retardo incierto, por ejemplo con un análisis μ o con LMI. Es un trabajo aparte.

## 9. Lo que falta en el sistema real

1. ~~Configurar el MPC con los valores del firmware.~~ Hecho: `torreta_config_mpc()` los toma de [parametros.h](../esp32/src/parametros.h), el mismo header que usa la ESP32 (recorrido = límites − `MARGEN_LIMITE`, `qd_max`, `u_max`, `frenado` y `Ts`).
2. **Conectar la percepción:** `torreta_cuadro` con el timestamp de captura de libcamera, que está en el mismo reloj que `uart_ahora()`.
3. **Medir L:** durante unos minutos, registrar la llegada de cada plan a la ESP32 menos su `t_estado`. Elegir L = p99, redondeado hacia arriba al ms. Si L tuviera que superar 0,2 s, subir `MPC_HISTORIA`. La ESP32 ya lo mide: cada 10 s muestra por la consola USB (`pio device monitor`, 115200) el margen `t_inicio − llegada` acumulado desde el arranque (planes, tardíos, mínimo, p1 y mediana, en ms). Como llegada − `t_estado` = L − margen, la L mínima es la L actual (`mpc.latencia`) menos el p1 del margen.
4. **Opcional:** medir una vez el retardo mínimo del USB-UART y sumarlo a `retardo_min` del reloj.
