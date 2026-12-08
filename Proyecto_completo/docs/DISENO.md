# Diseño del MPC, el EKF y la interfaz

Detalle técnico que el [README](../README.md) deja fuera. La latencia variable y el sello de tiempo están en [LATENCIA_VARIABLE.md](LATENCIA_VARIABLE.md).

## Quién hace qué

| Tarea | Dónde |
|---|---|
| Modelo del blanco (Singer), corregir con detecciones, puerta χ² | `pi/2_estimacion/` |
| Reiniciar el estimador cuando la estimación ya no sirve (`max_fallos`, `sigma_perdido`) | `pi/2_estimacion/` |
| Decidir que no hay blanco y frenar (`MPC_SIN_BLANCO`, por `r_fov`) | `pi/3_control/` |
| Saturar la referencia al recorrido de cada eje (elevación y azimut) y elegir la vuelta del pan | `pi/3_control/` |
| Recuperarse de un x0 que no permite cumplir las cotas (fuera del recorrido, sobrevelocidad) | `pi/3_control/` |
| Proyección cámara-torreta | `pi/geometria/geometria.*` (compartida) |
| Llevar la captura al reloj de la ESP32 e interpolar la pose en ese instante | `pi/4_torreta/` |
| Ejecutar el plan vigente y frenar si se agota (si se corta la UART, la torreta se detiene sola) | `esp32/` (y el MPC lo modela) |
| Apagar los drivers si un eje sale de su recorrido | `esp32/` |

Las dos decisiones de "blanco perdido" no chocan. Si el EKF se reinicia, `ekf_predecir_blanco` entrega P infinita y el MPC responde con `MPC_SIN_BLANCO`. Si el EKF sigue vivo pero con incertidumbre mayor que la FOV, el MPC frena por su cuenta.

## Supuestos del modelo

- **Rotación pura.** El centro óptico está sobre la intersección de los ejes de pan y tilt, así que la distancia al blanco no influye en la imagen.
- **Planta cinemática.** Estado x = [q; q̇] con q = [θ_p; θ_t], entrada u = q̈ y doble integrador exacto con período T_s. Se supone que un lazo interno (por ejemplo, steppers con DDA) sigue fielmente la trayectoria comandada. La capacidad del motor entra solo por la cota |u| ≤ u_max: no hay restricción de torque.
- **Marcos y signos.** Marco del mundo F₀ fijo a la base, con ẑ₀ hacia arriba. La cámara en reposo mira hacia +x̂₀; en la imagen, x̂_c va a la derecha, ŷ_c hacia abajo y ẑ_c por el eje óptico. La cadena es R(q) = R_z(θ_p) R_c R_x(θ_t). El blanco se describe por su azimut λ y su elevación μ vistos desde la intersección de los ejes, ψ = [λ; μ]. Con q = ψ, el blanco queda en el punto principal s* = (c_u, c_v). Un blanco a la izquierda (λ > θ_p) se ve con u < c_u, y uno más alto (μ > θ_t) con v < c_v.

Si la otra torreta tiene otra convención de ejes, se cambian `Rc`, `Rx` y `Rz` en `pi/geometria/codegen/geometria.py` y se regenera `geometria_gen.c`. El MPC supone que la mirada que centra al blanco es q* = ψ y que el pan pesa cos²μ en la imagen (`pi/3_control/mpc.c`): con otra convención hay que revisarlo.

## Formulación (resumen)

Costo de cada etapa, con las referencias que exige el blanco predicho, q*_i = ψ̂_i, q̇*_i = ψ̂̇_i y u*_i = (q̇*_{i+1} − q̇*_i)/T_s:

- **Imagen (aproximada en ángulos):** W_s (f_u² cos²μ_i (q_pan − λ_i)² + f_v² (q_tilt − μ_i)²). Es el error de imagen linealizado alrededor del blanco centrado: con el blanco alto, un error de pan casi no lo mueve en la imagen. λ se toma en la vuelta más cercana al pan actual.
- **Corrección:** ‖u_i − u*_i‖²_{W_u}. No se paga por seguir al blanco, solo por corregir.
- **Terminal:** ‖x_N − x*_N‖²_P, con P de Riccati (LQR del doble integrador), calculada una vez al iniciar (con cos μ = 1).
- **Cotas:** |u| ≤ u_max es dura. Las de estado, q_min ≤ q ≤ q_max y |q̇| ≤ q̇_max (etapas 1 a N), son **blandas**: cada una lleva una holgura s ≥ 0 que se paga con W_cota·s + W_cota2·s²/2 (en múltiplos de W_s f²). Con W_cota = 10 la penalización es exacta: si desde x0 se pueden cumplir, el plan las cumple (peor violación medida: 10⁻⁶, la tolerancia del QP); si no (el eje está fuera de su recorrido, va sobre q̇_max o no tiene distancia para frenar antes del tope), el QP sigue siendo factible y las viola lo menos posible, frenando y volviendo al recorrido. `nm.recuperando` indica ese caso. Antes, con cotas duras, un QP infactible no frenaba al eje, y una secuencia de ellos dejó a HPIPM en un bucle sin fin.
- **Referencia dentro del recorrido:** ψ̂ se satura al recorrido de cada eje (con su velocidad en 0), y λ se toma en la vuelta más cercana al pan, salvo que otra deje al blanco más cerca del recorrido por más del radio angular de la FOV.

Con costo y dinámica lineales, el problema es un QP y una iteración da la solución exacta. Para blancos predecibles (predicción exacta y referencia admisible), el óptimo es u = u* y el seguimiento no tiene error.

Si tr P_ψ(t_a) > (r_fov/f)², el blanco se da por no ubicado: `mpc_resolver` devuelve `MPC_SIN_BLANCO` con un plan de frenado suave: deceleración `frenado`·u_max (0,25 por defecto), o la menor que haga falta para no pasar el tope del eje. Antes se frenaba en un solo cuadro, y cada reinicio del estimador era un para-arranca brusco.

## Argumentos de `mpc.py`

`python -I pi/3_control/codegen/mpc.py [T_s N escala_costo]`:

| Argumento | Por defecto | Qué es |
|---|---|---|
| `T_s` | `1/50` | Período de la dinámica discreta (s): 50 Hz. La cámara tiene que entregar a esa tasa (o `latencia` y el desplazamiento del arranque en caliente absorben cuadros perdidos) |
| `N` | `10` | Horizonte (nodos): 10 T_s = 0,2 s. Ver «Calibración a 50 fps» |
| `escala_costo` | `1e-4` | Factor común del costo (y de las holguras). No cambia el óptimo. Revisado a 50 fps: con 10⁻⁵ o menos se pierde precisión del QP; con 10⁻³, más iteraciones |

T_s y N quedan grabados en `mpc_codegen.h`. `MpcConfig.Ts` tiene que coincidir con T_s: si no, `mpc_iniciar` devuelve 0.

## Interfaz

**Con la ESP32 (`pi/4_torreta/torreta.h`).** Es lo que usa el programa principal de la Raspberry: hace por dentro todo lo del bloque siguiente.

```c
#include "torreta.h"                         // trae tambien uart_*

MpcConfig cfg = torreta_config_mpc();         // recorrido, qd_max, u_max, frenado y Ts de la ESP32
cfg.geo = (Geometria){fu, fv, cu, cv};        // intrínsecos de la cámara (px)
cfg.latencia = 0.020;                         // L, en ms enteros: p99 de (llegada del plan - t_estado)
ConfigEKF cfg_ekf = ekf_config_por_defecto();
static Torreta t;
if (!torreta_iniciar(&t, &cfg, &cfg_ekf)) { /* error */ }
int fd = uart_abrir("/dev/serial0");   // GPIO14/15 de la Pi <-> GPIO4/15 de la ESP32 (Serial2)

// Cada vez que haya bytes de la ESP32:
n = uart_leer(fd, buf, sizeof buf);
torreta_recibir(&t, buf, n, uart_ahora());
// Por cada cuadro (t_captura de libcamera, en el mismo reloj que uart_ahora):
uint8_t trama[PROTO_MAX];
int largo;
int estado = torreta_cuadro(&t, t_captura, hay_det ? z : NULL, sigma_px, trama, &largo);
if (largo > 0) uart_escribir(fd, trama, largo);

torreta_liberar(&t);
```

`torreta_config_mpc()` toma los valores de `esp32/src/parametros.h`, el mismo header que usa el firmware: recorrido = límites − `MARGEN_LIMITE` (pan −1,6757 a 1,8291 rad, tilt −0,3112 a 0,7067 rad), `QD_MAX`, `U_MAX`, `FRENADO` y `TS_PLAN_US`. Así los dos lados no pueden quedar distintos; para cambiar uno de esos valores, se cambia ahí y se regraba la ESP32. `estado` es lo que devuelve `mpc_resolver`, o `TORRETA_SIN_ESTADO` si todavía no llegó ningún reporte de la ESP32 (no hay plan).

**Sin la ESP32 (MPC y EKF directamente).**

```c
#include "ekf.h"
#include "mpc.h"

MpcConfig cfg = mpc_config_por_defecto();
cfg.geo = (Geometria){fu, fv, cu, cv};        // intrínsecos de la cámara (px)
cfg.q_min[0] = ...; cfg.q_max[1] = ...;       // recorrido real de los ejes (rad)
cfg.latencia = ...;                           // s hasta que el actuador ejecuta U (medida)
static Mpc nm;                               // ~varios kB: mejor estática
if (!mpc_iniciar(&nm, &cfg)) { /* error */ }

static EKFPieza ekf;
ConfigEKF cfg_ekf = ekf_config_por_defecto(); // calibrada a 50 fps (ver «Calibración del EKF a 50 fps»)
ekf_iniciar(&ekf, &cfg_ekf, &cfg.geo);        // la MISMA geometría que el MPC
MpcBlanco b = {.predecir = ekf_predecir_blanco, .ctx = &ekf};

// En cada ciclo:
if (hay_deteccion) {
    MedicionEKF m = {t_m, {u, v}, sigma_px, {q_pan(t_m), q_tilt(t_m)}};
    ekf_corregir(&ekf, &m, NULL);
} else
    ekf_sin_medicion(&ekf, t_m);

double U[MPC_HORIZONTE][2];
int estado = mpc_resolver(&nm, &b, t_a, x0, U);
// estado == 0: U es la solución. estado == MPC_SIN_BLANCO: plan de frenado (buscar el blanco;
// también mientras el EKF espera las dos detecciones del arranque).
// Otro valor: falló el QP y U es la solución anterior desplazada (o, sin ella, frenar y volver al recorrido).

mpc_liberar(&nm);
```

**El blanco.** Su estado es ξ = [λ, μ, λ̇, μ̇, λ̈, μ̈] en rad, rad/s y rad/s², y su covarianza P es de 6×6, por filas. `MpcBlanco` lleva `predecir` y su `ctx`:

- `predecir(ctx, t_a, Ts, n, xi, P0)`: la predicción de todo el horizonte en una sola llamada. Escribe `xi[i]` = ξ(t_a + i T_s) para i = 0..n−1 (el MPC pide n = N + 1) y la covarianza `P0` = P(t_a) del primer nodo, la única que usa el MPC (para decidir si el blanco está ubicado). Para instantes iguales o anteriores al de la estimación, devuelve la estimación.

Con el EKF de `pi/2_estimacion/`, `ekf_predecir_blanco` ya tiene esa firma: predice el nodo 0 con su covarianza y avanza los demás solo en estado, con un paso F(T_s) que calcula una vez. Para usar otro estimador, basta con envolver su predicción con la misma firma (`tests/blanco_singer.c` es otro ejemplo). Un estimador sin estimación válida debe devolver `P0` con varianza infinita (o mayor que la FOV): así el MPC frena en vez de perseguir un blanco inexistente.

**Los instantes.** Todos los tiempos (`t_a`, el de la estimación y el que recibe `predecir`) van en el mismo reloj, en segundos. `x0 = [q; q̇]` es el estado del eje medido en t_a.

**La latencia.** El plan que devuelve `mpc_resolver` empieza a valer en t_p = t_a + `latencia`. El MPC adelanta x0 hasta t_p con lo que el actuador todavía va a ejecutar de los planes ya enviados (los recuerda), y planifica desde ahí. **Sin declararla, un solo ciclo de retardo basta para que el lazo oscile.** Lo que da estabilidad con latencia **variable** es el sello de tiempo: cada plan viaja con su t_p, en el reloj del actuador, y el actuador lo empieza en ese instante (así lo hacen `pi/4_torreta/` y el firmware). Con la ESP32, t_a es el `t_estado` de su último reporte y `latencia` solo cubre la edad de ese reporte, el cálculo y la UART: en la simulación de lazo completo bastaron 20 ms. Con W_u = 3 y 50 fps, la latencia declarada tolera un error de al menos 20 ms en ambos sentidos. No puede pasar de (MPC_HISTORIA − 2) T_s = 0,2 s a 50 fps. Detalle y mediciones en [LATENCIA_VARIABLE.md](LATENCIA_VARIABLE.md).

**El plan y el contrato con el actuador.** `U[i]` es la aceleración de cada eje en [t_p + i T_s, t_p + (i+1) T_s). Para adelantar x0, el MPC supone que el actuador sigue esta regla, documentada en `pi/3_control/mpc.h` y ejecutada por `esp32/src/plan.c`:
- vale el plan de mayor t_p entre los que ya empezaron;
- uno que llega tarde entra en el nodo que le toca;
- agotado el plan (pasado t_p + N T_s sin otro), cada eje frena con `frenado`·u_max hasta quedar quieto.

El MPC supone que cada plan llega a tiempo: por eso `latencia` debe cubrir el p99 de la latencia real.

**Para diagnóstico:** `nm.ms`, `nm.ms_qp` y `nm.qp_iter` (tiempo e iteraciones del último ciclo) y `mpc_horizonte_rumbo` (el rumbo predicho en el horizonte, para dibujarlo).

**Utilidades:** `geo_h` (dónde se ve el blanco), `geo_inversa` (de un píxel y una pose a ψ, útil para arrancar un estimador), `geo_jacobianos` y `geo_az` (a_z > 0: el blanco está delante de la cámara).

## Parámetros por defecto

| Campo | Valor | Notas |
|---|---|---|
| `geo` | f = 500 px, s* = (320, 240) | Reemplazar por los intrínsecos calibrados |
| `q_min`, `q_max` | ±2,6 rad (pan), ±1,2 rad (tilt) | El rango del tilt también acota la elevación predicha. **No son los de la torreta actual**: para ella, `torreta_config_mpc()` (`pi/4_torreta/`) pone pan −1,6757 a 1,8291 rad y tilt −0,3112 a 0,7067 rad |
| `qd_max`, `u_max` | 2 rad/s, 100 rad/s² | u_max debe quedar bajo lo que el motor sostiene sin perder pasos |
| `r_fov` | 180 px | Solo para decidir si el blanco se perdió |
| `latencia` | 0 s | Desde t_a hasta que el plan empieza a valer. Medirla y declararla (ver «La latencia»). Con `pi/4_torreta/`, en ms enteros |
| `frenado` | 0,25 | Fracción de u_max con que se frena sin blanco y al agotarse un plan (el firmware usa la misma: `A_FIN`) |
| `W_s`, `W_u`, `eps_P` | 1, 3, 10⁻⁶ | W_s en px⁻²: en ángulos pesa W_s f². W_u: ver «Sintonía de W_u» |
| `W_cota`, `W_cota2` | 10, 0,04 | Holguras de las cotas de estado (L1 y L2), en múltiplos de W_s f². La penalización es exacta desde ~2 |
| `qp_*` | `SPEED_ABS`, arranque en caliente 2 (primales y duales), 3 bloques, tope 40, `qp_tol` = 10⁻⁴ | Ver «Calibración a 50 fps». El tope no puede pasar de `MPC_GEN_QP_ITER_MAX` (el valor con que se generó el solver) ni de `MPC_QP_ITER_TOPE` = 40: `mpc.c` lo limita (HPIPM llegó a colgarse desde ~45 iteraciones con QPs infactibles, que con cotas blandas ya no ocurren). `qp_tol` ≤ 0 deja la tolerancia del modo, más fina |

**Calibración a 50 fps** (2026-12-02, PC con MSVC, banco de estrés: lazo cerrado con EKF o predicción exacta, maniobras, ruido, cuadros perdidos y error de ganancia del actuador; tiempos de acados por ciclo, en media, porque los máximos los dominan las interrupciones del sistema operativo):

| Qué | Probado | Elegido | Por qué |
|---|---|---|---|
| Horizonte N | 10, 13, 16, 20 (0,2–0,4 s) | **10** | Tiempo 56 / 76 / 97 / 133 µs. Con EKF, el error medio crece con N (9,7 → 12,6 px): un horizonte largo extrapola más una predicción incierta. Los márgenes de robustez son iguales con 10 y 13. Cubre la frenada a fondo con u_max ≥ 10 rad/s² |
| Arranque en caliente | 1 (primales), 2 (primales y duales) | **2** | ~17 % menos tiempo con cotas blandas (holguras y sus multiplicadores) |
| Bloques de condensación | 2, 3, 4, 6, sin condensar | **3** | 3 y 4 empatan dentro del ruido; 2 y sin condensar, algo más lentos |
| `qp_tol` | 10⁻⁴, la del modo | **10⁻⁴** | ~20 % menos tiempo, mismo error de imagen |
| `escala_costo` | 10⁻³ a 10⁻⁶ | **10⁻⁴** | Con 10⁻⁶ el plan llega a violar cotas en 6·10⁻⁴; con 10⁻³, más iteraciones |
| `W_cota` (× W_s f²) | 0,8 a 400 | **10** | Exacta desde ~2 (blanco que escapa a 6 rad/s); con 0,8 el MPC pasa de q̇_max para perseguirlo. Con 40 o más, más iteraciones. Verificada con f = 250, 500 y 2000 px |
| `W_cota2` (× W_s f²) | 0,004, 0,04, 0,4 | **0,04** | Sin diferencias medibles; solo condiciona el QP |
| W_u | 10⁻² a 30 | **3** | Ver «Sintonía de W_u» |

Con todo eso, en 2000 corridas de Monte Carlo (con y sin latencia): 0 fallos de QP, 0 valores no finitos, el plan nunca viola una cota que puede cumplir (peor violación de 1,3·10⁻⁶) y el peor ciclo usó 28 iteraciones. La configuración anterior (30 fps, N = 8, cotas duras) rondaba 32 µs por ciclo.

En la torreta real se usaron, el 2026-11-20, W_u = W_Δ = 0,3 y u_max = 20 rad/s², para un movimiento menos brusco (W_Δ ya no existe).

**Sintonía de W_u** (2026-12-02, banco de estrés a 50 fps con N = 10; blanco quieto o seno con predicción exacta, salvo la columna de ruido, con EKF y 1 px). W_u solo penaliza la corrección respecto de la aceleración que exige el blanco: no frena el seguimiento de un blanco predecible, cuyo error es ~0 con cualquier valor.

| W_u | Ganancia del actuador tolerada | Error de latencia tolerado (de más / de menos) | Vibración por ruido (q̇ rms) | Salto de 0,25 rad centrado en |
|---|---|---|---|---|
| 10⁻² (anterior) | 1,6–1,8× | 2 / 4–10 ms | 0,05 rad/s | 0,14–0,3 s |
| 0,3 | 1,9–2,8× | 6–10 / 8–14 ms | 0,036 rad/s | 0,24–0,3 s |
| 1 | 2,6–3,8× | 12–18 / 12–20 ms | 0,031 rad/s | 0,3–0,34 s |
| **3 (actual)** | 3,2–4× | 20–30 / ≥ 20 ms | 0,028 rad/s | 0,38–0,4 s |
| 10 | ≥ 4× | 32–40 / ≥ 20 ms | 0,024 rad/s | 0,5 s |

(Los rangos cubren u_max = 100 y 20 rad/s²; «de más» es la latencia real mayor que la declarada; los barridos llegan hasta 4× y 20 ms de sobreestimación.) Con 10⁻² el lazo era casi *deadbeat*: oscilaba con poco error de ganancia o de latencia y pasaba el ruido de detección a los motores. A 30 fps se había elegido también W_u = 3; a 50 fps los mismos márgenes, medidos en milisegundos, son mayores. En un Monte Carlo de 1000 corridas a 30 fps con latencia de 0 a 3 T_s declarada con error de ±0,3 T_s, las corridas con predicción exacta que oscilaban bajaron de 173 a 8 al pasar de 10⁻² a 3. Con blancos que maniobran (EKF), el error medio de imagen sube ~35 % respecto de 10⁻²: si importa más la rapidez que el margen, W_u = 1 es un punto intermedio.

**Calibración del EKF a 50 fps** (`ekf_config_por_defecto`, 2026-12-02; banco de estrés con el lazo EKF + MPC por defecto, 10 semillas por escenario, ruido de detección de 1 px salvo donde se indica). Los parámetros `max_fallos`, `reiniciar_tras_fallos` y `ventana` cuentan **cuadros**: a otra tasa hay que escalarlos. `tau_m` y `sigma_m` describen al blanco: conviene ajustarlos a las maniobras del blanco real.

| Parámetro | Antes (pruebas, 30 fps) | Ahora (50 fps) | Por qué |
|---|---|---|---|
| `sigma_m`, `tau_m` | 0,5 rad/s², 1 s | **4 rad/s², 0,5 s** | Con 0,5, un blanco que maniobra a 5 rad/s² hacía reiniciar el filtro ~23 veces en 6 s (cada reinicio, un frenado del MPC). Barrido de 0,5 a 8 y de 0,5 a 2 s |
| `max_fallos` | 10 cuadros (0,33 s) | **17 (0,34 s)** | El mismo tiempo. Más no cambió nada: en oclusiones largas actúa antes el MPC (`r_fov`) |
| `reiniciar_tras_fallos` | 3 (0,1 s) | **3 (60 ms)** | Con 2 se reengancha antes tras un giro brusco, pero se reinicia el doble de veces sobre detecciones falsas; con 1, una detección falsa tras un cuadro perdido basta. **Desde el 2026-12-08 no se usa**: el supervisor (`seguimiento.c`) lo fuerza a 0 y lo reemplaza la confirmación de candidatas (`docs/PREDICCION_PLAN.md`) |
| `ventana` | 5 (0,17 s) | **8 (0,16 s)** | El mismo tiempo (4 u 8, sin diferencia medible) |
| `phi_max`, `inflacion_fallo`, `tope_inflacion`, `sigma_q`, `sigma_perdido` | 16, 2, 4, 10⁻³ rad, 0,5 rad | sin cambio | `phi_max` de 16 a 256 y `tope_inflacion` de 4 a 16 no cambiaron nada |

| Escenario | Error rms antes → ahora (px) | Reinicios del EKF por corrida antes → ahora |
|---|---|---|
| Blanco quieto, 1 px / 3 px de ruido | 1,23 → 1,40 / 3,2 → 4,0 | 0 → 0 |
| Velocidad constante 0,5 rad/s | 1,23 → 1,39 | 0 → 0 |
| Seno suave (~1 rad/s²) | 2,24 → 1,47 | 0 → 0 |
| Maniobra (~5 rad/s²) | 22,6 → 5,4 | 23 → 0 |
| Maniobra brusca (~12 rad/s²) | 44,9 → 24,9 | 37 → 2,3 |
| Zigzag (inversión de 1 rad/s cada 0,5 s) | 55 → 55 | 11 → 11 |
| Oclusión de 0,3 s / 0,8 s | 1,1 → 1,4 / 33 → 31 | 1 → 0 / 1 → 1 |
| 30 % de detecciones perdidas + 5 % falsas | 5,0 → 5,1 | 0,9 → 0,9 |
| 40 % perdidas + 15 % falsas | 96 → 126 | 4,3 → 4,3 |
| Saltos de 0,15 rad | 25,8 → 25,8 | 3 → 3 |

El costo: con el blanco quieto la estimación tiembla un 15–25 % más, y con muchas detecciones falsas repartidas por la imagen la puerta más ancha acepta más. Con un 15 % de detecciones falsas ninguna configuración probada sigue al blanco: el filtro termina reiniciándose sobre una falsa. Para un blanco que se sabe lento, `sigma_m` = 1 o 2 tiembla menos.

## Limitaciones conocidas

- El costo angular aproxima el error de imagen cerca del centro. Lejos del centro (arranques, blancos fuera de la imagen) los dos errores no pesan igual.
- El EKF no soporta muchas detecciones falsas: con un 15 % repartidas por la imagen, se reinicia sobre una falsa y la torreta la persigue. Una mejora posible es descartar el arranque de dos puntos si implica una velocidad inverosímil.
- La FOV no se impone: nada obliga a mantener el blanco en la imagen, salvo el peso W_s.
- Tiempo de cómputo: ~56 µs de media por ciclo del solver en un PC (50 fps, N = 10); falta medirlo en el hardware final (por ejemplo, una Raspberry Pi).
- El firmware y el enlace solo se probaron en simulación (el firmware compila con PlatformIO; el puerto serie de `pi/4_torreta/torreta.c` no se compiló en Linux). Falta probarlos en la torreta real y medir allí la latencia L (ver [LATENCIA_VARIABLE.md](LATENCIA_VARIABLE.md), sección 9).
- Cerca de los topes, la ESP32 tiene un freno de seguridad que el MPC no modela. Con `A_FRENADO` = `U_MAX` solo actúa si el plan mismo fuera a pasar el tope, cosa que el MPC no planifica mientras pueda cumplir sus cotas.
