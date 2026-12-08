# Predicción supervisada (los 3 perfiles)

Plan del 2026-12-08. Objetivo: aprovechar la predicción del EKF sin dejar que la deriva crezca sin
control, y que la torreta no quede atrapada cuando pierde el blanco.

## Escenarios

- **A. El blanco para en seco y sigue visible.** La torreta sigue un momento la predicción (que
  sigue avanzando) y luego se reengancha rápido con la detección. No debe "saltar" por una
  detección de ruido aislada (por ejemplo, en una esquina): la deriva es inevitable, pero acotada.
- **B. El blanco desaparece en movimiento.** La torreta sigue la trayectoria predicha (dentro de
  los márgenes del sistema) y, pasado un lapso, vuelve a la última posición donde tuvo certeza del
  blanco y espera ahí.

## Comportamiento anterior (lo que se corrige)

- A: con 3 cuadros sin corregir, **una sola** detección fuera de la puerta reiniciaba el EKF
  (`reiniciar_tras_fallos`, `ekf.c`): un falso positivo aislado bastaba para saltar, y el reinicio
  pedía dos detecciones nuevas, con el MPC frenando (`MPC_SIN_BLANCO`) mientras tanto.
- B: Singer extrapola a velocidad casi constante sin tope de deriva; a los 17 cuadros (0,34 s) o con
  P mayor que la FOV, el EKF se reiniciaba y el MPC frenaba donde estuviera (a veces en un tope).

## Diseño: supervisor `seguimiento` sobre el EKF

Módulo `pi/2_estimacion/seguimiento.{h,c}` (C99, sin memoria dinámica). Envuelve a `EKFPieza` sin
cambiar su matemática. Cuatro modos:

| Modo | Entra cuando | Referencia al MPC | Sale a |
|---|---|---|---|
| `SIN_BLANCO` | arranque | ninguna (frena, como antes) | `SIGUIENDO` (arranque confirmado) |
| `SIGUIENDO` | detección aceptada | predicción del EKF | `PREDICIENDO` al primer cuadro sin corregir |
| `PREDICIENDO` | detección ausente o rechazada | predicción del EKF **recortada** a `deriva_max` de `psi_cert` | `SIGUIENDO` (aceptada o reenganche) / `VOLVIENDO` (pasa `t_prediccion` o el EKF se reinicia) |
| `VOLVIENDO` | se acabó la predicción | blanco ficticio **quieto en `psi_cert`** | `SIGUIENDO` (arranque confirmado) |

Reglas:

1. **Certeza.** Cada detección aceptada guarda `psi_cert` (dirección respecto de la base) y
   `t_cert`. Vive fuera del EKF, así que sobrevive a sus reinicios.
2. **Predicción acotada.** Hasta `t_cert + t_prediccion` la referencia es la predicción del EKF,
   recortada a un círculo de radio `deriva_max` alrededor de `psi_cert` (en el nodo recortado,
   velocidad y aceleración se anulan). Los topes de los ejes ya los respeta el MPC.
3. **Confirmación.** Toda detección que el EKF no acepta (rechazada, o con el EKF sin iniciar) es
   una *candidata* (en ángulos de la base, porque la torreta se mueve entre cuadros). Si
   `confirmar` candidatas seguidas quedan cada una a menos de `radio_confirmar` de la anterior, el
   EKF arranca de nuevo con la primera y la última (el arranque de dos puntos existente: nace con
   velocidad, sin frenado intermedio). El ruido aislado no se repite en el mismo lugar y no se
   confirma. Reemplaza a `reiniciar_tras_fallos` (el supervisor lo fuerza a 0).
4. **Volver.** Pasado `t_prediccion` (o si el EKF se reinicia por P), el EKF se reinicia y el MPC
   recibe un blanco quieto en `psi_cert` con P pequeña: la torreta vuelve y espera. Con el EKF sin
   iniciar, `torreta_puerta` devuelve 0 y la percepción busca en toda la imagen.

## Integración

- MPC: sin cambios. La referencia entra por la firma `MpcPredecir`:
  `MpcBlanco b = {seguimiento_predecir_blanco, &t->seg}`.
- EKF: sin cambios de código.
- `torreta.c`: `ekf_corregir` / `ekf_sin_medicion` → `seguimiento_cuadro`.
- `main.cpp` + config: claves `seguimiento.<perfil>.*`. Dashboard: modo y `psi_cert`.

## Parámetros (segundos y radianes, salvo `confirmar`)

| Parámetro | laser (inicial) | avion / general |
|---|---|---|
| `confirmar` | 3 cuadros (60 ms a 50 fps) | 3–4 |
| `radio_confirmar` | 30 px (a rad con la focal) | igual |
| `t_prediccion` | 0,3 s | más largo (trayectorias suaves), p. ej. 0,8 s |
| `deriva_max` | ~½ FOV (0,18 rad con f = 500 px, r_fov = 180 px) | ~1 FOV |

`radio_confirmar` se mide contra la extrapolación a velocidad constante de las candidatas
anteriores (con una sola, contra ella misma). Con 8 px, un blanco que reaparece en movimiento
(1,5 rad/s ≈ 15 px por cuadro) nunca se confirmaba; el ruido en lugares distintos cae a cientos de
px de la extrapolación, así que 30 px sigue descartándolo. Un cuadro sin detección corta la cadena.

Estos valores son iniciales: se ajustan con grabaciones reales de cada perfil.

## Pasos

1. Pruebas (`tests/test_seguimiento.c`), en lazo cerrado con el MPC:
   - para en seco: deriva ≤ `deriva_max` y reenganche rápido;
   - ruido aislado (también en esquinas distintas en cuadros seguidos): sin saltos;
   - desaparece en movimiento: sigue la predicción, vuelve a `psi_cert` y se queda, sin
     `MPC_SIN_BLANCO`;
   - reaparece durante `VOLVIENDO`: vuelve a `SIGUIENDO` y lo centra;
   - una detección suelta no arranca el filtro.
2. `seguimiento.{h,c}`.
3. Conectar en `torreta.c`; `test_ekf_mpc` y `test_raspberry` siguen pasando.
4. Claves `.ini` por perfil y modo en el dashboard.
5. Prueba en la Pi con el láser; ajustar `t_prediccion` y `deriva_max`.

Estado (2026-12-08): pasos 1 a 4 hechos. Claves en `config/parametros.ini`, secciones
`[seguimiento.laser]`, `[seguimiento.avion]` y `[seguimiento.general]` (solo se lee la de
`vivo.perfil`). Dashboard: la capa «ultima certeza y modo» (`modo_seg`, `s_cert`, `edad_cert`)
reemplaza a la de «prediccion sin medicion», que este proyecto nunca llenaba.

## Pendiente (fuera de este plan)

Un falso positivo **persistente** (un reflejo fijo varios cuadros en el mismo lugar) sí pasa la
confirmación: se resuelve en el detector.
