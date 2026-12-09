# Estimación

Esta carpeta contiene la etapa de estimación de la torreta. Su objetivo es saber, en cada instante, dónde está el blanco que queremos seguir y hacia dónde se mueve, incluso cuando la cámara no lo detecta. Así complementa a la percepción: si una detección falta o es errónea, la estimación igual le entrega al control (el MPC) una idea razonable de dónde estará el blanco.

Para esto usamos un **Filtro de Kalman Extendido (EKF)**. La idea es sencilla: el filtro tiene una suposición de cómo se mueve el blanco, con ella **predice** dónde debería estar, y cada vez que la cámara lo detecta **corrige** esa predicción. Además lleva la cuenta de cuánto confía en su estimación, lo que le permite descartar detecciones que no tienen sentido.

En cada cuadro de la cámara el flujo es el siguiente:

1. La percepción entrega (o no) la posición del blanco en la imagen.
2. `seguimiento` recibe esa detección y decide qué hacer con ella: se la pasa al EKF, la guarda como candidata o, si no hubo detección, deja que el EKF solo prediga.
3. El MPC le pide a `seguimiento` la trayectoria futura del blanco para planificar el movimiento de la torreta.

## Archivos

- **codegen/singer.py** genera el modelo de movimiento del blanco, el **modelo de Singer**, tal como aparece en el paper. Este modelo supone que el blanco se mueve con una velocidad que cambia de forma suave y aleatoria, y entrega las matrices con que el EKF predice el estado de un instante al siguiente. El script usa Python (sympy) para derivar las fórmulas y escribe el código C en **codegen/singer_gen.c / .h**. Solo se corre cuando se cambia el modelo, no durante el funcionamiento de la torreta.
- **ekf.c / .h** es el filtro propiamente tal. Estima la dirección del blanco (su azimut y elevación vistos desde la base de la torreta) junto con su velocidad y aceleración. Esta dirección no cambia cuando la torreta gira; los píxeles solo aparecen al comparar la predicción con lo que ve la cámara. El filtro:
  - **arranca** con las dos primeras detecciones: la segunda da la posición y la diferencia entre ambas, la velocidad;
  - **predice** el estado hasta el instante de cada detección con el modelo de Singer;
  - **corrige** la predicción con la detección, pero solo si esta cae dentro del **umbral de aceptación**. Ese umbral se mide con el NIS, un número que dice qué tan lejos cayó la detección respecto de lo esperado;
  - **se adapta a las maniobras**: si rechaza una detección, aumenta su incertidumbre (infla la matriz de covarianza P) y vuelve a intentarlo, porque quizás el blanco cambió de rumbo. Además, si las detecciones caen sistemáticamente más lejos de lo esperado, hace más "nervioso" al modelo de Singer (sube phi_k);
  - **se reinicia** si pasa demasiado tiempo sin corregir o si su incertidumbre crece tanto que el blanco se da por perdido;
  - **le entrega al MPC** la predicción de dónde estará el blanco en cada instante del horizonte que este planifica.
- **seguimiento.c / .h** es un supervisor que opera sobre el EKF. El EKF sabe predecir, pero no sabe cuándo dejar de hacerlo: si el blanco desaparece, seguiría extrapolando indefinidamente. Este código decide en qué situación está la torreta y, según eso, qué referencia recibe el MPC:
  - **Sin blanco:** todavía no se ha visto nada; la torreta se queda quieta.
  - **Siguiendo:** el EKF acepta las detecciones; hay certeza y se sigue su predicción.
  - **Prediciendo:** el blanco dejó de verse hace poco (por ejemplo, pasó detrás de un obstáculo). Se sigue la predicción hecha en el último momento de certeza, pero con límites: por un tiempo máximo y sin alejarse demasiado de donde se lo vio por última vez.
  - **Volviendo:** se acabó el tiempo de predicción; la torreta vuelve al último punto con certeza y espera ahí.
  - **En cero:** pasó mucho tiempo sin ver al blanco; la torreta vuelve a su posición inicial (0, 0).

  También evita que una detección falsa aislada mueva la torreta: para (re)arrancar el EKF exige varias detecciones seguidas que calcen entre sí (candidatas confirmadas).

Los parámetros de ambos (cuánto se predice, cuánto se espera, qué tan bruscas son las maniobras del blanco) se configuran en `config/parametros.ini`: el EKF en `[ekf]` y el supervisor en `[seguimiento.<perfil>]`, con un perfil por tipo de blanco (laser, avion, general).
