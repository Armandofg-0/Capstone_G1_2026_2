# Control

Esta carpeta contiene la etapa de control de la torreta. Su objetivo es decidir, en cada instante, cómo mover los motores de pan y tilt para que el blanco quede centrado en la imagen. Recibe de la estimación una predicción de hacia dónde irá el blanco y le entrega a la ESP32 un plan de aceleraciones para los próximos instantes.

Para esto usamos un **Control Predictivo por Modelo (MPC)**. La idea es la siguiente: el controlador conoce cómo responde la torreta a una aceleración y sabe hacia dónde se moverá el blanco. Con eso **planifica** los próximos movimientos (el horizonte: 10 pasos de 20 ms, es decir 0,2 s) buscando el plan que mantenga al blanco más cerca del centro sin pasar los límites de los motores. De ese plan se aplica el comienzo, y en el cuadro siguiente se vuelve a planificar con la información nueva. Como el blanco entra como una predicción, la torreta puede anticiparse a su movimiento en vez de solo reaccionar.

En cada cuadro de la cámara el flujo es el siguiente:

1. La ESP32 informa la posición y velocidad de los ejes, y el instante en que las midió.
2. El MPC **compensa la latencia**: el plan nuevo no empezará a actuar ahora, sino cuando llegue a la ESP32. Por eso adelanta el estado medido hasta ese instante, simulando lo que la torreta hará mientras tanto con los planes que ya se enviaron.
3. Le pide a `seguimiento` (estimación) la trayectoria del blanco en todo el horizonte. Si la incertidumbre es mayor que la imagen, el blanco se considera perdido y la torreta frena.
4. Resuelve el problema de optimización y envía el plan de aceleraciones a la ESP32.

## Archivos

- **codegen/mpc.py** define el problema de control y genera el solver. Escribe el modelo de la torreta (cada eje es un **doble integrador**: la aceleración cambia la velocidad y esta, la posición), el costo y las restricciones, y usa **acados** (con Python y CasADi) para generar en C un solver especializado para ese problema: **codegen/acados_solver_MPC.c / .h** y lo que los acompaña. También escribe **codegen/mpc_codegen.h**, con el periodo, el horizonte y el tope de iteraciones con que se generó. Al igual que `singer.py`, solo se corre cuando cambia el problema (el periodo, el horizonte o la forma del costo), no durante el funcionamiento de la torreta. Los pesos y límites que aparecen ahí son provisorios: `mpc.c` pone los reales al iniciar.
- **mpc.c / .h** es el controlador propiamente tal. Usa el solver generado en cada cuadro:
  - **arma la referencia**: como la cámara solo gira (rotación pura), centrar al blanco equivale a llevar los ejes a la dirección predicha del blanco. Si esa dirección queda fuera del recorrido de un eje, la referencia se deja en el límite;
  - **define el costo** que se minimiza: el error angular entre los ejes y el blanco (que aproxima el error en píxeles de la imagen) más un término que castiga apartarse de la aceleración que exige el blanco (W_u: más alto da un movimiento más suave y robusto, pero más lento ante saltos). Al final del horizonte se agrega un **costo terminal** calculado con la ecuación de Riccati, para que el plan corto se comporte como uno de horizonte infinito;
  - **respeta las restricciones**: la aceleración nunca pasa de `u_max` (cota dura, lo que el motor puede dar). El recorrido de los ejes y la velocidad máxima son **cotas blandas**: si la torreta queda en una situación en que no se pueden cumplir, el problema sigue teniendo solución y las viola lo menos posible, en vez de quedar sin plan;
  - **arranca en caliente**: parte desde el plan del cuadro anterior, desplazado, lo que acelera la solución (normalmente bastan unas 20 iteraciones);
  - **tiene respaldos**: si el solver falla, usa el plan anterior desplazado; si no lo hay, un plan de recuperación que frena y vuelve al recorrido. Sin blanco, un plan de frenado suave que no choca con los topes;
  - **recuerda los planes enviados**, para poder compensar la latencia en los cuadros siguientes.

  `mpc.h` describe además el **contrato con la ESP32**: ambos usan el reloj de la ESP32, cada plan lleva el instante en que empieza, y si un plan se acaba sin que llegue otro, la ESP32 frena sola. La compensación de latencia solo es exacta si la ESP32 cumple ese contrato.

Los parámetros se configuran en `config/parametros.ini`: el MPC en `[mpc]` (latencia, W_u, radio útil de la imagen), los límites de los motores en `[actuador]` y `[limites]`, y el periodo y el horizonte en `[solver]`. Estos dos últimos están fijos en el solver generado: si se cambian, hay que volver a correr `codegen/mpc.py`.
