# Torreta

Esta carpeta une las etapas anteriores en un solo lazo. La percepción, la estimación y el control funcionan cada una por su cuenta: ninguna sabe que las otras existen ni que hay una ESP32 al otro lado de un cable. La torreta es la única parte que las conoce a todas, y su trabajo es entregarle a cada una lo que necesita, en el formato y en el reloj que espera.

Para esto resuelve tres problemas:

- **Dos relojes.** La cámara marca cada cuadro con el reloj de la Raspberry, pero el lazo trabaja con el de la ESP32, que es el que usan sus reportes y sus planes. La torreta estima la diferencia entre ambos y convierte los instantes de un reloj al otro.
- **La pose en el instante de la foto.** El EKF necesita saber hacia dónde apuntaba la torreta cuando se tomó el cuadro, no en el momento actual. La torreta guarda los últimos reportes de la ESP32 e interpola la pose en ese instante.
- **Bytes y estructuras.** La ESP32 envía bytes sueltos por la UART. La torreta los arma en reportes de estado y, en el sentido contrario, convierte cada plan del MPC en una trama de bytes.

En cada cuadro de la cámara el flujo es el siguiente:

1. Mientras tanto, la ESP32 envía su estado cada ~10 ms y la torreta lo guarda (`torreta_recibir`).
2. Llega un cuadro con su instante de captura y, si hubo, la detección del blanco. La torreta lleva ese instante al reloj de la ESP32 y calcula la pose de la torreta en ese momento.
3. Le pasa la detección a la estimación (`seguimiento`), que corrige el EKF y decide la referencia del blanco.
4. Resuelve el MPC desde el último estado de la ESP32. Le entrega la predicción de la estimación como una función que el MPC llama, así el MPC no necesita saber de dónde viene.
5. Arma la trama del plan con el instante en que debe empezar (`t_estado + latencia`) y se la devuelve a quien llama, que la envía por la UART.

## Archivos

- **torreta.c / .h** contiene todo el módulo, en tres partes:
  - **Reloj** (`reloj_*`): estima el desfase entre los dos relojes sin cambiar el protocolo. Cada reporte trae su instante en el reloj de la ESP32, y la Raspberry anota cuándo llegó. El reporte que llegó con menos demora es el que mejor muestra el desfase, así que el reloj se queda con ese dentro de una ventana de 2 s. Logra un error menor a 1 ms, que con la torreta a 2 rad/s equivale a ~1 px. Si la ESP32 se reinicia, se olvidan las muestras.
  - **Puerto serie** (`uart_*`): lo mínimo para hablar con la ESP32 en Linux (921600 baudios, sin bloqueo) y la hora de la Raspberry, en el mismo reloj que los timestamps de la cámara. Fuera de Linux no hay puerto, para poder compilar y probar en un PC.
  - **Torreta** (`torreta_*`): el lazo propiamente tal.
    - `torreta_iniciar` crea el MPC, el supervisor del EKF, el reloj y el lector de tramas.
    - `torreta_recibir` procesa los bytes de la UART. Si detecta que la ESP32 se reinició, reinicia también el EKF y el MPC, porque sus instantes quedaron en el reloj viejo.
    - `torreta_cuadro` ejecuta los pasos 2 a 5 de arriba. Si dos cuadros usan el mismo reporte de la ESP32, corre el plan nuevo 1 ms para que la ESP32 lo tome y el MPC lo siga modelando exacto.
    - `torreta_puerta` le dice a la percepción dónde espera el EKF ver al blanco, para que lo busque ahí.
    - `torreta_config_mpc` arma la configuración del MPC con los límites de los motores que comparte con la ESP32.

La torreta no abre la cámara ni el puerto por sí misma: eso lo hace `pi/main.cpp`, que llama a `torreta_recibir` con cada lectura de la UART y a `torreta_cuadro` con cada cuadro. Los parámetros vienen de `config/parametros.ini`, porque la torreta solo reparte los de las otras etapas: la latencia en `[mpc]`, los límites de los motores en `[actuador]` y `[limites]`, el EKF en `[ekf]` y el supervisor en `[seguimiento.<perfil>]`.
