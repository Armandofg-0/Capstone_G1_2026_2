# Dashboard

Esta carpeta contiene el dashboard: una página web para ver qué pasa dentro del lazo mientras la torreta funciona. Desde cualquier navegador en la misma red se ve el video de la cámara con capas encima (la detección, dónde espera el EKF ver al blanco y el horizonte que planifica el MPC), junto con paneles que muestran el estado del sistema, de la ESP32 y de la Raspberry. Desde la página también se puede cambiar el nivel de operación, detener la torreta y reiniciar el programa.

El dashboard **nunca debe atrasar el lazo**. Por eso funciona en un hilo aparte y sigue una regla central: **descartar, nunca encolar**. Si un navegador es lento, recibe menos cuadros, pero no se acumulan cuadros viejos y ni el lazo ni los demás navegadores lo esperan.

En cada cuadro de la cámara el flujo es el siguiente:

1. El lazo (`pi/main.cpp`) llena un `DatosCuadro` con lo que se sabe del cuadro: la detección, el EKF, el MPC y la ESP32. Lo que viene de la torreta lo copia `registrar_torreta`.
2. El lazo entrega la imagen y esos datos al publicador y sigue de inmediato. No espera, no codifica nada y no toca la red.
3. El hilo del dashboard toma el cuadro más reciente. Si le toca turno (como máximo `fps_max` por segundo) y hay alguien mirando, lo codifica en JPEG una sola vez y lo publica junto con sus datos en JSON.
4. El servidor reparte ese cuadro a cada navegador conectado. Si un navegador todavía no termina el anterior, el cuadro nuevo reemplaza al que estaba esperando. Aparte, cada `1/hz_paneles` s envía un evento con los datos de los paneles.

## Archivos

- **dashboard.c / .h** es la parte en C, sin OpenCV, para poder usarla también en las pruebas. Está ordenada en secciones que se apoyan unas en otras:
  - **Sockets y HTTP:** una capa mínima de red que funciona igual en Windows y en Linux, con todo no bloqueante, y lo justo de HTTP para entender los pedidos del navegador. El servidor es propio, sin librerías web, para controlar la latencia.
  - **Ritmo del video:** decide cuándo toca enviar el próximo cuadro para no pasar de `fps_max`, sin acumular atrasos.
  - **Salud de la Pi:** CPU por núcleo, memoria, temperatura y si la Raspberry está bajando su frecuencia por calor o por voltaje.
  - **Servidor:** atiende a los navegadores en un solo hilo. Cada cliente tiene a lo más un cuadro a medio enviar y uno en espera; un cuadro nuevo reemplaza al que espera, y uno a medio enviar nunca se corta. También recibe los pedidos de la página (nivel, ajustes, reinicios, comandos para la ESP32), pero solo los anota: es el lazo el que decide qué hacer con ellos.
  - **Datos de un cuadro:** la estructura `DatosCuadro` y su conversión a JSON.
  - **Datos desde la torreta:** `registrar_torreta`, que copia a un `DatosCuadro` lo que el dashboard muestra del EKF, del supervisor, del MPC y de la ESP32, según el nivel de operación.
- **publicador.cpp / .hpp** es la parte en C++, el puente entre el lazo y el servidor. El lazo deja cada cuadro en un *triple buffer* (tres espacios que se turnan, para que el lazo nunca espere al lector), y el hilo propio del publicador lo lee, codifica el JPEG con OpenCV, arma el evento de los paneles y atiende al servidor.
- **pagina.html** es la página que ve el navegador: el video con sus capas y los paneles. Al compilar queda embebida dentro del programa, así que la Raspberry no necesita servir archivos aparte.

Los parámetros están en `config/parametros.ini`, en `[dashboard]`: el puerto, cuántos navegadores a la vez, la calidad del JPEG, `fps_max` del video y `hz_paneles` de los paneles. Los ajustes que se guardan desde la página (nivel de arranque y perfil) van a `config/ajustes.ini`.
