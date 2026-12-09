# 5. Lazo cerrado

**Para qué sirve:** probar el lazo interno de la ESP32 sin la Raspberry. Es el mismo control que usa
el firmware (límites de velocidad, aceleración y recorrido, más un PI que corrige los pasos con el
encoder), pero la referencia la genera el sketch. Sirve para ver si el motor sigue lo que se le
pide y para probar otros valores de `KP` y `KI`.

**Cómo se usa:**
1. Dejar la torreta cerca de (0, 0) y encender.
2. Cargar `5_Lazo_cerrado.ino`. Abrir el **Serial Plotter** (115200) para ver las curvas, o el
   Monitor Serie para ver los números.
3. Mandar un comando:
   - `c` círculo de 0,2 rad (~11°) alrededor de donde está, una vuelta cada 4 s.
   - `p` escalones del pan: +0,3 rad, 0, -0,3 rad, 0.
   - `t` escalones del tilt.
   - `x` quieto.

**Qué muestra:** referencia (`ref`), ángulo del encoder (`enc`) y error del lazo (`err` =
posición comandada - encoder), en grados. Al terminar cada prueba imprime el error máximo y RMS de
cada eje. Un error de pocas décimas de grado y sin oscilar al detenerse indica que el lazo interno
funciona bien.

Los motores se apagan solos si un eje sale de su recorrido, si un encoder deja de responder o si un
driver activa nFAULT. A diferencia del firmware, no aplica la corrección del encoder del tilt.
