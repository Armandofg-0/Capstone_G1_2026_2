# 3. Lectura de los encoders

**Para qué sirve:** comprobar que los dos AS5600 responden por I2C, que el imán está bien puesto y
que el ángulo de cada eje sale correcto. También sirve para medir a mano el cero (`CERO_ENC`) y la
relación de transmisión (`RELACION`).

**Cómo se usa:**
1. Cargar `3_Lectura_encoders.ino` y abrir el Monitor Serie (115200). Los motores quedan apagados.
2. Al arrancar escanea cada bus: debe aparecer `0x36 (AS5600)` en los dos.
3. Cada 200 ms muestra, por eje: lectura cruda, estado del imán, AGC, vueltas del motor y ángulo
   del eje en grados. Girar los ejes a mano y ver que el ángulo acompaña.
4. `r` pone en cero las vueltas y los contadores de errores.

**Cómo leer el resultado:**
- `MD=0`: no detecta el imán. `ML=1`: imán débil o lejos. `MH=1`: imán muy fuerte o cerca.
- AGC cerca de la mitad de su rango (0-128 a 3,3 V) es lo ideal.
- `err` creciendo: problemas de cables o pull-ups del bus.
- Con la torreta en (0, 0) el ángulo debe dar ~0°. Si no, ajustar `CERO_ENC`.
- Si al girar el eje 90° el ángulo marca otra cosa, ajustar `RELACION`.
