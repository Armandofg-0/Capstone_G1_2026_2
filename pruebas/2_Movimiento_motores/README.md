# 2. Movimiento de los motores

**Para qué sirve:** comprobar que los dos ejes se mueven suave, sin perder pasos ni trabarse, sin
encoders ni control. Cada eje oscila de -30° a +30° alrededor de donde estaba al encender, con
rampas de aceleración.

**Cómo se usa:**
1. Instalar la librería **AccelStepper** (Administrador de librerías del IDE).
2. Dejar la torreta centrada y cargar `2_Movimiento_motores.ino`.
3. Mirar el movimiento. El Monitor Serie (115200) muestra los pasos por grado de cada eje y avisa si
   algún driver activa nFAULT.

**Qué esperar:** los ejes van y vuelven siempre a los mismos extremos. Si el centro se va corriendo,
el motor pierde pasos (bajar `VEL_DEG_S` o `ACEL_DEG_S2`, o revisar la corriente del driver). Si un
eje recorre más o menos de 60°, la relación de transmisión (`R_PAN`, `R_TILT`) no es la correcta.
