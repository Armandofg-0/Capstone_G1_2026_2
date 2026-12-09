# 6. Grabar nivel 4

**Para qué sirve:** guardar lo que transmite el dashboard de la Raspberry mientras la torreta sigue un
blanco en nivel 4, para revisarlo después (por ejemplo, si oscila). Se corre en el PC, no en la ESP32.

**Cómo se usa:**
1. La torreta tiene que estar funcionando en nivel 4 y el PC conectado a la red de la Pi (con acceso
   por ssh).
2. `python grabar.py [segundos=60] [nombre=mov]`

**Qué guarda:** `datos/<fecha>_<nombre>.txt` con los cuadros del stream `/eventos` y, en la cabecera
(`# ...`), los parámetros de ajuste vigentes en la Pi y la hora en que arrancó el programa. Para
tener todos los cuadros, poner `dashboard.hz_paneles = 50` en la Pi. Si se cambia `parametros.ini`,
reiniciar la torreta antes de grabar.
