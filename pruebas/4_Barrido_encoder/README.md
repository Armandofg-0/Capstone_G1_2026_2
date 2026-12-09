# 4. Barrido del encoder

**Para qué sirve:** medir cuánto se equivoca el encoder de un eje y si el motor pierde pasos. Mueve
el eje en lazo abierto, de a 2°, y en cada punto compara lo que dicen los pasos dados con lo que
lee el encoder.

**Cómo se usa:**
1. Dejar el eje cerca del centro de su recorrido (el barrido es ±60° en el pan y ±30° en el tilt
   desde donde está).
2. Cargar `4_Barrido_encoder.ino` y abrir el Monitor Serie (115200).
3. Mandar `p` (pan) o `t` (tilt). `q` aborta.

**Qué muestra:** una línea por punto, `pasos_deg,encoder_deg,error_deg,ruido_deg`, y al final un
resumen:
- **Error de punta a punta:** cuánto se aleja el encoder de una recta. Unas décimas de grado es
  normal (imán algo descentrado).
- **Cambio entre la ida y la vuelta** en el mismo punto: si salta ~1° (4 pasos enteros), el motor
  perdió pasos.
- **Ruido:** desviación de las 50 lecturas en cada punto.

Las líneas se pueden copiar a una planilla para graficar el error contra el ángulo.
