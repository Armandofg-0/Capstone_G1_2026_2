# Geometría

Esta carpeta contiene el modelo geométrico de la cámara y la torreta. No es una etapa del lazo, sino una herramienta que usan varias etapas: relaciona hacia dónde apunta la torreta y hacia dónde está el blanco con el píxel en que la cámara lo ve.

La idea central es que **la cámara está montada justo en la intersección de los ejes de pan y tilt** (el punto p0). Por eso, cuando la torreta gira, la cámara solo rota y no se desplaza. Esto tiene dos consecuencias importantes:

- **La distancia al blanco no importa.** El blanco se describe solo por su dirección vista desde p0: su azimut λ y su elevación μ, ψ = [λ; μ]. No hace falta saber a qué distancia está.
- **Centrar al blanco es apuntar en su dirección.** Si la pose de la torreta es q = [pan; tilt], el blanco queda en el centro de la imagen cuando q = ψ. Por eso el MPC usa como referencia directamente la dirección que estima el EKF.

Con esto, el modelo se reduce a una función: dada la pose de la torreta q y la dirección del blanco ψ, en qué píxel s = h(q, ψ) se ve el blanco. Para calcularla, se lleva la dirección del blanco al marco de la cámara (rotando según el pan y el tilt) y se proyecta con los parámetros intrínsecos de la cámara (focales y punto principal).

## Archivos

- **codegen/geometria.py** deriva el modelo con Python (sympy): las rotaciones de la torreta, la proyección h y sus derivadas. Además **verifica** que las fórmulas coincidan con las del informe (sección "Modelo propuesto"), y escribe el código C en **codegen/geometria_gen.c**. Igual que los otros scripts de `codegen`, solo se corre cuando cambia el modelo, no durante el funcionamiento de la torreta.
- **geometria.c / .h** reúne las funciones que usan las demás etapas. Todas salvo `geo_inversa` vienen del código generado:
  - **`geo_h`**: la proyección, el píxel donde se ve el blanco. La usa el EKF para comparar su predicción con la detección, y el dashboard para dibujar.
  - **`geo_jacobianos`**: cómo cambia el píxel cuando cambian la pose o la dirección del blanco. El EKF los necesita para corregirse, porque la proyección no es lineal (por eso es un filtro "extendido").
  - **`geo_inversa`**: el camino contrario, la dirección del blanco que se ve en un píxel dado desde una pose. Sirve para arrancar el EKF con las primeras detecciones.
  - **`geo_az`**: dice si el blanco está delante de la cámara. Si está detrás, no tiene sentido proyectarlo.
  - **`geo_rumbo`**: una versión de la proyección que no se dispara cuando el blanco queda lejos del centro. Se usa para dibujar en el dashboard el horizonte del MPC.

El único parámetro que necesita son los intrínsecos de la cámara (la estructura `Geometria`). Los llena `pi/main.cpp` con la sección `[camara]` de `config/parametros.ini`.
