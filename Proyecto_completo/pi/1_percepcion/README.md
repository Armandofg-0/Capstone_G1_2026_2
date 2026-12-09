# Percepción

Esta carpeta contiene la etapa de percepción de la torreta: en cada cuadro de la cámara (640x480) busca el blanco en la imagen y entrega su posición en píxeles (la medición z que usa el EKF) junto con una caja que lo encierra. Hay un detector por perfil, y el perfil se elige en el dashboard (`vivo.perfil`). `pi/main.cpp` los envuelve a todos en la clase `Deteccion`, que les da la misma interfaz.

## Archivos

- **detector.cpp / .h** (perfil **laser**) busca el puntero láser. Se basa en CVproj: mide el contraste local (el láser es un punto chico que brilla más que su entorno), puntúa las manchas por halo rojo, tamaño y redondez, y elige la mejor. Desde el nivel 2 usa la puerta del EKF para preferir los candidatos que caen donde el filtro espera el láser, y ajusta la exposición de la cámara. Sus parámetros están en `config/cvproj.txt`.
- **avion.cpp / .h** (perfil **avion**) sigue el avión rojo: arma una máscara de color, toma las manchas rojas y, mientras sigue, elige la más cercana a la última posición. Sus parámetros están en la sección `[avion]` de `parametros.ini`.
- **general.cpp / .h** (perfil **general**) sigue un objeto cualquiera elegido por el usuario: se arrastra un recuadro sobre el video del dashboard y se sigue lo que quedó dentro, con KCF. Si el objeto se tapa o sale de cuadro, se re-engancha solo:
  - **Anclado:** perdido el objeto, la ventana del KCF se mueve con la predicción del EKF (desde el nivel 2) o se queda en la última posición conocida. Si reaparece cerca, se re-engancha.
  - **Buscando:** si sigue perdido, el filtro también se prueba en unas pocas ventanas por cuadro de una grilla que cubre todo el cuadro, empezando cerca de donde se lo esperaba.
  - Para no engancharse con algo del fondo, cada ventana se prueba dos veces, el `update()` siguiente del KCF debe confirmarlo, y el supervisor del EKF exige varias detecciones seguidas.

  Sus parámetros están en la sección `[kcf]` de `parametros.ini`.
- **kcftracker.cpp / .hpp** es el seguidor KCF (Kernelized Correlation Filter): aprende la apariencia del objeto y, en cada cuadro, lo busca en una ventana alrededor de la última posición usando la FFT. Mide su confianza con el PSR del pico y no aprende mientras está perdido. Se lee junto a `pruebas/Raspberry/seguidores/KCF.pdf`.
- **fhog.cpp / .hpp** calcula las características FHOG (31 canales por celda de 4x4 px) que usa el KCF para describir el objeto. Licencia BSD de OpenCV (`LICENSE_fhog`).

## Pruebas

`tests/test_kcf.cpp` y `tests/test_general.cpp` prueban el KCF y el perfil general sobre video sintético (`tests/video_sintetico.h`): seguimiento, oclusiones, salidas de cuadro, fondo sin el objeto y selección en el borde. Se compilan solo si hay OpenCV.
