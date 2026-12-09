# 7. Detector del láser con capturas

**Para qué sirve:** probar el detector del láser (`Proyecto_completo/pi/1_percepcion/detector.cpp`)
sin cámara, con fotos guardadas. Sirve para revisar un cambio en el detector o en
`config/cvproj.txt` antes de llevarlo a la Raspberry.

**Cómo se usa** (en la Pi o en un PC con OpenCV):

```sh
g++ -O2 -std=c++17 prueba_capturas.cpp ../../Proyecto_completo/pi/1_percepcion/detector.cpp -I../../Proyecto_completo/pi/1_percepcion -o prueba $(pkg-config --cflags --libs opencv4)
./prueba capturas/*.png
```

**Qué muestra:** por cada captura, en cuántos de 60 cuadros vio el láser y dónde; lo mismo con la
puerta del EKF activa; y el primer cambio de exposición que pediría a la cámara.

**Capturas:** `capturas/` tiene fotos con el láser cerca, sobre el panel y sin láser, a varias
exposiciones. El nombre lleva la exposición con que se tomó: `_s<shutter>_g<ganancia>.png`. En las
fotos sin láser lo correcto es no detectar nada.
