# Pruebas

Programas cortos para probar una parte de la torreta por separado, sin el sistema completo.
Las de hardware (1 a 6) están en el orden en que conviene hacerlas al armar o revisar la torreta:
si una falla, las siguientes no tienen sentido. Las pruebas automáticas del código están en
`Proyecto_completo/tests/`.

| # | Prueba | Qué revisa | Necesita |
|---|---|---|---|
| 1 | [Pines_DIR](1_Pines_DIR/) | Que el pin DIR llegue a cada DRV8825 y el motor invierta el sentido | ESP32, drivers, multímetro |
| 2 | [Movimiento_motores](2_Movimiento_motores/) | Que los dos ejes se muevan bien en lazo abierto | ESP32, drivers, motores |
| 3 | [Lectura_encoders](3_Lectura_encoders/) | Comunicación con los AS5600, imán y ángulo de cada eje | ESP32, encoders |
| 4 | [Barrido_encoder](4_Barrido_encoder/) | Error del encoder contra los pasos y pasos perdidos | Todo lo anterior |
| 5 | [Lazo_cerrado](5_Lazo_cerrado/) | El lazo interno de la ESP32 (PI con el encoder) siguiendo un círculo y escalones | Todo lo anterior |
| 6 | [Grabar_nivel4](6_Grabar_nivel4/) | Graba lo que muestra el dashboard de la Pi en nivel 4 | Sistema completo funcionando |
| 7 | [Detector_laser](7_Detector_laser/) | El detector del láser sobre fotos guardadas, sin cámara | PC o Pi con OpenCV |

Las pruebas 1 a 5 son sketches de Arduino para la ESP32 (placa *ESP32 Dev Module*, Monitor Serie a
115200 baudios). Se abren con el IDE de Arduino: cada carpeta es un sketch. Pines, relaciones de
transmisión y ceros de los encoders son los de `Proyecto_completo/esp32/src/config.h`: si cambian
allá, hay que cambiarlos acá.
