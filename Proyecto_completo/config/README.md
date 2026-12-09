# Configuración

Archivos que se ajustan sin tocar el código. Las rutas son relativas a la carpeta del proyecto, que
es la carpeta de trabajo del programa.

- **parametros.ini** reúne todo lo que se ajusta seguido: intrínsecos de la cámara (`[camara]`),
  MPC (`[mpc]`, `[solver]`), límites de los motores (`[actuador]`, `[limites]`), EKF (`[ekf]`),
  supervisor por perfil (`[seguimiento.<perfil>]`), detectores (`[avion]`, `[kcf]`), firmware
  (`[esp32]`), modo de operación (`[vivo]`) y dashboard (`[dashboard]`). Cada clave dice quién la
  usa:
  - `[Pi]`: vale al reiniciar el programa.
  - `[ESP32]`: también está en el firmware; hay que volver a grabar la ESP32.
  - `[solver]`: hay que regenerar el solver (`pi/3_control/codegen/mpc.py`) y recompilar.
- **cvproj.txt** son los parámetros del detector del láser (`pi/1_percepcion/detector.cpp`): una
  clave en una línea y su valor en la siguiente.
- **torreta.service** es el servicio de systemd que arranca el programa al encender la Raspberry y
  lo relanza si se cae o si se pide reiniciar desde el dashboard. Las instrucciones para instalarlo
  están en su cabecera.

El programa crea aquí, en la Raspberry, `ajustes.ini` (nivel de arranque y perfil guardados desde el
dashboard, pisan a `parametros.ini`) y la marca `arranque_nivel4`. No van al repositorio.
