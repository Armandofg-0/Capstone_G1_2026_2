// Prueba del detector sin cámara: pasa cada captura 60 veces (como 60 cuadros iguales, para que el
// autoajuste del umbral converja) y dice en cuántos cuadros vio el láser y dónde. También simula la
// cámara: la exposición de cada captura va en su nombre (..._s<shutter>_g<ganancia>.png) y se
// muestra el primer cambio de exposición que pediría el detector.
//
// Columna "con puerta": otra pasada de 60 cuadros con una puerta del EKF (sigma 15 px, chi^2 9.21)
// centrada en el láser visto en la primera pasada o, si no se vio, en el candidato de más puntaje
// del cuadro anterior: en las capturas sin láser es el peor caso (la puerta sobre un distractor).
//
//   g++ -O2 -std=c++17 prueba_capturas.cpp ../../Proyecto_completo/pi/1_percepcion/detector.cpp
//       -I../../Proyecto_completo/pi/1_percepcion
//       -o prueba $(pkg-config --cflags --libs opencv4)   (en una sola línea)
//   ./prueba capturas/*.png
#include "detector.h"
#include <opencv2/imgcodecs.hpp>
#include <cstdio>
#include <cstring>
#include <string>

Parametros gParametros;

int main(int argc, char **argv)
{
    std::printf("%-30s %8s  %-12s %10s  %s\n", "captura", "laser", "posicion", "con puerta", "camara pediria");
    for (int i = 1; i < argc; i++) {
        const cv::Mat img = cv::imread(argv[i]);
        if (img.empty()) { std::printf("%s: no se pudo leer\n", argv[i]); continue; }

        // Exposición de la captura, desde el nombre
        Exposicion inicial;
        inicial.shutter = 10000;
        int ganancia = 1;
        const char *s = std::strstr(argv[i], "_s");
        while (s && std::strstr(s + 1, "_s")) s = std::strstr(s + 1, "_s"); // el último "_s"
        if (s) std::sscanf(s, "_s%d_g%d", &inicial.shutter, &ganancia);
        inicial.ganancia = ganancia;

        DetectorLaser det;
        det.iniciarCamara(50, inicial);
        int conLaser = 0;
        Candidato ultimo;
        std::string pedido = "-";
        for (int k = 0; k < 60; k++) {
            const Candidato g = det.procesar(img);
            if (g.esLaser) { conLaser++; ultimo = g; }
            Exposicion e;
            if (det.exposicionPedida(e) && pedido == "-") {
                char t[96];
                std::snprintf(t, sizeof t, "shutter %d, ganancia %.1f (%s)", e.shutter, e.ganancia, e.motivo);
                pedido = t;
            }
        }
        // Segunda pasada, con puerta
        DetectorLaser detP;
        detP.iniciarCamara(50, inicial);
        int conPuerta = 0;
        double centro[2] = {ultimo.x, ultimo.y};
        bool hayCentro = conLaser > 0;
        const double S[4] = {15 * 15, 0, 0, 15 * 15};
        for (int k = 0; k < 60; k++) {
            if (hayCentro) detP.fijarPuerta(centro, S, 9.21);
            const Candidato g = detP.procesar(img);
            if (g.esLaser) conPuerta++;
            if (!conLaser) { // sin láser: la puerta sigue al mejor candidato del cuadro
                hayCentro = false;
                float mejor = -1;
                for (const Candidato &c : detP.candidatos())
                    if (c.puntaje > mejor) {
                        mejor = c.puntaje;
                        centro[0] = c.x;
                        centro[1] = c.y;
                        hayCentro = true;
                    }
            }
        }

        const char *nombre = std::strrchr(argv[i], '/');
        char pos[32] = "-";
        if (conLaser) std::snprintf(pos, sizeof pos, "(%.0f,%.0f)", ultimo.x, ultimo.y);
        std::printf("%-30s %5d/60  %-12s %7d/60  %s\n", nombre ? nombre + 1 : argv[i], conLaser, pos, conPuerta,
                    pedido.c_str());
    }
}
