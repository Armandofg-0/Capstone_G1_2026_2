// avion.h: detector del avión rojo (perfil avion), a 640x480.

// Ideas clave: cada cuadro (procesar):
//   1. Máscara de color: los píxeles rojos (tono, saturación y brillo mínimos), sin píxeles sueltos.
//   2. Candidatos: las manchas rojas de un área mínima.
//   3. Elección: sin seguimiento, la mancha más grande. Siguiendo, la más cercana a la última
//      posición, dentro de un radio que crece con el tamaño del avión y con los cuadros perdidos;
//      así otro objeto rojo lejano no le roba el blanco.
//   4. Medición: el centroide de la mancha elegida (z para el EKF) y su caja.
// Tras perdidosMax cuadros sin el avión se deja de seguir y se vuelve a elegir la mancha más grande.
//
// Los parámetros se leen de [avion] de parametros.ini (pi/main.cpp).

#ifndef AVION_H
#define AVION_H

#include <opencv2/core.hpp>
#include <vector>

// ==========================================================================================
// Tipos:
// -------------------------------------------------------------
// Parámetros ajustables, a 640x480:
struct ParametrosAvion
{
    // Paso 1: color. El tono va de 0 a 179 (OpenCV) y el rojo cruza el 0: tonoMin > tonoMax es el
    // rango que da la vuelta (172..179 y 0..8).
    int tonoMin = 172;
    int tonoMax = 8;
    int saturacionMin = 120;         // descarta rosados y grises
    int brilloMin = 70;              // descarta sombras
    // Paso 2: candidatos
    double areaMinMilesimas = 1;     // área mínima de una mancha, en milésimas de la imagen
    // Paso 3: elección
    int radioMin = 60;               // px: radio mínimo de búsqueda alrededor de la última posición
    int perdidosMax = 30;            // cuadros sin el avión antes de dejar de seguirlo
};
// -------------------------------------------------------------
// Resultado de un cuadro:
struct DeteccionAvion
{
    bool hay = false;                // se encontró el avión
    float x = 0, y = 0;              // centroide (px)
    cv::Rect caja;                   // caja que lo encierra (px)
    int candidatos = 0;              // manchas rojas de área suficiente
};
// ==========================================================================================
// Detector:
// -------------------------------------------------------------
// Clase que hace todo el procesamiento de un cuadro (pasos 1 a 4 de arriba):
class DetectorAvion
{
public:
    // -------------------------------------------------------------
    // Interfaz (la usa main.cpp):
    void fijarParametros(const ParametrosAvion &p);
    // Busca el avión en un cuadro BGR (no se modifica)
    DeteccionAvion procesar(const cv::Mat &bgr);
    // Olvida el seguimiento: el próximo cuadro elige la mancha más grande
    void reiniciar();

private:
    // -------------------------------------------------------------
    // Funciones de cada paso (avion.cpp, en el mismo orden):
    void segmentar(const cv::Mat &bgr);
    int elegir(const std::vector<std::vector<cv::Point>> &manchas) const;
    void perder();

    // -------------------------------------------------------------
    // Variables:
    ParametrosAvion p_;
    cv::Mat lut_;                    // lleva el rango de tono a 0..ancho, sin la vuelta del rojo
    int anchoTono_ = 0;              // ancho del rango de tono tras la LUT
    cv::Mat mascara_;                // píxeles rojos del último cuadro
    // Seguimiento
    bool siguiendo_ = false;
    cv::Point2f centro_;             // última posición confirmada (px)
    float diagonal_ = 0;             // diagonal de su caja (px): escala del radio de búsqueda
    int perdidos_ = 0;               // cuadros seguidos sin el avión
};

#endif
