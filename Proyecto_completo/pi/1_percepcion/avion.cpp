// avion.cpp: detector del avión rojo.

// Ideas clave: el resumen de los pasos 1 a 4 está en avion.h. Este archivo sigue ese orden:
// interfaz (procesar llama a cada paso), paso 1 (máscara) y paso 3 (elección).
#include "avion.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

using namespace cv;

namespace {
// ==========================================================================================
// Constantes:
// -------------------------------------------------------------
const float RADIO_DIAGONALES = 2.5f; // radio de búsqueda: 2,5 veces la diagonal del avión...
const float CRECE_POR_PERDIDO = 0.2f; // ...y un 20 % más por cada cuadro perdido
// ==========================================================================================
// Funciones auxiliares:
// -------------------------------------------------------------
// Centroide de un contorno (el centro de su caja si es degenerado)
Point2f centroide(const std::vector<Point> &contorno)
{
    const Moments m = moments(contorno);
    if (m.m00 == 0) {
        const Rect caja = boundingRect(contorno);
        return Point2f(caja.x + caja.width / 2.0f, caja.y + caja.height / 2.0f);
    }
    return Point2f((float)(m.m10 / m.m00), (float)(m.m01 / m.m00));
}

} // namespace

// ==========================================================================================
// Interfaz:
// -------------------------------------------------------------
// Guarda los parámetros y arma la LUT del tono.
//   Recordemos:
//   - En HSV el rojo queda partido en los dos extremos del tono (~172..179 y 0..8).
//   - La LUT corre el tono para que tonoMin quede en 0: el rango pasa a ser 0..anchoTono_, continuo.
void DetectorAvion::fijarParametros(const ParametrosAvion &p)
{
    p_ = p;
    anchoTono_ = (p.tonoMax - p.tonoMin + 180) % 180;
    lut_.create(1, 256, CV_8U);
    for (int tono = 0; tono < 256; tono++)
        lut_.at<uchar>(tono) = (uchar)((tono + 180 - p.tonoMin) % 180);
    reiniciar();
}
// -------------------------------------------------------------
// Un cuadro completo: máscara, candidatos, elección y medición
DeteccionAvion DetectorAvion::procesar(const Mat &bgr)
{
    DeteccionAvion d;
    if (lut_.empty()) fijarParametros(p_); // sin fijarParametros: los valores por defecto

    // Pasos 1 y 2: máscara y manchas de área suficiente
    segmentar(bgr);
    std::vector<std::vector<Point>> contornos, manchas;
    findContours(mascara_, contornos, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);
    const double areaMin = mascara_.total() * p_.areaMinMilesimas / 1000.0;
    for (const auto &c : contornos)
        if (contourArea(c) >= areaMin) manchas.push_back(c);
    d.candidatos = (int)manchas.size();

    // Paso 3: elección
    const int elegida = elegir(manchas);
    if (elegida < 0) {
        perder();
        return d;
    }

    // Paso 4: medición, y confirma el seguimiento
    const Point2f centro = centroide(manchas[elegida]);
    d.hay = true;
    d.x = centro.x;
    d.y = centro.y;
    d.caja = boundingRect(manchas[elegida]);
    siguiendo_ = true;
    centro_ = centro;
    diagonal_ = std::hypot((float)d.caja.width, (float)d.caja.height);
    perdidos_ = 0;
    return d;
}
// -------------------------------------------------------------
// Olvida el seguimiento
void DetectorAvion::reiniciar()
{
    siguiendo_ = false;
    perdidos_ = 0;
    diagonal_ = 0;
}

// ==========================================================================================
// Paso 1 (máscara de color):
// -------------------------------------------------------------
// Píxeles rojos: tono en el rango (tras la LUT), saturación y brillo mínimos. Una apertura de 3x3
// borra los píxeles sueltos.
void DetectorAvion::segmentar(const Mat &bgr)
{
    Mat hsv;
    cvtColor(bgr, hsv, COLOR_BGR2HSV);
    std::vector<Mat> canales;
    split(hsv, canales);
    LUT(canales[0], lut_, canales[0]); // el rango de tono queda en 0..anchoTono_

    Mat enRango;
    inRange(canales[0], 0, anchoTono_, mascara_);
    inRange(canales[1], p_.saturacionMin, 255, enRango);
    mascara_ &= enRango;
    inRange(canales[2], p_.brilloMin, 255, enRango);
    mascara_ &= enRango;
    morphologyEx(mascara_, mascara_, MORPH_OPEN, getStructuringElement(MORPH_RECT, Size(3, 3)));
}

// ==========================================================================================
// Paso 3 (elección):
// -------------------------------------------------------------
// Índice de la mancha elegida, o -1 si no hay. Sin seguimiento, la más grande; siguiendo, la más
// cercana a la última posición dentro del radio de búsqueda.
int DetectorAvion::elegir(const std::vector<std::vector<Point>> &manchas) const
{
    if (manchas.empty()) return -1;
    if (!siguiendo_) {
        int mayor = 0;
        for (int k = 1; k < (int)manchas.size(); k++)
            if (contourArea(manchas[k]) > contourArea(manchas[mayor])) mayor = k;
        return mayor;
    }
    // El radio crece con el tamaño del avión (más cerca, se mueve más en la imagen) y con los
    // cuadros perdidos (más tiempo, más lejos pudo ir)
    const float radio = std::max(RADIO_DIAGONALES * diagonal_, (float)p_.radioMin) * (1 + CRECE_POR_PERDIDO * perdidos_);
    int elegida = -1;
    float menor = radio;
    for (int k = 0; k < (int)manchas.size(); k++) {
        const Point2f c = centroide(manchas[k]);
        const float distancia = std::hypot(c.x - centro_.x, c.y - centro_.y);
        if (distancia <= menor) {
            elegida = k;
            menor = distancia;
        }
    }
    return elegida;
}
// -------------------------------------------------------------
// Un cuadro sin el avión: tras perdidosMax seguidos se deja de seguirlo
void DetectorAvion::perder()
{
    perdidos_++;
    if (perdidos_ >= p_.perdidosMax) reiniciar();
}
