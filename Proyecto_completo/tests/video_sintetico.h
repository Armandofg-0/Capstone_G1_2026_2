// video_sintetico.h: cuadros sintéticos para probar los seguidores (KCF, perfil general).
//
// Un fondo con textura suave y un objeto con textura de alto contraste, ambos fijos por semilla,
// y componer() que pega el objeto sobre el fondo en un centro dado (recortando lo que sale del
// cuadro). Cuadro de 640x480 BGR, como el de la cámara.
#ifndef VIDEO_SINTETICO_H
#define VIDEO_SINTETICO_H

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>

static const int VS_ANCHO = 640, VS_ALTO = 480;

// Fondo: ruido uniforme suavizado (manchas de unos 15 px), con poco contraste.
static inline cv::Mat fondo_sintetico(unsigned semilla)
{
    cv::RNG rng(semilla);
    cv::Mat ruido(VS_ALTO, VS_ANCHO, CV_8UC3);
    rng.fill(ruido, cv::RNG::UNIFORM, 60, 190);
    cv::Mat fondo;
    cv::GaussianBlur(ruido, fondo, cv::Size(0, 0), 5.0);
    return fondo;
}
// Objeto: tablero de 4x4 casillas con colores al azar, más ruido fino. Alto contraste.
static inline cv::Mat objeto_sintetico(int lado, unsigned semilla)
{
    cv::RNG rng(semilla);
    cv::Mat obj(lado, lado, CV_8UC3);
    const int n = 4, c = (lado + n - 1) / n;
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) {
            const cv::Scalar color(rng.uniform(0, 256), rng.uniform(0, 256), rng.uniform(0, 256));
            cv::rectangle(obj, cv::Rect(j * c, i * c, c, c), color, cv::FILLED);
        }
    cv::Mat ruido(lado, lado, CV_8UC3);
    rng.fill(ruido, cv::RNG::NORMAL, 0, 12);
    cv::add(obj, ruido, obj);
    return obj;
}
// Ruido de sensor (gaussiano, sigma 4) distinto en cada llamada: sin él, cuadros idénticos dan un
// calce perfecto y un PSR de referencia irreal (miles), que ningún otro pico alcanza.
static inline cv::Mat con_ruido(const cv::Mat &img)
{
    static cv::RNG rng(12345);
    cv::Mat r(img.size(), CV_16SC3), out;
    rng.fill(r, cv::RNG::NORMAL, 0, 4);
    img.convertTo(out, CV_16SC3);
    out += r;
    out.convertTo(out, CV_8UC3);
    return out;
}
// Fondo con obj centrado en centro (px), con ruido de sensor. Lo que cae fuera se recorta.
static inline cv::Mat componer(const cv::Mat &fondo, const cv::Mat &obj, cv::Point2f centro)
{
    cv::Mat img = fondo.clone();
    const int x0 = (int)std::lround(centro.x - obj.cols / 2.0f);
    const int y0 = (int)std::lround(centro.y - obj.rows / 2.0f);
    const cv::Rect destino = cv::Rect(x0, y0, obj.cols, obj.rows) & cv::Rect(0, 0, img.cols, img.rows);
    if (destino.area() > 0)
        obj(cv::Rect(destino.x - x0, destino.y - y0, destino.width, destino.height)).copyTo(img(destino));
    return con_ruido(img);
}
// Caja del objeto de lado `lado` centrado en c.
static inline cv::Rect caja_en(cv::Point2f c, int lado)
{
    return cv::Rect((int)std::lround(c.x - lado / 2.0f), (int)std::lround(c.y - lado / 2.0f), lado, lado);
}

#endif
