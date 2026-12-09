// general.cpp: seguidor del perfil general (ver general.h).
#include "general.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <opencv2/imgproc.hpp>

namespace {
// Punto recortado al cuadro.
cv::Point2f dentro(cv::Point2f c, const cv::Mat &img)
{
    return {std::min(std::max(c.x, 0.0f), img.cols - 1.0f), std::min(std::max(c.y, 0.0f), img.rows - 1.0f)};
}
cv::Point2f centro(const cv::Rect_<float> &r) { return {r.x + r.width / 2.0f, r.y + r.height / 2.0f}; }

// Histograma de colores: 18 tonos x 3 saturaciones para los píxeles con color, y 4 brillos para
// los grises (poca saturación o muy oscuros, donde el tono es ruido). Recordemos: la piel tiene el
// tono del rojo pero menos saturación (~124 contra 180+): con 2 saturaciones caían juntos.
constexpr int kTonos = 18, kSats = 3, kGrises = 4, kCasillas = kTonos * kSats + kGrises;
constexpr float kCentro = 0.6f; // lado del centro que se mira / lado de la caja
int casilla(const cv::Vec3b &hsv)
{
    if (hsv[1] >= 50 && hsv[2] >= 40) return (hsv[0] * kTonos / 180) * kSats + (hsv[1] >= 110) + (hsv[1] >= 180);
    return kTonos * kSats + hsv[2] * kGrises / 256;
}
// Histograma normalizado de zona, sin los píxeles de fuera (si no está vacío). Recorre a lo más
// ~4000 píxeles (salta filas y columnas en zonas grandes).
std::vector<float> histograma(const cv::Mat &bgr, cv::Rect zona, const cv::Rect &fuera = cv::Rect())
{
    std::vector<float> h(kCasillas, 0.0f);
    zona &= cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (zona.area() <= 0) return h;
    cv::Mat hsv;
    cv::cvtColor(bgr(zona), hsv, cv::COLOR_BGR2HSV);
    const int paso = std::max(1, (int)std::sqrt(zona.area() / 4000.0));
    float n = 0;
    for (int f = 0; f < hsv.rows; f += paso)
        for (int c = 0; c < hsv.cols; c += paso) {
            if (fuera.contains(cv::Point(zona.x + c, zona.y + f))) continue;
            h[casilla(hsv.at<cv::Vec3b>(f, c))] += 1;
            n += 1;
        }
    if (n > 0)
        for (float &e : h) e /= n;
    return h;
}
cv::Rect centroDe(const cv::Rect_<float> &r)
{
    return cv::Rect(cv::Rect_<float>(r.x + r.width * (1 - kCentro) / 2, r.y + r.height * (1 - kCentro) / 2,
                                     r.width * kCentro, r.height * kCentro));
}
} // namespace

// ==========================================================================================
// Interfaz:
// -------------------------------------------------------------
void SeguidorGeneral::fijarParametros(const ParametrosGeneral &p) { p_ = p; }
// -------------------------------------------------------------
bool SeguidorGeneral::seleccionar(const cv::Rect &r, const cv::Mat &bgr)
{
    const cv::Rect caja = r & cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (caja.width < 8 || caja.height < 8) return false;

    // Un seguidor nuevo: nada del blanco anterior (modelo, escala, referencia del PSR).
    kcf_ = KCFTracker();
    kcf_.interp_factor = p_.interpFactor;
    kcf_.padding = p_.padding;
    kcf_.template_size = p_.templateSize;
    kcf_.scale_step = p_.scaleStep;
    kcf_.psr_threshold = p_.psrMin;
    kcf_.psr_drop_ratio = p_.psrCaida;
    kcf_.init(caja, bgr);
    aprenderColores(bgr, caja);
    if (cubreElegido_ <= 0) kcf_.psr_drop_ratio = p_.psrCaidaSinColores;

    estado_ = EstadoGeneral::Siguiendo;
    ultima_ = centro(cv::Rect_<float>(caja));
    perdidos_ = 0;
    candidato_ = false;
    hayPrediccion_ = false;
    grilla_.clear();
    bgr.copyTo(cuadroElegido_);
    std::snprintf(texto_, sizeof texto_, "KCF nuevo");
    return true;
}
// -------------------------------------------------------------
void SeguidorGeneral::fijarPrediccion(float x, float y)
{
    prediccion_ = cv::Point2f(x, y);
    hayPrediccion_ = true;
}
// -------------------------------------------------------------
DeteccionGeneral SeguidorGeneral::procesar(const cv::Mat &bgr)
{
    DeteccionGeneral d;
    const bool hayPred = hayPrediccion_;
    hayPrediccion_ = false; // la predicción vale un cuadro
    if (estado_ == EstadoGeneral::SinSeleccion) return d;
    // Recordemos: main.cpp procesa el mismo cuadro sobre el que se eligió. El modelo contra su
    // propia imagen da un PSR ~30 veces el normal; tomado como referencia, el cuadro siguiente
    // caía bajo psr_caida y el blanco quedaba perdido para siempre. Ese cuadro no se procesa.
    if (!cuadroElegido_.empty()) {
        const bool mismo = cuadroElegido_.size == bgr.size && cuadroElegido_.type() == bgr.type()
                           && cv::norm(cuadroElegido_, bgr, cv::NORM_INF) == 0;
        cuadroElegido_.release();
        if (mismo) return d;
    }

    // Anclaje: dónde se espera el blanco mientras está perdido.
    const cv::Point2f ancla = dentro(hayPred ? prediccion_ : ultima_, bgr);
    if (estado_ != EstadoGeneral::Siguiendo && !candidato_) anclar(ancla);
    candidato_ = false;

    if (cubreElegido_ > 0)
        kcf_.verificar = [&](const cv::Rect_<float> &caja) {
            parecido_ = parecido(bgr, caja);
            return parecido_ >= p_.parecidoMin;
        };
    const cv::Rect r = kcf_.update(bgr);
    kcf_.verificar = nullptr; // apunta a bgr
    d.psr = kcf_.psr();
    if (!kcf_.lost()) {
        estado_ = EstadoGeneral::Siguiendo;
        perdidos_ = 0;
        grilla_.clear();
        ultima_ = centro(kcf_.roi());
        d.hay = true;
        d.x = ultima_.x;
        d.y = ultima_.y;
        d.caja = r;
        escribirTexto();
        return d;
    }

    // Perdido: anclado y, tras perdidosAmpliar cuadros, también la grilla.
    perdidos_ = std::min(perdidos_ + 1, 9999);
    estado_ = perdidos_ >= p_.perdidosAmpliar ? EstadoGeneral::Buscando : EstadoGeneral::Anclado;
    if (estado_ == EstadoGeneral::Buscando) barrer(bgr, ancla);
    escribirTexto();
    return d;
}

// ==========================================================================================
// Re-enganche:
// -------------------------------------------------------------
// La ventana del KCF, con el mismo tamaño, centrada en c.
void SeguidorGeneral::anclar(cv::Point2f c)
{
    cv::Rect_<float> roi = kcf_.roi();
    roi.x = c.x - roi.width / 2.0f;
    roi.y = c.y - roi.height / 2.0f;
    kcf_.setROI(roi);
}
// -------------------------------------------------------------
// Prueba las próximas ventanas de la grilla. Cada una dos veces: en su centro y re-centrada en el
// pico. Recordemos: con la ventana corrida ~20 px el PSR cae a pocas unidades (ventana coseno),
// pero el pico ya ubica el blanco; re-centrada, el PSR vuelve a su valor normal. El fondo no sube.
// Un candidato además tiene que parecerse en colores al blanco elegido.
void SeguidorGeneral::barrer(const cv::Mat &bgr, cv::Point2f ancla)
{
    const cv::Size2f v = kcf_.ventana();
    const float paso = std::max(1.0f, p_.pasoFrac * std::min(v.width, v.height));
    if (grilla_.empty() || paso != pasoGrilla_ || std::hypot(ancla.x - anclaGrilla_.x, ancla.y - anclaGrilla_.y) > paso)
        armarGrilla(bgr, ancla);

    float mejorPsr = -1;
    cv::Point2f mejor;
    for (int i = 0; i < p_.ventanasPorCuadro; ++i) {
        const cv::Point2f q = grilla_[siguiente_];
        siguiente_ = (siguiente_ + 1) % grilla_.size();
        cv::Point2f p, p2;
        kcf_.probar(bgr, q, p);
        const float psr = kcf_.probar(bgr, dentro(p, bgr), p2);
        const bool fuerte = psr >= p_.psrReenganche * kcf_.psrReference();
        if (!kcf_.aceptable(psr) || !fuerte || psr <= mejorPsr) continue;
        cv::Rect_<float> caja = kcf_.roi();
        caja.x = p2.x - caja.width / 2.0f;
        caja.y = p2.y - caja.height / 2.0f;
        if (cubreElegido_ <= 0 || parecido(bgr, caja) >= p_.parecidoMin) {
            mejorPsr = psr;
            mejor = p2;
        }
    }
    if (mejorPsr < 0) return;

    // Candidato: la caja va ahí y el update() del cuadro siguiente decide. Si no lo confirma, se
    // vuelve a la grilla de inmediato (perdidos_ ya está en perdidosAmpliar).
    anclar(dentro(mejor, bgr));
    candidato_ = true;
    estado_ = EstadoGeneral::Anclado;
    perdidos_ = std::max(p_.perdidosAmpliar - 1, 0);
}
// -------------------------------------------------------------
// Centros cada `paso` px sobre todo el cuadro, del más cercano al anclaje al más lejano.
void SeguidorGeneral::armarGrilla(const cv::Mat &bgr, cv::Point2f ancla)
{
    const cv::Size2f v = kcf_.ventana();
    pasoGrilla_ = std::max(1.0f, p_.pasoFrac * std::min(v.width, v.height));
    anclaGrilla_ = ancla;
    grilla_.clear();
    // Recordemos: con un paso mayor que el cuadro (blanco grande, paso_frac alto) igual queda al
    // menos el centro; una grilla vacía no se puede recorrer.
    const float x0 = std::min(pasoGrilla_ / 2, bgr.cols / 2.0f), y0 = std::min(pasoGrilla_ / 2, bgr.rows / 2.0f);
    for (float y = y0; y < bgr.rows; y += pasoGrilla_)
        for (float x = x0; x < bgr.cols; x += pasoGrilla_) grilla_.emplace_back(x, y);
    std::sort(grilla_.begin(), grilla_.end(), [&](const cv::Point2f &a, const cv::Point2f &b) {
        return std::hypot(a.x - ancla.x, a.y - ancla.y) < std::hypot(b.x - ancla.x, b.y - ancla.y);
    });
    siguiente_ = 0;
}
// ==========================================================================================
// Colores:
// -------------------------------------------------------------
// Distintivos: las casillas que pesan en el centro del recuadro al menos el doble que en su
// entorno (el recuadro al doble de lado, sin él). Si cubren menos de kCubreMin del centro (un
// blanco del mismo color que el fondo), no hay con qué verificar. Se guarda su peso en el centro.
void SeguidorGeneral::aprenderColores(const cv::Mat &bgr, const cv::Rect &caja)
{
    constexpr float kCubreMin = 0.15f;
    colores_ = histograma(bgr, centroDe(cv::Rect_<float>(caja)));
    const std::vector<float> &centro = colores_;
    const cv::Rect entorno(caja.x - caja.width / 2, caja.y - caja.height / 2, caja.width * 2, caja.height * 2);
    const std::vector<float> fondo = histograma(bgr, entorno, caja);
    cubreElegido_ = 0;
    for (int i = 0; i < kCasillas; ++i) {
        if (centro[i] > 0.01f && centro[i] > 2 * fondo[i]) cubreElegido_ += centro[i];
        else colores_[i] = 0; // no distintiva
    }
    if (p_.parecidoMin <= 0 || cubreElegido_ < kCubreMin) cubreElegido_ = 0;
    parecido_ = 1;
}
// -------------------------------------------------------------
// Intersección del centro de caja con los colores distintivos, relativa a la selección (1: igual).
// Cada casilla cuenta a lo más lo que pesaba al elegir: llenar el centro con un solo color del
// blanco (la piel, en las casillas del rojo poco saturado) no basta.
float SeguidorGeneral::parecido(const cv::Mat &bgr, const cv::Rect_<float> &caja) const
{
    const std::vector<float> h = histograma(bgr, centroDe(caja));
    float comun = 0;
    for (int i = 0; i < kCasillas; ++i) comun += std::min(h[i], colores_[i]);
    return comun / cubreElegido_;
}
// -------------------------------------------------------------
void SeguidorGeneral::escribirTexto()
{
    switch (estado_) {
    case EstadoGeneral::SinSeleccion: std::snprintf(texto_, sizeof texto_, "SIN_SELECCION"); break;
    case EstadoGeneral::Siguiendo:
        if (cubreElegido_ > 0) std::snprintf(texto_, sizeof texto_, "KCF psr %.1f c %.2f", kcf_.psr(), parecido_);
        else std::snprintf(texto_, sizeof texto_, "KCF psr %.1f", kcf_.psr());
        break;
    case EstadoGeneral::Anclado: std::snprintf(texto_, sizeof texto_, "PERDIDO %d", perdidos_); break;
    case EstadoGeneral::Buscando: std::snprintf(texto_, sizeof texto_, "BUSCANDO %d", perdidos_); break;
    }
}
