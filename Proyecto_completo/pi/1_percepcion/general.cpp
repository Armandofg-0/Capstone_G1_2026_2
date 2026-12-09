// general.cpp: seguidor del perfil general (ver general.h).
#include "general.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {
// Punto recortado al cuadro.
cv::Point2f dentro(cv::Point2f c, const cv::Mat &img)
{
    return {std::min(std::max(c.x, 0.0f), img.cols - 1.0f), std::min(std::max(c.y, 0.0f), img.rows - 1.0f)};
}
cv::Point2f centro(const cv::Rect_<float> &r) { return {r.x + r.width / 2.0f, r.y + r.height / 2.0f}; }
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

    estado_ = EstadoGeneral::Siguiendo;
    ultima_ = centro(cv::Rect_<float>(caja));
    perdidos_ = 0;
    candidato_ = false;
    hayPrediccion_ = false;
    grilla_.clear();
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

    // Anclaje: dónde se espera el blanco mientras está perdido.
    const cv::Point2f ancla = dentro(hayPred ? prediccion_ : ultima_, bgr);
    if (estado_ != EstadoGeneral::Siguiendo && !candidato_) anclar(ancla);
    candidato_ = false;

    const cv::Rect r = kcf_.update(bgr);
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
        if (kcf_.aceptable(psr) && fuerte && psr > mejorPsr) {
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
// -------------------------------------------------------------
void SeguidorGeneral::escribirTexto()
{
    switch (estado_) {
    case EstadoGeneral::SinSeleccion: std::snprintf(texto_, sizeof texto_, "SIN_SELECCION"); break;
    case EstadoGeneral::Siguiendo: std::snprintf(texto_, sizeof texto_, "KCF psr %.1f", kcf_.psr()); break;
    case EstadoGeneral::Anclado: std::snprintf(texto_, sizeof texto_, "PERDIDO %d", perdidos_); break;
    case EstadoGeneral::Buscando: std::snprintf(texto_, sizeof texto_, "BUSCANDO %d", perdidos_); break;
    }
}
