// general.h: seguidor del perfil general. El usuario elige el blanco con un recuadro en el
// dashboard y se sigue con KCF + FHOG (kcftracker.hpp), a 640x480.

// Ideas clave: cada cuadro (procesar):
//   1. SIGUIENDO: update() normal del KCF. Si su pico deja de ser confiable (PSR), queda perdido.
//   2. ANCLADO: perdido, la ventana del KCF se lleva a la predicción del EKF (fijarPrediccion) o,
//      sin ella, se queda en la última posición confiable. El modelo no aprende mientras tanto;
//      si el blanco reaparece cerca, update() se re-engancha solo.
//   3. BUSCANDO: tras perdidosAmpliar cuadros perdido, además se prueba el filtro congelado en
//      unas pocas ventanas por cuadro de una grilla sobre todo el cuadro, de la más cercana al
//      anclaje a la más lejana. Cada ventana se prueba dos veces: en la grilla y re-centrada donde
//      quedó el pico (el PSR cae rápido si la ventana está corrida, pero el pico ya ubica el blanco).
//   4. Re-enganche: la mejor ventana que pasa el criterio del KCF mueve la caja ahí (ANCLADO), y
//      recién el update() del cuadro siguiente lo confirma y entrega medición.
// Colores: al elegir se anotan los colores del centro del recuadro que casi no están en su
// entorno (los distintivos). Una caja (la de update() o un candidato de la grilla) se acepta
// solo si su centro comparte con ellos (intersección de histogramas) parecidoMin de lo que
// pesaban al elegir. Recordemos: el
// PSR solo no distingue un movimiento rápido del blanco que se va y deja el fondo (ambos caen a
// ~0,3 de la referencia); los colores sí. Un blanco sin colores distintivos no se verifica, y
// usa un psr_caida más alto (psrCaidaSinColores).
// Tres filtros contra un re-enganche falso: la doble prueba, la confirmación por update() y,
// fuera de aquí, las `confirmar` detecciones seguidas del supervisor (seguimiento.h).
// No se rinde: busca hasta re-engancharse o hasta que se elija otro blanco.
//
// Los parámetros se leen de [kcf] de parametros.ini (pi/main.cpp).

#ifndef GENERAL_H
#define GENERAL_H

#include "kcftracker.hpp"

#include <opencv2/core.hpp>
#include <vector>

// ==========================================================================================
// Tipos:
// -------------------------------------------------------------
// Parámetros ajustables ([kcf] de parametros.ini):
struct ParametrosGeneral
{
    // KCF
    float interpFactor = 0.012f;     // interp_factor: tasa de aprendizaje del modelo
    float padding = 2.5f;            // padding: lado de la ventana / lado del blanco
    int templateSize = 96;           // template_size: lado mayor del parche reescalado (px)
    float scaleStep = 1.02f;         // scale_step: paso multiescala (1 la desactiva)
    float psrMin = 5.0f;             // psr_min: piso absoluto del PSR
    float psrCaida = 0.32f;          // psr_caida: perdido si PSR < esto * su referencia
    float psrCaidaSinColores = 0.4f; // psr_caida_sin_colores: lo mismo, si no se verifican colores
    // Re-enganche
    int perdidosAmpliar = 10;        // perdidos_ampliar: cuadros anclado antes de buscar en grilla
    int ventanasPorCuadro = 2;       // ventanas_por_cuadro: de la grilla, por cuadro (2 probar c/u)
    float pasoFrac = 0.35f;          // paso_frac: paso de la grilla / lado de la ventana
    // psr_reenganche: un candidato de la grilla exige PSR >= esto * su referencia (más estricto
    // que psr_caida: lejos de donde se esperaba el blanco, un objeto parecido da ~0,6 y el blanco
    // ~1). 0 lo desactiva (queda solo el criterio del KCF).
    float psrReenganche = 0.75f;
    // parecido_min: la caja se acepta solo si comparte al menos esto de los colores distintivos
    // del blanco elegido (ver Colores, arriba). 0 lo desactiva.
    float parecidoMin = 0.3f;
};
// -------------------------------------------------------------
// Resultado de un cuadro:
struct DeteccionGeneral
{
    bool hay = false;                // se siguió el blanco en este cuadro
    float x = 0, y = 0;              // centro de la caja (px): la z del EKF
    cv::Rect caja;                   // caja del KCF (px)
    float psr = 0;                   // PSR del pico
};
// -------------------------------------------------------------
enum class EstadoGeneral { SinSeleccion, Siguiendo, Anclado, Buscando };
// ==========================================================================================
// Seguidor:
// -------------------------------------------------------------
class SeguidorGeneral
{
public:
    // -------------------------------------------------------------
    // Interfaz (la usa main.cpp):
    void fijarParametros(const ParametrosGeneral &p);
    // (Re)inicia el KCF en r, recortado al cuadro. Bajo 8 px por lado lo ignora y devuelve false.
    bool seleccionar(const cv::Rect &r, const cv::Mat &bgr);
    // Píxel donde el EKF espera el blanco. Vale solo para el próximo procesar().
    void fijarPrediccion(float x, float y);
    // Sigue el blanco en un cuadro BGR (no se modifica)
    DeteccionGeneral procesar(const cv::Mat &bgr);
    EstadoGeneral estado() const { return estado_; }
    // "SIN_SELECCION", "KCF psr 12.3 c 0.95", "PERDIDO 7" o "BUSCANDO 42" (para estado_perfil;
    // c: parecido de colores, sin él si el blanco no tiene colores distintivos)
    const char *textoEstado() const { return texto_; }

private:
    // -------------------------------------------------------------
    // Funciones (general.cpp, en el mismo orden):
    void anclar(cv::Point2f c);
    void barrer(const cv::Mat &bgr, cv::Point2f ancla);
    void armarGrilla(const cv::Mat &bgr, cv::Point2f ancla);
    void aprenderColores(const cv::Mat &bgr, const cv::Rect &caja);
    float parecido(const cv::Mat &bgr, const cv::Rect_<float> &caja) const;
    void escribirTexto();

    // -------------------------------------------------------------
    // Variables:
    ParametrosGeneral p_;
    KCFTracker kcf_;
    EstadoGeneral estado_ = EstadoGeneral::SinSeleccion;
    bool hayPrediccion_ = false;
    cv::Point2f prediccion_;
    cv::Point2f ultima_;             // última posición confiable (px)
    int perdidos_ = 0;               // cuadros seguidos perdido
    bool candidato_ = false;         // la grilla movió la caja: el próximo update() no se ancla
    cv::Mat cuadroElegido_;          // copia del cuadro de la selección, hasta el próximo procesar()
    // Colores del blanco elegido
    std::vector<float> colores_;     // histograma del centro al elegir, solo casillas distintivas
    float cubreElegido_ = 0;         // su suma; 0: sin verificar
    float parecido_ = 0;             // último parecido medido (para estado_perfil)
    // Grilla de la búsqueda amplia
    std::vector<cv::Point2f> grilla_;
    size_t siguiente_ = 0;           // próxima ventana a probar (circular)
    cv::Point2f anclaGrilla_;        // anclaje con que se ordenó la grilla
    float pasoGrilla_ = 0;
    char texto_[24] = "SIN_SELECCION";
};

#endif
