// test_kcf.cpp: KCF + FHOG de pi/1_percepcion sobre video sintético (tests/video_sintetico.h).
// Lo nuevo respecto del prototipo: probar() (no toca el estado), aceptable() y ventana().
#include "kcftracker.hpp"
#include "prueba.h"
#include "video_sintetico.h"

static const int LADO = 40;

static cv::Point2f centro(const cv::Rect_<float> &r) { return {r.x + r.width / 2, r.y + r.height / 2}; }

// Seguidor iniciado sobre el objeto en c, en el fondo f.
static void iniciar(KCFTracker &kcf, const cv::Mat &f, const cv::Mat &obj, cv::Point2f c)
{
    kcf.init(caja_en(c, LADO), componer(f, obj, c));
}

static void sigue_movimiento_suave(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    KCFTracker kcf;
    cv::Point2f c(200, 240);
    iniciar(kcf, f, obj, c);
    for (int k = 0; k < 60; ++k) {
        c.x += 2;
        kcf.update(componer(f, obj, c));
        CHECK(!kcf.lost());
        CHECK_CERCA(centro(kcf.roi()).x, c.x, 3);
        CHECK_CERCA(centro(kcf.roi()).y, c.y, 3);
    }
}

static void probar_no_cambia_estado(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    KCFTracker a, b; // b es el gemelo que nunca llama probar()
    cv::Point2f c(200, 240);
    const cv::Mat primero = componer(f, obj, c); // mismo cuadro (y ruido) para los dos
    a.init(caja_en(c, LADO), primero);
    b.init(caja_en(c, LADO), primero);
    for (int k = 0; k < 20; ++k) {
        c.x += 2;
        const cv::Mat img = componer(f, obj, c);
        a.update(img);
        b.update(img);
    }
    const cv::Rect_<float> roi = a.roi();
    const float psr = a.psr(), ref = a.psrReference();
    const cv::Mat img = componer(f, obj, c);
    const cv::Point2f centros[5] = {{100, 100}, {320, 240}, {600, 50}, {10, 470}, {c.x, c.y}};
    for (const cv::Point2f &q : centros) {
        cv::Point2f p;
        a.probar(img, q, p);
    }
    CHECK(a.roi() == roi);
    CHECK(a.psr() == psr);
    CHECK(a.psrReference() == ref);
    c.x += 2;
    const cv::Mat sig = componer(f, obj, c);
    CHECK(a.update(sig) == b.update(sig));
    CHECK(a.psr() == b.psr());
}

static void probar_encuentra_objeto_lejos(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    KCFTracker kcf;
    cv::Point2f c(200, 240);
    iniciar(kcf, f, obj, c);
    for (int k = 0; k < 15; ++k) kcf.update(componer(f, obj, c)); // calienta la referencia
    const cv::Mat img = componer(f, obj, {450, 300});
    cv::Point2f p;
    const float psr = kcf.probar(img, {450, 300}, p);
    CHECK(kcf.aceptable(psr));
    CHECK_CERCA(p.x, 450, 4);
    CHECK_CERCA(p.y, 300, 4);
    // Ventana corrida 20 px en x e y: el PSR cae (ventana coseno) pero el pico ya ubica el
    // objeto; una segunda prueba centrada ahí lo confirma.
    kcf.probar(img, {430, 280}, p);
    CHECK_CERCA(p.x, 450, 4);
    CHECK_CERCA(p.y, 300, 4);
    cv::Point2f p2;
    CHECK(kcf.aceptable(kcf.probar(img, p, p2)));
    CHECK_CERCA(p2.x, 450, 4);
    CHECK_CERCA(p2.y, 300, 4);
    const float psr2 = kcf.probar(img, {100, 100}, p);
    CHECK(!kcf.aceptable(psr2));
}

static void aceptable_igual_a_lost(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    KCFTracker kcf;
    const cv::Point2f c(300, 240);
    iniciar(kcf, f, obj, c);
    for (int k = 0; k < 30; ++k) {
        kcf.update(k < 20 ? componer(f, obj, c) : con_ruido(f));
        CHECK(kcf.lost() == !kcf.aceptable(kcf.psr()));
    }
    CHECK(kcf.lost()); // sin el objeto, perdido
}

// Recién elegido (3 cuadros, sin 12 de historia), el blanco desaparece: el fondo en su lugar da un
// PSR de 5 a 10, sobre el piso absoluto. Debe contar como perdido igual (criterio relativo), o el
// KCF seguiría al fondo y lo aprendería.
static void pierde_el_blanco_recien_elegido(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    KCFTracker kcf;
    const cv::Point2f c(200, 240);
    iniciar(kcf, f, obj, c);
    for (int k = 0; k < 3; ++k) kcf.update(componer(f, obj, c));
    for (int k = 0; k < 10; ++k) {
        kcf.update(con_ruido(f));
        CHECK(kcf.lost());
    }
}

static void ventana_es_padding_por_objeto(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    KCFTracker kcf;
    iniciar(kcf, f, obj, {300, 240});
    const cv::Size2f v = kcf.ventana();
    // Recordemos: el parche se redondea a celdas pares y suma dos celdas de contorno.
    CHECK(v.width >= kcf.padding * LADO * 0.9f && v.width <= kcf.padding * LADO * 1.3f);
    CHECK(v.height >= kcf.padding * LADO * 0.9f && v.height <= kcf.padding * LADO * 1.3f);
}

int main(void)
{
    PRUEBA(sigue_movimiento_suave);
    PRUEBA(probar_no_cambia_estado);
    PRUEBA(probar_encuentra_objeto_lejos);
    PRUEBA(aceptable_igual_a_lost);
    PRUEBA(pierde_el_blanco_recien_elegido);
    PRUEBA(ventana_es_padding_por_objeto);
    FIN_PRUEBAS();
}
