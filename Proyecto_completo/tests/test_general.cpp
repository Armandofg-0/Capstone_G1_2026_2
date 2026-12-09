// test_general.cpp: SeguidorGeneral (perfil general, pi/1_percepcion/general.h) sobre video
// sintético: seguir, re-engancharse tras oclusión (anclado) o salida de cuadro (búsqueda amplia),
// no engancharse con el fondo, y la selección del dashboard.
#include "general.h"
#include "prueba.h"
#include "video_sintetico.h"

#include <cmath>
#include <cstring>

static const int LADO = 40;

static ParametrosGeneral parametros(void)
{
    ParametrosGeneral p;
    p.perdidosAmpliar = 10;
    return p;
}
static double error_px(const DeteccionGeneral &d, cv::Point2f c) { return std::hypot(d.x - c.x, d.y - c.y); }

// Seguidor con el objeto seleccionado en c y n cuadros siguiéndolo quieto.
static void arrancar(SeguidorGeneral &s, const cv::Mat &f, const cv::Mat &obj, cv::Point2f c, int n)
{
    s.fijarParametros(parametros());
    CHECK(s.seleccionar(caja_en(c, LADO), componer(f, obj, c)));
    for (int k = 0; k < n; ++k) s.procesar(componer(f, obj, c));
}
// Cuadros desde que el objeto reaparece en c (quieto) hasta que hay detección, hasta max cuadros.
// Devuelve max + 1 si nunca. En ultima queda la detección del cuadro en que volvió.
static int cuadros_hasta_volver(SeguidorGeneral &s, const cv::Mat &f, const cv::Mat &obj, cv::Point2f c, int max,
                                DeteccionGeneral &ultima)
{
    for (int k = 1; k <= max; ++k) {
        ultima = s.procesar(componer(f, obj, c));
        if (ultima.hay) return k;
    }
    return max + 1;
}

static void sin_seleccion(void)
{
    SeguidorGeneral s;
    s.fijarParametros(parametros());
    const DeteccionGeneral d = s.procesar(con_ruido(fondo_sintetico(1)));
    CHECK(!d.hay);
    CHECK(s.estado() == EstadoGeneral::SinSeleccion);
    CHECK(std::strcmp(s.textoEstado(), "SIN_SELECCION") == 0);
}

static void sigue_movimiento_suave(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    SeguidorGeneral s;
    cv::Point2f c(200, 240);
    arrancar(s, f, obj, c, 0);
    for (int k = 0; k < 60; ++k) {
        c.x += 2;
        const DeteccionGeneral d = s.procesar(componer(f, obj, c));
        CHECK(d.hay);
        CHECK(error_px(d, c) < 3);
    }
    CHECK(s.estado() == EstadoGeneral::Siguiendo);
    CHECK(std::strncmp(s.textoEstado(), "KCF psr", 7) == 0);
}

// Como main.cpp: se elige sobre el cuadro y ese mismo cuadro se procesa. El modelo contra su propia
// imagen da un PSR ~30 veces el normal: si fuera la referencia, el cuadro siguiente quedaría perdido.
static void seleccion_y_proceso_en_el_mismo_cuadro(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    const cv::Point2f c(200, 240);
    SeguidorGeneral s;
    s.fijarParametros(parametros());
    const cv::Mat primero = componer(f, obj, c);
    CHECK(s.seleccionar(caja_en(c, LADO), primero));
    s.procesar(primero);
    for (int k = 0; k < 20; ++k) {
        const DeteccionGeneral d = s.procesar(componer(f, obj, c));
        CHECK(d.hay);
        CHECK(error_px(d, c) < 3);
    }
    CHECK(s.estado() == EstadoGeneral::Siguiendo);
}

static void oclusion_quieto(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    SeguidorGeneral s;
    const cv::Point2f c(300, 240);
    arrancar(s, f, obj, c, 20);
    for (int k = 0; k < 30; ++k) {
        CHECK(!s.procesar(con_ruido(f)).hay);
        if (k == 5) CHECK(s.estado() == EstadoGeneral::Anclado);
    }
    CHECK(s.estado() == EstadoGeneral::Buscando);
    CHECK(std::strncmp(s.textoEstado(), "BUSCANDO", 8) == 0);
    DeteccionGeneral d;
    CHECK(cuadros_hasta_volver(s, f, obj, c, 3, d) <= 3);
    CHECK(error_px(d, c) < 4);
    CHECK(s.estado() == EstadoGeneral::Siguiendo);
}

static void oclusion_con_prediccion(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    SeguidorGeneral s;
    cv::Point2f c(150, 240);
    arrancar(s, f, obj, c, 0);
    for (int k = 0; k < 20; ++k) {
        c.x += 3;
        s.procesar(componer(f, obj, c));
    }
    // Tapado 25 cuadros mientras sigue moviéndose (75 px): la predicción (perfecta) lo acompaña.
    for (int k = 0; k < 25; ++k) {
        c.x += 3;
        s.fijarPrediccion(c.x, c.y);
        CHECK(!s.procesar(con_ruido(f)).hay);
    }
    int n = 0;
    DeteccionGeneral d;
    for (n = 1; n <= 2; ++n) {
        c.x += 3;
        s.fijarPrediccion(c.x, c.y);
        d = s.procesar(componer(f, obj, c));
        if (d.hay) break;
    }
    CHECK(n <= 2);
    CHECK(error_px(d, c) < 4);
}

static void sale_y_vuelve_opuesto(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    SeguidorGeneral s;
    cv::Point2f c(100, 240);
    arrancar(s, f, obj, c, 10);
    for (int k = 0; k < 10; ++k) { // sale por la izquierda
        c.x -= 15;
        s.procesar(componer(f, obj, c));
    }
    for (int k = 0; k < 20; ++k) s.procesar(con_ruido(f));
    // Grilla: centros cada paso = pasoFrac * ventana, sobre 640x480.
    const ParametrosGeneral p = parametros();
    const double paso = p.pasoFrac * p.padding * LADO;
    const int n_grilla = (int)std::ceil(VS_ANCHO / paso) * (int)std::ceil(VS_ALTO / paso);
    const int max = (int)std::ceil((double)n_grilla / p.ventanasPorCuadro) + p.perdidosAmpliar + 3;
    DeteccionGeneral d;
    const int n = cuadros_hasta_volver(s, f, obj, {540, 240}, max, d);
    CHECK(n <= max);
    CHECK(error_px(d, {540, 240}) < 4);
}

static void fondo_sin_objeto(void)
{
    const cv::Mat f = fondo_sintetico(1), otro = fondo_sintetico(3), obj = objeto_sintetico(LADO, 2);
    SeguidorGeneral s;
    arrancar(s, f, obj, {300, 240}, 5);
    int falsos = 0;
    for (int k = 0; k < 200; ++k)
        if (s.procesar(con_ruido(otro)).hay) falsos++;
    CHECK(falsos == 0);
}

static void nueva_seleccion(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2), obj2 = objeto_sintetico(LADO, 4);
    SeguidorGeneral s;
    arrancar(s, f, obj, {300, 240}, 5);
    for (int k = 0; k < 15; ++k) s.procesar(con_ruido(f));
    CHECK(s.estado() == EstadoGeneral::Buscando);
    cv::Point2f c(400, 200);
    CHECK(s.seleccionar(caja_en(c, LADO), componer(f, obj2, c)));
    CHECK(s.estado() == EstadoGeneral::Siguiendo);
    for (int k = 0; k < 20; ++k) {
        c.x += 2;
        const DeteccionGeneral d = s.procesar(componer(f, obj2, c));
        CHECK(d.hay);
        CHECK(error_px(d, c) < 3);
    }
}

static void seleccion_en_borde(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    SeguidorGeneral s;
    s.fijarParametros(parametros());
    // Objeto en la esquina, recuadro que se sale del cuadro: se recorta y sigue.
    const cv::Point2f esquina(20, 20);
    CHECK(s.seleccionar(cv::Rect(-10, -10, 50, 50), componer(f, obj, esquina)));
    for (int k = 0; k < 10; ++k) {
        const DeteccionGeneral d = s.procesar(componer(f, obj, esquina));
        CHECK(d.hay);
        CHECK(error_px(d, esquina) < 6);
    }
    // 10x10 tras recortar: vale. 4x4: se ignora y no cambia nada.
    CHECK(s.seleccionar(cv::Rect(630, 470, 20, 20), componer(f, obj, esquina)));
    const EstadoGeneral antes = s.estado();
    CHECK(!s.seleccionar(cv::Rect(636, 476, 20, 20), componer(f, obj, esquina)));
    CHECK(s.estado() == antes);
}

static void prediccion_fuera_de_cuadro(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    SeguidorGeneral s;
    arrancar(s, f, obj, {300, 240}, 10);
    for (int k = 0; k < 15; ++k) {
        s.fijarPrediccion(-200, 900);
        CHECK(!s.procesar(con_ruido(f)).hay);
    }
    const ParametrosGeneral p = parametros();
    const double paso = p.pasoFrac * p.padding * LADO;
    const int n_grilla = (int)std::ceil(VS_ANCHO / paso) * (int)std::ceil(VS_ALTO / paso);
    const int max = (int)std::ceil((double)n_grilla / p.ventanasPorCuadro) + 3;
    DeteccionGeneral d;
    CHECK(cuadros_hasta_volver(s, f, obj, {320, 240}, max, d) <= max);
    CHECK(error_px(d, {320, 240}) < 4);
}

// paso_frac = 1 (válido en el ini) con un blanco grande: paso/2 pasa el alto del cuadro y la grilla
// quedaría vacía. No debe reventar, y debe seguir buscando (al menos el centro del cuadro).
static void grilla_con_blanco_grande(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(400, 2);
    SeguidorGeneral s;
    ParametrosGeneral p = parametros();
    p.pasoFrac = 1.0f;
    s.fijarParametros(p);
    const cv::Point2f c(320, 240);
    CHECK(s.seleccionar(caja_en(c, 400), componer(f, obj, c)));
    for (int k = 0; k < 5; ++k) s.procesar(componer(f, obj, c));
    for (int k = 0; k < 15; ++k) s.procesar(con_ruido(f));
    CHECK(s.estado() == EstadoGeneral::Buscando);
}

// Un objeto parecido (el mismo tablero con dos casillas cambiadas) en otro lugar, mientras el
// blanco no está: la búsqueda amplia no debe re-engancharse con él.
static void no_engancha_con_parecido(void)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 2);
    cv::Mat parecido = obj.clone();
    parecido(cv::Rect(0, 0, 10, 10)).setTo(cv::Scalar(30, 200, 90));
    parecido(cv::Rect(30, 20, 10, 10)).setTo(cv::Scalar(220, 40, 160));
    SeguidorGeneral s;
    arrancar(s, f, obj, {150, 240}, 20);
    int falsos = 0;
    for (int k = 0; k < 300; ++k)
        if (s.procesar(componer(f, parecido, {480, 240})).hay) falsos++;
    CHECK(falsos == 0);
}

// El blanco se va y en su lugar queda su misma forma con otros colores (los canales permutados):
// el KCF (FHOG, gradientes) no ve la diferencia, como con el fondo de contraste que el PSR no
// distingue de un movimiento rápido. Solo los colores lo dan por perdido. Con parecido_min = 0 lo
// seguiría, lo que muestra que la escena sí engaña al KCF.
// (Semilla 3: el tablero de la 2 tiene casillas cuyo color permutado se parece al original.)
static int cuadros_sobre_el_impostor(float parecidoMin)
{
    const cv::Mat f = fondo_sintetico(1), obj = objeto_sintetico(LADO, 3);
    cv::Mat impostor(obj.size(), obj.type());
    const int de_a[] = {0, 1, 1, 2, 2, 0};
    cv::mixChannels(&obj, 1, &impostor, 1, de_a, 3);
    const cv::Point2f c(300, 240);
    ParametrosGeneral p = parametros();
    p.parecidoMin = parecidoMin;
    SeguidorGeneral s;
    s.fijarParametros(p);
    CHECK(s.seleccionar(caja_en(c, LADO), componer(f, obj, c)));
    for (int k = 0; k < 20; ++k) CHECK(s.procesar(componer(f, obj, c)).hay);
    int siguiendo = 0;
    for (int k = 0; k < 30; ++k)
        if (s.procesar(componer(f, impostor, c)).hay) siguiendo++;
    return siguiendo;
}
static void colores_descartan_el_impostor(void)
{
    CHECK(cuadros_sobre_el_impostor(0) == 30);
    CHECK(cuadros_sobre_el_impostor(0.3f) == 0);
}

int main(void)
{
    PRUEBA(grilla_con_blanco_grande);
    PRUEBA(no_engancha_con_parecido);
    PRUEBA(sin_seleccion);
    PRUEBA(sigue_movimiento_suave);
    PRUEBA(oclusion_quieto);
    PRUEBA(oclusion_con_prediccion);
    PRUEBA(sale_y_vuelve_opuesto);
    PRUEBA(fondo_sin_objeto);
    PRUEBA(nueva_seleccion);
    PRUEBA(seleccion_en_borde);
    PRUEBA(prediccion_fuera_de_cuadro);
    // Al final: el ruido de los cuadros sale de un generador compartido, y antes cambiaría el de las demás.
    PRUEBA(seleccion_y_proceso_en_el_mismo_cuadro);
    PRUEBA(colores_descartan_el_impostor);
    FIN_PRUEBAS();
}
