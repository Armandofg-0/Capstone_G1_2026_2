// Detector y seguidor de puntos brillantes (spot tracker): un puntero laser, un LED, un
// reflector. Sirve al mismo lazo pan/tilt que el KCFTracker, pero no necesita que alguien
// le marque una caja inicial: encuentra el blanco por si solo, porque un punto laser es
// "mas brillante que lo que lo rodea".
//
// El codigo se recomienda leerlo junto a spot_sencillo.pdf, que sigue este orden:
//
//   Que brillo mirar: el canal       -> Params::canal, extraer()
//   Este pixel destaca? El CFAR      -> detectarEnVentana() (primera parte)
//   Parentesis: la imagen integral   -> Trabajo::S y Trabajo::Q, extraer()
//   De pixel a mancha                -> detectarEnVentana() (segunda parte)
//   Tiene forma de punto?            -> detectarEnVentana() (ejes) + formaValida()
//   Buscar en toda la imagen         -> buscarGrueso(), estado BUSCANDO
//   Confirmar                        -> update(), estado TENTATIVO
//   Seguir                           -> update(), estado SIGUIENDO
//
// Lo que el pdf no desarrolla (la aritmetica modular de las integrales, la vectorizacion
// del CFAR, el submuestreo del canal, la supresion de candidatos, la pista externa y la
// siembra desde afuera) se explica en spottracker.cpp, donde aparece.
//
// Notacion (simbolo del pdf -> nombre en el codigo):
//
//   m, mu, sigma     media(CUT), mu, sqrt(var)   brillo de la CUT y fondo del anillo
//   snr              snr (o s2 = snr^2)          se trabaja al cuadrado: sin raices
//   sigma_min        sigma_min (var_min)         piso de sigma (var_min = sigma_min^2)
//   R_max            radio_blob_max
//   sigma_mayor/menor  eje_mayor, eje_menor      ejes de la elipse equivalente
//   v                estela()                    estela admitida, en px/cuadro
//   p, v, alfa, beta _pos, _vel, alfa, beta      filtro alfa-beta de la ventana
//   z                Deteccion::centro           la medicion (centroide subpixel)
//
// Uso tipico:
//
//     SpotTracker tracker;                       // o SpotTracker(params)
//     for (;;) {
//         tracker.shift(-pan_px, -tilt_px);      // opcional: movimiento propio de la camara
//         tracker.update(frame);                 // frame: 8 bits, BGR o gris
//         cv::Point2f z;
//         if (tracker.medicion(z))
//             ;   // z va a kalman_actualizar(); si no, se le pasa NULL
//     }

#pragma once

#include <opencv2/core.hpp>
#include <cstdint>
#include <vector>

class SpotTracker
{
public:
    // Canal escalar sobre el que corre el CFAR (seccion "Que brillo mirar: el canal").
    // Los CROMA_* restan el maximo de los otros dos canales: un fondo blanco o gris da ~0
    // aunque este saturado, y el halo de un laser rojo da mucho.
    enum Canal { GRIS, ROJO, VERDE, AZUL, CROMA_ROJO, CROMA_VERDE, CROMA_AZUL };
    // Los tres estados de la figura de la maquina de estados del pdf.
    enum Estado { BUSCANDO, TENTATIVO, SIGUIENDO };
    // Por que no hubo deteccion en el ultimo intento (para calibrar sobre metraje propio):
    // no hubo motivo (NINGUNO), la ventana quedo fuera de la imagen, el snr fue muy bajo,
    // la mancha era demasiado extensa (se salia de la guarda), tenia mala forma o habia
    // otro candidato casi tan bueno (AMBIGUO).
    enum Rechazo { NINGUNO, FUERA_DE_IMAGEN, SNR_BAJO, EXTENDIDO, FORMA, AMBIGUO };

    // Parametros, agrupados por seccion del pdf. Los valores por defecto estan en
    // spottracker.cpp; el perfil laser cambia algunos desde config/torreta.ini.
    struct Params
    {
        // --- el canal -------------------------------------------------------------
        Canal canal;
        bool oscuro;              // blanco mas oscuro que el fondo: se invierte el canal

        // --- el CFAR --------------------------------------------------------------
        float umbral_adquisicion; // snr minimo para encontrar el punto
        // snr minimo para no perderlo, una vez enganchado. Es menor que el de adquisicion
        // (histeresis): cuesta mas engancharse que mantenerse enganchado.
        float umbral_seguimiento;
        // sigma_min, en niveles de gris. Un fondo saturado (todo en 255) tiene sigma ~0,
        // y sin este piso cualquier ruido daria un snr enorme.
        float sigma_min;
        // Altura minima del pico sobre el fondo, en niveles del canal (0..255). El snr solo
        // no basta: en croma el fondo oscuro tiene sigma ~0 y una mancha de pocos niveles
        // alcanza el umbral contra el piso sigma_min. 0 = sin este criterio.
        float contraste_min;
        int celda;                // semilado de la CUT (px): 1 -> 3x3
        int guarda_min;           // semilado minimo de la guarda (px)
        // Espesor del anillo (px, como maximo 10). Guarda + anillo se acota a 90 px de
        // trabajo (ver kSemiladoMax en spottracker.cpp).
        int anillo;

        // --- la mancha y su forma -------------------------------------------------
        // R_max: radio maximo del punto quieto (px). Lo que sea mas ancho (una lampara,
        // una tarjeta de color, el borde de algo brillante) se descarta. En movimiento se
        // admite que se alargue con la estela, pero no que engorde.
        float radio_blob_max;

        // --- buscar en toda la imagen ---------------------------------------------
        int decimacion;           // submuestreo de la etapa gruesa (1 = sin submuestreo)
        int max_candidatos;       // candidatos que se verifican a resolucion completa
        // Al buscar en toda la imagen, si otro candidato (a mas de 2 R_max) tiene
        // snr >= ambiguedad * el del elegido, no se elige ninguno: es preferible no medir
        // a afirmar un punto dudoso. 0 = sin esta regla.
        float ambiguedad;
        // Estela admitida al buscar (el punto puede venir ya en movimiento), y minima al
        // seguir (px/cuadro). Un valor mas grande aleja el anillo del fondo.
        float vel_adquisicion;

        // --- confirmar ------------------------------------------------------------
        int confirmaciones;       // detecciones seguidas para pasar de TENTATIVO a SIGUIENDO

        // --- seguir ---------------------------------------------------------------
        float radio_min;          // semilado minimo de la ventana (px)
        float radio_max;          // semilado maximo (px)
        float k_vel;              // la ventana cubre k_vel * |v| (v en px/cuadro)
        float crecimiento;        // factor de crecimiento de la ventana por cuadro perdido
        float retencion_rapidez;  // decaimiento por cuadro del pico de rapidez retenido
        // Sobre este semilado, la ventana se recorre de grueso a fino, como en la busqueda
        // global. Un punto tan rapido deja una estela larga, asi que no se pierde nada.
        float radio_grueso;
        int max_fallos;           // cuadros perdidos seguidos antes de volver a BUSCANDO
        // Filtro alfa-beta: alfa es cuanto se corrige la posicion hacia la medicion
        // (0 = nada, 1 = todo) y beta, cuanto se corrige la velocidad.
        float alfa, beta;

        Params();
    };

    // Resultado de una deteccion (secciones "De pixel a mancha" y "Tiene forma de punto?").
    struct Deteccion
    {
        cv::Point2f centro;       // centroide subpixel (px, imagen completa): la medicion z
        cv::Rect caja;            // caja de la mancha
        float snr;                // snr CFAR del pico
        int area;                 // pixeles de la mancha
        // sigma_mayor y sigma_menor de la elipse equivalente (px). Una estela de
        // movimiento es larga y angosta (eje_mayor grande y eje_menor chico).
        float eje_mayor;
        float eje_menor;
    };

    explicit SpotTracker(const Params &p = Params());

    // Procesa un cuadro. Devuelve true si hubo deteccion en este cuadro (en cualquier
    // estado; para el lazo de control usar medicion()).
    bool update(const cv::Mat &frame);

    // Medicion para el estimador: solo en SIGUIENDO y si hubo deteccion en este cuadro.
    bool medicion(cv::Point2f &z) const;

    // Sembrar el seguimiento desde afuera (un adquisidor externo): busca el blanco
    // dentro de `roi` y, si lo encuentra, pasa directo a SIGUIENDO (la confirmacion la
    // dio el detector externo). Devuelve si lo encontro.
    bool init(const cv::Rect &roi, const cv::Mat &frame);

    // Vuelve al estado inicial (BUSCANDO, sin historia).
    void reset();

    // Pista externa para la busqueda global (la prediccion del Kalman, por ejemplo). Vale
    // solo para el proximo update(): si en ese cuadro hay que buscar en toda la imagen,
    // primero se busca en un cuadrado de semilado `radio` alrededor de `centro`, y en
    // cualquier caso los candidatos se prueban por cercania a `centro` y no por snr.
    void sugerir(cv::Point2f centro, float radio)
    {
        _sugerencia = true;
        _sug_centro = centro;
        _sug_radio = radio;
    }

    // Busqueda en toda la imagen que no toca el estado del tracker (la usa la barrida
    // global, retador.h): devuelve en out todas las detecciones verificadas (hasta
    // max_candidatos), de mayor a menor snr, salvo las que esten a menos de radio_excl de
    // excluir. Devuelve cuantas encontro.
    int candidatosGlobales(const cv::Mat &frame, cv::Point2f excluir, float radio_excl,
                           std::vector<Deteccion> &out);

    // Trasladar la prediccion antes del proximo update() (movimiento de la torreta).
    void shift(float dx, float dy) { _pos.x += dx; _pos.y += dy; }

    bool lost() const { return _estado != SIGUIENDO; }
    Estado estado() const { return _estado; }
    const Deteccion &ultima() const { return _det; }     // valida si detectado()
    bool detectado() const { return _detectado; }
    cv::Point2f posicion() const { return _pos; }        // estimada (alfa-beta)
    cv::Point2f velocidad() const { return _vel; }       // px/cuadro
    float snr() const { return _detectado ? _det.snr : 0.0f; }
    // Ventana de busqueda usada en el ultimo update (vacia si fue busqueda global).
    cv::Rect ventana() const { return _ventana; }
    Rechazo rechazo() const { return _rechazo; }

    Params params;

private:
    // Region de trabajo: el canal extraido (quizas submuestreado) y sus imagenes integrales
    // (seccion "Parentesis: la imagen integral"). "Pixeles de trabajo" son los pixeles de
    // esta region: si d = 2, cada pixel de trabajo es el promedio de un bloque de 2x2
    // pixeles de la imagen.
    struct Trabajo
    {
        int W, H, d;             // tamano en pixeles de trabajo y factor de submuestreo
        cv::Point origen;        // esquina de la region en la imagen completa
        std::vector<uint8_t> ch; // canal, W*H
        std::vector<uint32_t> S; // integral de ch, (W+1)*(H+1), modulo 2^32
        std::vector<uint32_t> Q; // integral de ch^2, modulo 2^32
    };

    // Detectar un punto en una zona (en el orden del pdf).
    void extraer(const cv::Mat &frame, const cv::Rect &r, int d, Trabajo &t) const;
    bool detectarEnVentana(const cv::Mat &frame, cv::Point2f centro, float radio, int guarda,
                           float umbral, Deteccion &out);
    bool formaValida(const Deteccion &det, float v) const;
    // todas: si no es nulo, no se detiene en el primer candidato valido y guarda todos los
    // que pasan (salvo los que esten a menos de radio_excl de *excluir).
    bool buscarGrueso(const cv::Mat &frame, const cv::Rect &zona, int guarda_px, float umbral,
                      float v_lim, const cv::Point2f *pred, Deteccion &out,
                      std::vector<Deteccion> *todas = nullptr, const cv::Point2f *excluir = nullptr,
                      float radio_excl = 0.0f);

    // Seguir: tamanos que se adaptan.
    float rapidez() const;
    float estela() const;
    int guardaSeguimiento() const;
    void aceptar(const Deteccion &det);

    // Buffers de trabajo. Se reservan una vez y se reutilizan en cada cuadro, para no
    // pedir memoria nueva en cada llamada.
    Trabajo _local, _global;     // region de la ventana local y de la busqueda gruesa
    std::vector<float> _mapa;    // snr^2 de la busqueda gruesa
    std::vector<float> _fila;    // snr^2 de una fila, en la busqueda fina
    std::vector<uint8_t> _marca; // pixeles ya pintados de la mancha
    std::vector<int> _pila;      // pila de pixeles pendientes al pintar la mancha
    std::vector<Deteccion> _candidatos; // de la busqueda global, para la regla de ambiguedad

    Estado _estado;
    cv::Point2f _pos, _vel;      // p y v del filtro alfa-beta
    int _aciertos, _fallos;      // detecciones y fallos seguidos
    bool _detectado;             // hubo deteccion en el ultimo update
    Deteccion _det;              // ultima deteccion aceptada
    float _radio_blob;           // radio de la ultima mancha, para adaptar la guarda
    float _rapidez;              // pico de |v| retenido (px/cuadro)
    cv::Rect _ventana;
    Rechazo _rechazo;
    bool _sugerencia;            // pista externa para la proxima busqueda global
    cv::Point2f _sug_centro;
    float _sug_radio;
};
