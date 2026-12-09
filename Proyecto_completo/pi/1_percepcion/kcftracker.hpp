// Cómo funciona, en pocas palabras? Al comenzar, el seguidor recibe una caja con el
// blanco y "aprende" su apariencia: construye un filtro que, al compararlo con un pedazo
// de imagen, da una respuesta muy alta justo donde esta el blanco y baja en el resto. En
// cada cuadro nuevo, aplica ese filtro en una ventana alrededor de la ultima posicion
// conocida y mira donde quedo el pico de la respuesta: ese es el desplazamiento del
// blanco. Luego actualiza un poquito el filtro con la apariencia nueva, para adaptarse a
// cambios lentos (de luz, de angulo, etc.).
//
// El truco que lo hace tan rapido es que, para aprender, usa como ejemplos TODAS las
// versiones desplazadas del parche (corrido un pixel, dos, etc.), y gracias a una
// propiedad matematica de esos desplazamientos (forman una matriz "circulante"), todos
// los cálculos se pueden hacer con la FFT en muy poco tiempo. La
// parte "kernelizada" significa que la comparacion no es un simple producto, sino una
// funcion mas flexible (un kernel gaussiano), lo que le permite distinguir mejor al
// blanco del fondo.

// El codigo, como siempre, se recomienda leerlo junto a su archivo pdf asociado:
//
//   Entrenar    -> train()             secciones "Entrenar: el costo" a "Que hace alpha"
//   Detectar    -> detect()            seccion "Detectar"
//   Confiar     -> update() + psr()    seccion "Cuanto confiar en el pico? El PSR"
//   Actualizar  -> update() + train()  seccion "Actualizar"
//
// Lo que el pdf no desarrolla (la ventana coseno, el recentrado del mapa, el pico con
// precision sub-celda, la busqueda en tres escalas y la ventana que se sale de la
// imagen) se explica en kcftracker.cpp.
//
// Notación:
//   x            _x             modelo de apariencia: FHOG del parche, 31 filas x 576
//   x^           _xf            su DFT por canal, en cache para no recalcularla al detectar
//   ||x||^2      _x_sqnorm      en cache, por la misma razon
//   z            z              parche del cuadro nuevo, donde se busca al objeto
//   y^           _yf            DFT de la campana gaussiana y (la respuesta pedida)
//   alpha^       _alphaf        pesos duales en Fourier: alpha^ = y^ / (k^xx^ + lambda)
//   k^xx, k^xz   kxx, kxz       autocorrelacion y correlacion cruzada de kernel
//   r            r, response    mapa de respuesta (response es r recentrado)
//   lambda       lambda         regularizador del costo J(w)
//   sigma        sigma          ancho del kernel gaussiano
//   eta          interp_factor  tasa de mezcla de "Actualizar"
//   P^u x        (no existe)    los desplazamientos nunca se construyen: Fourier los
//                               resuelve todos de una vez

#pragma once

#include <opencv2/core.hpp>
#include <functional>
#include <vector>

class KCFTracker
{
public:
    KCFTracker();
    // DESCRIPCIÓN DE TODAS LAS FUNCIONES QUE CONTIENE LA CLASE KCFTRACKER:
    // Comenzar a seguir "roi" en "image".
    void init(const cv::Rect &roi, const cv::Mat &image);

    // Seguir hacia el cuadro siguiente.
    cv::Rect update(const cv::Mat &image);

    // --- confianza (seccion "Cuanto confiar en el pico? El PSR") ---------------------
    // PSR = (r_max - mu) / s del ultimo mapa de respuesta r: cuantas desviaciones
    // estandar sobresale el pico sobre el resto del mapa. Ideal sobre 10.
    float psr() const { return _psr; }

    // Referencia con la que se compara psr(): promedio exponencial del PSR sobre los
    // cuadros que el seguidor considero confiables. Sirve para elegir psr_drop_ratio.
    float psrReference() const { return _psr_ref; }

    // True cuando el mapa de respuesta deja de ser concluyente, sea porque psr() cae
    // bajo psr_threshold (piso absoluto) o porque cae bajo psr_drop_ratio veces
    // psrReference() (criterio relativo, independiente de la escena).
    //
    // Mientras esta perdido, update() deja intactos la caja, la escala y el filtro: el
    // modelo no aprende el fondo, y la ventana de busqueda queda anclada en la ultima posicion confiable.
    // Si el blanco reaparece cerca de ahi, el seguidor vuelve a engancharse solo. Si el blanco se movio mucho durante la
    // oclusion, hay que reposicionar la ventana desde afuera con shift() o setROI(): esa
    // es la tarea de la capa de estimacion, no del seguidor.
    bool lost() const { return _lost; }

    // --- enganche pan/tilt ----------------------------------------------------------
    // Trasladar la ventana de busqueda, aplicado antes del proximo update(). KCF solo
    // busca en una ventana centrada en la posicion previa, de modo que un giro rapido
    // puede sacar al blanco de ella.
    void shift(float dx, float dy) { _roi.x += dx; _roi.y += dy; }

    // Caja actual, y forma de imponerla (readquisicion desde un detector externo).
    cv::Rect_<float> roi() const { return _roi; }
    void setROI(const cv::Rect_<float> &roi) { _roi = roi; }

    // --- busqueda fuera de la ventana (perfil general, pi/1_percepcion/general.h) ------
    // Probar el filtro con la ventana centrada en c (px de imagen), a la escala actual,
    // sin tocar nada del seguidor (caja, escala, modelo, PSR ni su referencia). Devuelve
    // el PSR del pico y, en p, donde quedaria el centro del blanco.
    float probar(const cv::Mat &image, cv::Point2f c, cv::Point2f &p);

    // Criterio de update() para confiar en un pico: psr >= psr_threshold y, con la
    // referencia (desde el primer cuadro), psr >= psr_drop_ratio * psrReference(). lost() es su negacion.
    bool aceptable(float psr) const;

    // Lado de la ventana de busqueda en px de imagen (padding veces el blanco, redondeado
    // a celdas). Sirve para repartir las ventanas de una busqueda amplia.
    cv::Size2f ventana() const { return cv::Size2f(_scale * _tmpl_sz.width, _scale * _tmpl_sz.height); }

    // --- parametros (fijar antes de init()) -----------------------------------------
    float interp_factor;       // eta de "Actualizar"; menor = mas lento y robusto
    float sigma;               // sigma del kernel gaussiano (sobre la distancia promedio)
    float lambda;              // lambda del costo J(w)
    float padding;             // lado del parche / lado del objeto (el 2,5 del .tex)
    float output_sigma_factor; // ancho de la campana y, relativo al objeto
    int   cell_size;           // lado de la celda FHOG, en pixeles (4)
    int   template_size;       // lado mayor del parche reescalado antes de redondear;
                               // 96 da el parche de 104 x 104 px del .tex
    float scale_step;          // paso multiescala; 1.0f desactiva la estimacion de escala

    // Penalizacion a un cambio de escala; menor que 1 hace que la escala
    // cueste mas cambiarla. Se ajusta junto con scale_step: un cambio de
    // escala solo ocurre si mejora el pico en mas de 1/scale_weight, asi que un paso mas
    // fino necesita una penalizacion mas debil, o la escala se congela del todo.
    float scale_weight;

    // Limites duros al tamano del blanco respecto del que tenia en init(), para que la
    // estimacion de escala no derive hasta colapsar (achicarse a nada o crecer sin fin).
    float min_scale;
    float max_scale;

    float psr_threshold;       // piso absoluto de psr(); bajo esto el blanco cuenta como perdido

    // Criterio relativo: perdido si psr() < ratio * psrReference(). Es el criterio que de
    // verdad detecta oclusiones, porque la escala absoluta del PSR depende de la escena.
    // 0 lo desactiva.
    float psr_drop_ratio;

    // Veto opcional de quien usa el seguidor: update() lo llama con la caja nueva (px de
    // imagen, sin recortar) cuando el PSR ya la aceptó, antes de moverla y de entrenar. Si
    // devuelve false, el cuadro cuenta como perdido y no se toca nada. Vacío, no se usa.
    std::function<bool(const cv::Rect_<float> &)> verificar;

private:
    // Resultado de buscar el blanco en un parche.
    struct Response
    {
        cv::Point2f shift; // desplazamiento del pico respecto del centro, en celdas HOG
        float peak;        // pico de correlacion en bruto
        float psr;         // razon pico a lobulo lateral
    };

    // Numero de cuadros confiables antes de que el criterio relativo entre en vigor. Era 12
    // en el prototipo; con 1 rige desde el primer cuadro tras init(). Recordemos: sin el
    // relativo solo queda el piso absoluto, y el fondo donde estaba el blanco da un PSR de
    // 5 a 10: recien elegido el blanco, una oclusion haria que el KCF siguiera (y aprendiera)
    // el fondo. El primer PSR no es anormalmente alto (medido: ~107 contra ~120 despues).
    static const int kPsrWarmup = 1;
    // Tasa del promedio exponencial de psrReference().
    static constexpr float kPsrRefRate = 0.05f;

    Response detect(const cv::Mat &z) const;
    void train(const cv::Mat &x, float learning_rate);

    // DFT por canal de una matriz de caracteristicas (una fila por canal).
    void spectrum(const cv::Mat &x, std::vector<cv::Mat> &xf) const;

    // Kernel gaussiano entre dos parches dados por su espectro y su norma cuadrada,
    // para todos los desplazamientos ciclicos. Convencion del articulo: el
    // desplazamiento nulo queda en el indice (0,0), sin recentrar.
    cv::Mat kernelCorrelation(const std::vector<cv::Mat> &x1f, double x1_sqnorm,
                              const std::vector<cv::Mat> &x2f, double x2_sqnorm) const;

    cv::Mat createGaussianTarget(int rows, int cols) const;
    cv::Mat getFeatures(const cv::Mat &image, bool initHann, float scale_adjust = 1.0f);
    void createHanningMats();
    void clampROI(const cv::Mat &imagen);
    bool verificarEscalado(float ajuste) const;

    cv::Mat _alphaf;              // alpha^: pesos duales en Fourier
    cv::Mat _yf;                  // y^: la campana gaussiana en Fourier
    cv::Mat _x;                   // x: modelo de apariencia, una fila por canal
    std::vector<cv::Mat> _xf;     // x^: DFT de _x por canal, en cache
    double _x_sqnorm;             // ||x||^2, en cache
    cv::Mat _hann;                // ventana coseno, una fila por canal

    cv::Rect_<float> _roi;        // caja actual del blanco (px de imagen)
    cv::Size _tmpl_sz;            // tamano de la plantilla (px de plantilla)
    cv::Size _cells;   // grilla FHOG, en celdas (24 x 24: los 576 desplazamientos u)
    int _channels;     // canales FHOG (31)
    float _scale;      // pixeles de imagen por pixel de plantilla
    float _init_size;  // sqrt(w*h) del roi inicial, referencia del limite de escala
    float _psr;        // PSR del ultimo update
    float _psr_ref;    // referencia del PSR (promedio exponencial)
    int _psr_ref_n;    // cuantos cuadros confiables lleva la referencia (hasta kPsrWarmup)
    bool _lost;
};
