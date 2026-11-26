// Capa de percepcion de la torreta: toma un cuadro de la camara y lo convierte en una
// medicion del pixel donde esta el blanco, que es lo que necesita el filtro de Kalman.
//
// El codigo de esta carpeta se recomienda leerlo junto a percepcion_sencillo.pdf, que sigue
// este orden (los dos seguidores, el spot tracker y el KCF, estan en src/seguidores, con su
// propio pdf):
//
//   Que hace la percepcion                    -> Perfil (al final de este archivo)
//   Lo que comparten los tres perfiles
//     La escena se corre cuando la torreta gira -> MovimientoPropio, desplazamientoEscena()
//     La pista del Kalman                     -> Pista
//     La medicion y cuanto creerle            -> Medicion, cajaEnBorde()
//     Cuando el Kalman no esta de acuerdo     -> Motivo, Perfil::reenganchar()
//   El puntero laser                          -> perfil_laser.hpp/.cpp
//   El avion rojo
//     El mapa de rojo                         -> adquisidor_rojo: mapaRojo()
//     Encontrar el avion: el detector de rojo -> adquisidor_rojo: detectarRojo()
//     Se mueve? La varianza temporal          -> adquisidor_varianza.hpp/.cpp
//     Dos ritmos: el adquisidor y el KCF      -> historial.hpp; perfil_objeto.cpp (hilo del
//                                                adquisidor y comunicacion entre hilos)
//     Seguir con el KCF                       -> perfil_objeto.cpp: avanzar(), procesar()
//     Buscar: primero cerca, despues...       -> perfil_objeto.cpp: pedirAdquisicion()
//     Verificar                               -> perfil_objeto.cpp: pedirVerificacion(),
//                                                atender(), manejar()
//     Los estados del perfil                  -> perfil_objeto.hpp (Estado)
//   Un recuadro elegido por el usuario        -> perfil_general.hpp/.cpp
//   La barrida global con retador             -> retador.h/.c, dibujarRetadores()
//
// Que perfil se usa lo decide config/torreta.ini ([general] perfil) y lo arma src/vivo/cadena.cpp.
//
// Notacion (simbolo del pdf -> nombre en el codigo):
//
//   z, sigma           Medicion::z, Medicion::sigma   la medicion y su desviacion (R = sigma^2 I)
//   s^, radio          Pista::s, Pista::radio          la prediccion del Kalman y su radio
//   Ts, qd, theta_t    MovimientoPropio::Ts, qd, theta_t
//   Ts L_eff qd        desplazamientoEscena()          cuanto se corre la escena (el G qd del Kalman)
//   adquisidor         "red" en algunos nombres        el detector lento del perfil objeto. Los
//                                                      nombres ms_red, pedidos_red, etc. vienen
//                                                      de cuando era una red neuronal (YOLO,
//                                                      retirada en la fase 2); hoy es el
//                                                      detector de rojo.

#pragma once

#include "model.h"
#include "retador.h"

#include <opencv2/core.hpp>
#include <cstdint>
#include <vector>

// =====================================================================================
// La escena se corre cuando la torreta gira

// Movimiento de la torreta en el intervalo entre el cuadro anterior y este.
struct MovimientoPropio
{
    double qd[2] = {0.0, 0.0}; // velocidad media de pan/tilt en el intervalo (rad/s)
    double theta_t = 0.0;      // tilt al empezar el intervalo (rad)
    double Ts = 0.0;           // duracion (s); 0 = sin movimiento conocido
};

// Cuanto se corre en la imagen un punto fijo de la escena que estaba en `pixel`: es el
// termino G qd del Kalman, con G = Ts L_eff evaluado en ese pixel.
cv::Point2f desplazamientoEscena(const Intrinsecos &cam, cv::Point2f pixel, const MovimientoPropio &m);

// Un cuadro de video junto con la informacion que lo acompana.
struct Cuadro
{
    cv::Mat img;            // BGR (o gris), 8 bits. No se modifica despues de entregarlo:
                            // el hilo del adquisidor lo lee desde el historial.
    int64_t indice = 0;     // numero correlativo del cuadro, sin saltos
    MovimientoPropio mov;   // movimiento de la torreta desde el cuadro anterior hasta este
};

// =====================================================================================
// La pista del Kalman

// Lo que sabe el Kalman del blanco en este cuadro (su prediccion a un paso). Sirve para
// buscar primero donde tiene sentido y para elegir entre candidatos; nunca se entrega como
// medicion.
struct Pista
{
    bool valida = false;    // false si el Kalman todavia no arranco
    cv::Point2f s;          // pixel predicho
    float radio = 0.0f;     // radio de busqueda (px): k_sigma_pista sigmas, con un piso
};

// =====================================================================================
// La medicion y cuanto creerle

// Lo que la percepcion le entrega al Kalman en cada cuadro.
struct Medicion
{
    bool valida = false;         // false si en este cuadro no se detecto el blanco
    cv::Point2f z;               // pixel medido
    float sigma = 0.0f;          // desviacion de la medicion (px): R = sigma^2 I. Crece cuando
                                 //   el seguidor duda, con tope sigma_max_factor veces la base
    float confianza = 0.0f;      // 0..1, solo informativa
    bool nuevo_enganche = false; // primera medicion de un enganche nuevo: si el Kalman
                                 //   no la puede explicar, se reinicia sobre ella
    cv::Rect2f caja;             // para dibujar
};

// true si la caja esta a menos de margen px de algun borde de una imagen de ancho x alto: el
// blanco esta entrando o saliendo del cuadro y el centro de la caja no es el suyo.
bool cajaEnBorde(const cv::Rect2f &caja, int ancho, int alto, float margen);

// =====================================================================================
// Cuando el Kalman no esta de acuerdo

// Razon por la que se pide reenganchar.
enum class Motivo
{
    RECHAZO_KALMAN, // el Kalman rechazo varias mediciones seguidas ([lazo] max_rechazos)
    MANUAL          // lo pidio el usuario
};

// =====================================================================================
// Que hace la percepcion: la interfaz comun de los perfiles

// Estadisticas de funcionamiento de un perfil, para el informe final.
struct Contadores
{
    int enganches = 0;           // adquisiciones que terminaron en seguimiento
    int perdidas = 0;            // perdidas detectadas por el propio perfil
    int reenganches_kalman = 0;  // pedidos por el Kalman
    int pedidos_red = 0;         // trabajos enviados al hilo del adquisidor
    int verificaciones = 0;      // verificaciones del adquisidor que llegaron a evaluarse
    int verif_fallidas = 0;      // verificaciones en las que el adquisidor no confirmo al KCF
    int re_siembras = 0;         // el KCF se corrigio con la caja del adquisidor
    int barridas = 0;            // busquedas globales de la barrida con retador
    int cambios_barrida = 0;     // cambios de blanco por un retador confirmado
    std::vector<double> ms_red;          // tiempo del adquisidor por pedido
    std::vector<double> ms_puesta_al_dia; // tiempo de poner al dia un seguidor nuevo
};

// Interfaz comun de los perfiles. Es una clase abstracta: solo dice que funciones debe
// tener un perfil (todas las "= 0"), y cada perfil concreto (PerfilLaser, PerfilObjeto,
// PerfilGeneral) las implementa a su manera. Gracias a esto, el resto del programa puede
// usar cualquier perfil sin saber cual es.
class Perfil
{
public:
    virtual ~Perfil() {}

    // Procesa el cuadro c con la pista del Kalman para ese cuadro.
    virtual Medicion procesar(const Cuadro &c, const Pista &p) = 0;

    // Criterio externo: soltar el blanco actual y volver a adquirir. La proxima llamada a
    // procesar() ya trae la pista del Kalman para acotar la busqueda.
    virtual void reenganchar(Motivo m) = 0;

    virtual const char *estado() const = 0;        // texto con el estado actual, para mostrar
    virtual bool enganchado() const = 0;           // true si esta siguiendo un blanco
    virtual void dibujar(cv::Mat &img) const = 0;  // dibuja sobre img lo que esta haciendo
    virtual Contadores contadores() const = 0;
};

// =====================================================================================
// La barrida global con retador (la logica esta en retador.h)

// Dibuja los retadores de la barrida global: un circulo magenta con sus confirmaciones.
void dibujarRetadores(cv::Mat &img, const Retadores &rs);
