// publicador.hpp: puente entre el hilo del lazo (pi/main.cpp) y el servidor del dashboard. Es la
// parte en C++ del dashboard; la parte en C esta en dashboard.h/.c (dashboard_sencillo.pdf, seccion
// "El lazo deja el cuadro y sigue" (Publicador::publicar) y "El hilo del dashboard" (Publicador::bucle)).

// Ideas clave:
// El codigo de esta carpeta se recomienda leerlo junto a dashboard_sencillo.pdf, que sigue este
// orden:
//
//   Que es el dashboard                  -> este archivo; pi/main.cpp y config/torreta.service
//   El lazo deja el cuadro y sigue       -> Publicador::publicar(), TripleBuffer (abajo)
//   El hilo del dashboard                -> Publicador::bucle() (publicador.cpp)
//     El video, a su ritmo               ->   seccion "Ritmo del video" de dashboard.h/.c
//     Los paneles y la salud de la Pi    ->   armar_evento(), servidor_json() (publicador.cpp),
//                                             seccion "Salud de la Pi"
//   El servidor: descartar, nunca encolar -> seccion "Servidor" (tramas, encolar(), conexiones,
//                                            servidor_atender())
//   Lo que viaja por la red              -> secciones "HTTP" y "Sockets"; procesar(),
//                                           trama_video_cabecera(), servidor_publicar_cuadro(),
//                                           servidor_publicar_evento()
//   Los datos de un cuadro               -> secciones "Datos de un cuadro" y "Datos desde la
//                                           Torreta" (registrar_torreta)
//   La pagina                            -> pagina.html (embebida por el CMakeLists.txt)
//   Los pedidos de la pagina             -> pedir_*() y servidor_*_pedida() (seccion "Servidor");
//                                           los accesores de abajo (nivelPedido, accionPedida, ...)
//
// Notacion del pdf -> nombre en el codigo (campos de DatosCuadro, dashboard.h):
//   z, sigma               -> z, sigma
//   s_hat, S               -> s_hat, S (covarianza de la innovacion, por filas)
//   NIS, su referencia     -> nis, nis_ref (chi^2 truncada: EKF_NIS_REF_2 = 1,91, _3 = 2,89)
//   umbral de la puerta    -> chi2_puerta (EKF_CHI2_2 = 9,21, _3 = 11,34)
//   phi_k                  -> phi_k
//   s*, (cu, cv)           -> s_obj, centro
//   t_SOF (estimado)       -> t_captura_ms (ms de reloj_pc_ms, el mismo reloj de GET /hora)
//   tiempo del MPC y del QP -> ms_mpc, ms_qp (Mpc.ms, Mpc.ms_qp)
//   N + 1 nodos            -> DC_HORIZONTE
//
// Valores (parametros.ini, [dashboard]): habilitado = true, puerto = 8080, escucha = 0.0.0.0,
// clientes_max = 4, calidad_jpeg = 80, fps_max = 30, hz_paneles = 10.
//
// El hilo del lazo solo llama a publicar, que escribe en un triple buffer: no espera, no
// toma un mutex, no codifica ni toca un socket. Un hilo propio del publicador da vueltas:
// lee el triple buffer, codifica el JPEG una vez (si hay clientes de video y el cuadro tiene
// turno en la grilla de fps_max, ver Ritmo en dashboard.h), publica cada 1/hz_paneles el evento de los
// paneles y atiende al servidor, que es de un solo hilo y vive entero en este hilo.
//
// "Los paneles y la salud de la Pi". Evento SSE:
// {"cuadro":<datos_cuadro_json o null>,"salud":<salud_json>,"servidor":{...}},
// donde "servidor" lleva todos los campos de EstadisticasServidor (cola_kernel_max_bytes es
// null si no esta disponible) mas:
//   - fps_video: cuadros entregados al servidor por segundo, medidos en el publicador;
//   - descartes_publicador: cuadros publicados que no se codificaron porque llego uno mas
//     nuevo (en el triple buffer o mientras esperaban el turno de fps_max);
//   - eventos_perdidos: eventos que no se pudieron armar (no cupieron en el buffer).
#ifndef PUBLICADOR_HPP
#define PUBLICADOR_HPP

#include "dashboard.h"

#include <opencv2/core.hpp>

#include <atomic>
#include <cstring>
#include <string>
#include <thread>
#include <utility>

// ==========================================================================================
// Triple buffer:
// -------------------------------------------------------------
// Triple buffer sin bloqueo, para un escritor y un lector (seccion "El lazo deja el cuadro y
// sigue"). El escritor (el hilo del lazo) nunca espera; el lector (el hilo del dashboard) se
// queda siempre con lo ultimo escrito, y lo intermedio que no alcanzo a leer se pierde.
//
// Protocolo. Tres ranuras: una es del escritor (escr_), otra del lector (lect_) y la tercera
// es la intermedia, cuyo indice vive en medio_ junto con el bit NUEVO.
//   - escribir: llena su ranura y la cambia por la intermedia con un exchange que deja
//     NUEVO en 1; la ranura que recibe pasa a ser la suya.
//   - leer: si NUEVO esta en 0, no hay nada. Si no, cambia su ranura por la intermedia con un
//     exchange que deja NUEVO en 0, y saca el contenido de la ranura recibida.
// Cada ranura tiene un solo dueno en cada momento, asi que nadie lee una ranura a medio
// escribir. Los exchange son acq_rel: lo escrito en una ranura antes de entregarla es visible
// para quien la recibe. Solo el lector borra NUEVO, asi que una escritura nunca se pierde
// para el lector sin que llegue otra mas nueva.
template <class T> class TripleBuffer {
public:
    TripleBuffer() : medio_(1), escr_(0), lect_(2) {}
    TripleBuffer(const TripleBuffer &) = delete;
    TripleBuffer &operator=(const TripleBuffer &) = delete;

    // Solo desde el hilo escritor. Nunca espera.
    void escribir(const T &v)
    {
        ranura_[escr_] = v;
        escr_ = medio_.exchange(escr_ | NUEVO, std::memory_order_acq_rel) & INDICE;
    }

    // Solo desde el hilo lector. true si hay algo nuevo desde la ultima lectura; entonces lo
    // mueve a v (la ranura queda vacia, y lo que v tenia antes se suelta en este hilo).
    bool leer(T &v)
    {
        if (!(medio_.load(std::memory_order_relaxed) & NUEVO)) return false;
        lect_ = medio_.exchange(lect_, std::memory_order_acq_rel) & INDICE;
        v = std::move(ranura_[lect_]);
        return true;
    }

private:
    static const unsigned INDICE = 3u, NUEVO = 4u;
    static_assert(ATOMIC_INT_LOCK_FREE == 2, "std::atomic<unsigned> debe ser sin bloqueo");

    T ranura_[3];
    std::atomic<unsigned> medio_;  // indice de la intermedia | NUEVO
    unsigned escr_, lect_;         // de uso exclusivo del escritor y del lector
};
// ==========================================================================================
// Publicador:
// -------------------------------------------------------------
// Lo que el lazo deja en el triple buffer en cada cuadro:
struct Publicacion {
    cv::Mat img;
    DatosCuadro d;
    long long n;  // numero de publicacion, lo pone publicar (cuenta los descartes)
};
// -------------------------------------------------------------
// Clase que usa main.cpp: publicar (hilo del lazo) y los pedidos de la pagina (cualquier hilo).
class Publicador {
public:
    // -------------------------------------------------------------
    // Ciclo de vida:
    Publicador(const ParamsDashboard &p, const std::string &pagina);
    ~Publicador();  // detiene y une el hilo, y destruye el servidor (haya o no iniciado)
    Publicador(const Publicador &) = delete;
    Publicador &operator=(const Publicador &) = delete;

    // Crea el servidor y lanza el hilo. false si servidor_crear fallo (p. ej. puerto ocupado).
    bool iniciar();

    // -------------------------------------------------------------
    // "El lazo deja el cuadro y sigue". Hilo del lazo: solo TripleBuffer::escribir. La imagen
    // se toma por referencia (cabecera de cv::Mat, sin clone). Precondicion: la fuente entrega
    // un cv::Mat nuevo por cuadro y no vuelve a escribir en uno ya publicado, porque el hilo
    // del publicador puede estar codificandolo.
    void publicar(const cv::Mat &img, const DatosCuadro &d);

    // -------------------------------------------------------------
    // "Los pedidos de la pagina": el hilo del publicador los deja en atomicos y el lazo los lee
    // (y consume) al comienzo de su vuelta. Gana el ultimo pedido de cada tipo.
    //
    // Ultimo nivel pedido desde el navegador (POST /nivel), si hubo uno desde la consulta
    // anterior. Se puede llamar desde cualquier hilo.
    bool nivelPedido(int &nivel);
    // Nivel vigente y candado (bloqueado rechaza POST /nivel con 409; los demas POST siguen
    // valiendo, para que la parada y el reinicio funcionen en el nivel 4). El hilo del
    // publicador lo pasa al servidor en su proxima vuelta. Se puede llamar desde cualquier hilo.
    void fijarNivel(int nivel, bool bloqueado);
    // JSON de GET /sistema ("Lo que viaja por la red"). Se llama antes de iniciar (no se cambia
    // despues).
    void fijarSistema(const std::string &json) { sistema_ = json; }
    // Ultima accion pedida por la pagina (AccionServidor), si hubo; la consume. Cualquier hilo.
    int accionPedida() { return accion_.exchange(ACCION_NINGUNA); }
    // Pide una accion desde el propio lazo (la toma accionPedida en el cuadro siguiente).
    void pedirAccion(int a) { accion_.store(a); }
    // Ultimo recuadro pedido por la pagina (POST /seleccion), si hubo; lo consume. Los cuatro
    // valores (de 16 bits) van en un solo atomico para no leer un recuadro a medias.
    bool seleccionPedida(int r[4])
    {
        const uint64_t v = seleccion_.exchange(0);
        if (!v) return false;
        for (int i = 0; i < 4; i++) r[i] = (int)((v >> (16 * (3 - i))) & 0xFFFF);
        return true;
    }
    // Ultimo comando para la ESP32 pedido por la pagina (POST /comando, COMANDO_*); lo consume.
    int comandoPedido() { return comando_.exchange(COMANDO_NINGUNO); }

private:
    // -------------------------------------------------------------
    // Hilo del publicador (publicador.cpp):
    void bucle();
    // -------------------------------------------------------------
    // Variables:
    ParamsDashboard p_;
    std::string pagina_;
    Servidor *s_ = nullptr;
    TripleBuffer<Publicacion> buf_;
    long long n_publicados_ = 0;           // solo del hilo del lazo
    std::thread hilo_;
    std::atomic<bool> correr_{false};
    std::atomic<int> nivel_pedido_{-1};    // -1: no hay pedido
    std::atomic<int> nivel_fijado_{0};     // 2*nivel + bloqueado
    std::atomic<int> accion_{ACCION_NINGUNA};
    std::atomic<uint64_t> seleccion_{0}; // 0: no hay pedido (ancho y alto nunca son 0)
    std::atomic<int> comando_{COMANDO_NINGUNO};
    std::string sistema_;
};

#endif /* PUBLICADOR_HPP */
