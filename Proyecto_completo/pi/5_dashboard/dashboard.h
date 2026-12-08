// dashboard.h: todo lo del dashboard que esta en C (lo que es C++ esta en publicador.hpp).

// Ideas clave: una seccion por tema, en el orden en que se apoyan unas en otras (el mismo orden que
// dashboard.c). Se lee junto a dashboard_sencillo.pdf. Secciones: configuracion, reloj del
// computador, sockets, HTTP, ritmo del video, salud de la Pi, servidor, datos de un cuadro y datos
// desde la Torreta.
#ifndef DASHBOARD_H
#define DASHBOARD_H

#include <stddef.h>
#include <stdint.h>

#include "torreta.h"

#ifdef __cplusplus
extern "C" {
#endif

// ==========================================================================================
// Configuracion del dashboard (antes params.h):
// Lo que el dashboard (el servidor y publicador.hpp) necesita de la configuracion: [dashboard] de
// parametros.ini y la lista de claves que POST /ajustes puede escribir. Es lo unico que queda del
// params.h del proyecto control; lo llena pi/main.cpp.
// -------------------------------------------------------------
typedef enum { VIDEO_MJPEG = 0, VIDEO_H264 } FormatoVideo; // H264 reservado, sin implementar
typedef struct {
    int habilitado;       // levantar el servidor
    int puerto;
    char escucha[32];     // direccion de escucha; 127.0.0.1 = solo la maquina local
    int clientes_max;     // pestanas simultaneas (el sobrante recibe 503)
    FormatoVideo formato;
    int calidad_jpeg;     // 1..100
    double fps_max;       // tope de cuadros de video por segundo
    double hz_paneles;    // frecuencia de los paneles de datos (Hz)
    char ajustes[256];    // archivo que escribe POST /ajustes (config/ajustes.ini)
} ParamsDashboard;
// -------------------------------------------------------------
// Claves "seccion.clave" que la pagina puede guardar en ajustes.ini; termina en NULL.
extern const char *const PARAMS_CLAVES_AJUSTE[];
// ==========================================================================================
// Reloj del computador (antes reloj_pc.h):
// hal_sencillo.pdf, seccion "Dos relojes que no se mezclan", parrafo "Que reloj es t, hoy".
// Reloj monotonico del computador donde corre el codigo (PC o Pi), en milisegundos con
// decimales. Sirve para medir tiempos de computo y, mientras no haya SensorTimestamp, es el
// reloj t de la Pi (marca la llegada de los cuadros y de la telemetria).
// -------------------------------------------------------------
double reloj_pc_ms(void);
// ==========================================================================================
// Sockets (antes red.h):
// dashboard_sencillo.pdf, seccion "Lo que viaja por la red", parrafo "Un mismo programa en el
// PC y en la Pi" (y, en "El servidor: descartar, nunca encolar", los parrafos "Colas cortas
// tambien en el sistema" y "Sin esperas").
// Capa minima de sockets TCP portable (Winsock2 en Windows, POSIX en Linux) para el servidor
// del dashboard. Todo es no bloqueante salvo el connect de red_conectar, que existe solo para
// las pruebas. Nada aqui se llama desde el hilo del lazo.
// -------------------------------------------------------------
// En Windows un SOCKET es UINT_PTR; se guarda en un entero con signo y INVALID_SOCKET se
// convierte a SOCK_NULO en la frontera.
typedef intptr_t Sock;
#define SOCK_NULO ((Sock)-1)
// -------------------------------------------------------------
// Windows: WSAStartup y timeBeginPeriod(1) (temporizador a 1 ms); 1 = bien. Cada llamada
// exitosa se empareja con un red_terminar.
int  red_iniciar(void);
void red_terminar(void);
// -------------------------------------------------------------
// Escucha no bloqueante. Linux: SO_REUSEADDR; Windows: SO_EXCLUSIVEADDRUSE (con SO_REUSEADDR,
// Winsock permitiria dos escuchas en el mismo puerto). SOCK_NULO si falla (p. ej. puerto ocupado).
Sock red_escuchar(const char *ip, int puerto);
// No bloqueante; SOCK_NULO si no hay nadie. El socket aceptado queda no bloqueante y con
// TCP_NODELAY (sin Nagle, que con el ACK retardado atrasaria ~40 ms los envios chicos).
Sock red_aceptar(Sock escucha);
// Solo para pruebas (tests/test_red.c, test_servidor.c, test_publicador.cpp; el programa no la
// usa): el connect bloquea; el socket devuelto queda no bloqueante.
Sock red_conectar(const char *ip, int puerto);
// >0 enviados, 0 = bloquearia (tambien sin memoria de red transitoria: ENOBUFS, ENOMEM,
// WSAENOBUFS), -1 = cerrado/error. Nunca levanta SIGPIPE.
long red_enviar(Sock s, const void *d, size_t n);
long red_recibir(Sock s, void *d, size_t n);         // >0 leidos, 0 = no hay, -1 = cerrado/error
void red_fijar_sndbuf(Sock s, int bytes);
// Bytes en la cola de envio del kernel que el otro extremo aun no confirma (SIOCOUTQ en Linux:
// incluye los ya transmitidos sin ACK, no solo los no enviados). -1 si no esta disponible
// (Windows).
long red_cola_envio(Sock s);
// -------------------------------------------------------------
// Espera con poll / WSAPoll a lo mas espera_ms (0 = no esperar, <0 = sin plazo). Contrato:
//   - devuelve cuantos sockets tienen algo que informar, 0 si vencio el plazo o si una senal
//     interrumpio la espera (EINTR: vuelve antes, sin nada listo), -1 si poll fallo;
//   - puede_leer: hay datos o el otro extremo cerro (POLLIN o POLLHUP). Al leer salen primero
//     los datos pendientes y despues -1, asi que el llamador lee antes de soltar al cliente;
//   - puede_escribir: cabe algo en la cola de envio (POLLOUT);
//   - error: el socket fallo (POLLERR o POLLNVAL); leer o escribir devolvera -1.
// A lo mas RED_ESPERA_MAX sockets por llamada.
#define RED_ESPERA_MAX 64
typedef struct { Sock s; int leer, escribir; int puede_leer, puede_escribir, error; } SockEspera;
int  red_esperar(SockEspera *v, int n, int espera_ms);
void red_cerrar(Sock s);
// ==========================================================================================
// HTTP (antes http.h):
// dashboard_sencillo.pdf, seccion "Lo que viaja por la red".
// HTTP/1.1 minimo para el dashboard: se analiza solo la linea de peticion y Content-Length;
// el resto de las cabeceras se ignora.
// -------------------------------------------------------------
typedef enum { HTTP_INCOMPLETA = 0, HTTP_LISTA = 1, HTTP_MAL = -1 } ResultadoHttp;
// -------------------------------------------------------------
// largo_cabecera: bytes hasta el final de "\r\n\r\n" inclusive (el cuerpo empieza ahi).
typedef struct { char metodo[8], ruta[64]; size_t largo_cabecera, largo_cuerpo; } Peticion;
// -------------------------------------------------------------
// HTTP_LISTA significa cabecera completa; el cuerpo (largo_cuerpo bytes) puede faltar aun.
ResultadoHttp http_analizar(const char *buf, size_t n, Peticion *p);
// -------------------------------------------------------------
// Cabecera de respuesta en dst. largo_cuerpo < 0 = stream sin largo (Connection: close).
// Devuelve el largo escrito, o -1 si no cabe.
int http_cabecera(char *dst, size_t cap, int codigo, const char *tipo, long largo_cuerpo);
// ==========================================================================================
// Ritmo del video (antes ritmo.h):
// dashboard_sencillo.pdf, seccion "El hilo del dashboard", subseccion "El video, a su ritmo".
// Turno de envio del video a fps_max (publicador del dashboard). El plazo se ancla a una
// grilla de periodo 1/fps_max y no al instante del ultimo envio: anclarlo al envio sumaria a
// cada cuadro el atraso del anterior, y con una fuente de 30 fps con jitter y fps_max = 30
// los cuadros esperarian (o se descartarian) sin necesidad.
//
// Tras un envio en t, la grilla avanza un periodo, pero nunca queda mas de un periodo atras
// de t: t_ultimo = max(t_ultimo + periodo, t - periodo). Asi la rafaga es de a lo mas dos
// cuadros (uno atrasado y el de su turno) y la tasa media no pasa de fps_max.
// -------------------------------------------------------------
typedef struct {
    double periodo_ms;
    double t_ultimo;  // ultimo punto de la grilla usado (ms, reloj_pc_ms)
} Ritmo;
// -------------------------------------------------------------
void ritmo_iniciar(Ritmo *r, double periodo_ms);  // el primer cuadro sale cuando llegue
// Instante desde el que el proximo cuadro tiene turno.
double ritmo_turno(const Ritmo *r);
// Registra un envio en t (t >= ritmo_turno(r)).
void ritmo_enviado(Ritmo *r, double t);
// ==========================================================================================
// Salud de la Pi (antes salud.h):
// dashboard_sencillo.pdf, seccion "El hilo del dashboard", subseccion "Los paneles y la salud
// de la Pi" (se muestra en el panel Equipo, seccion "La pagina", subseccion "Los paneles").
// Salud del equipo para el panel del dashboard: CPU por nucleo, memoria, temperatura y
// estado de throttling. Se lee desde el hilo del dashboard, nunca desde el del lazo.
// -------------------------------------------------------------
#define SALUD_NUCLEOS_MAX 16
// -------------------------------------------------------------
typedef struct {
    int n_nucleos;
    double cpu[SALUD_NUCLEOS_MAX];  // % de uso por nucleo (en Windows, el total en cpu[0])
    double mem_usada_mb, mem_total_mb, temp_c;
    // Mascara de get_throttled, leida de /sys/devices/platform/soc/soc:firmware/get_throttled
    // (hexadecimal). Esa ruta queda por confirmar en la Pi. No se lanzan procesos (vcgencmd).
    int throttled;
} Salud;           // temp_c = NaN y throttled = -1 si no esta disponible
// -------------------------------------------------------------
typedef struct {
    unsigned long long previo[SALUD_NUCLEOS_MAX][2];  // {total, ocioso} de la lectura anterior
    int hay_previo;
} MedidorSalud;
// -------------------------------------------------------------
void salud_iniciar(MedidorSalud *m);
// La CPU (%) es la del intervalo desde la lectura anterior; la primera lectura da el promedio
// desde el arranque del sistema.
// Solo lee archivos de /proc y /sys (o llama a la API de Windows): nada bloqueante.
void salud_leer(MedidorSalud *m, Salud *s);
// JSON en una linea; NaN y no disponible (throttled < 0) salen como null. Devuelve el largo,
// o -1 si no cabe en cap.
int salud_json(const Salud *s, char *dst, size_t cap);
// ==========================================================================================
// Servidor (antes servidor.h):
// dashboard_sencillo.pdf, seccion "El servidor: descartar, nunca encolar"; las rutas, en
// "Lo que viaja por la red" y "Los pedidos de la pagina".
// Servidor HTTP del dashboard (docs/dashboard_diseno.md sec. 7.1-7.2): pagina, video, eventos
// SSE, hora, sistema y pedidos de la pagina. Un solo hilo y sin locks: publicar y atender se
// llaman siempre desde el mismo hilo, que no es el del lazo.
//
// Politica central: descartar, nunca encolar. Cada cliente de video o de eventos tiene a lo mas
// una trama "en curso" y una "siguiente". Una trama nueva reemplaza a la que este sin empezar
// (la en curso si aun no salio ningun byte, si no la siguiente) y esa cuenta como descartada;
// una trama a medio enviar nunca se interrumpe. Asi lo pendiente por cliente es a lo mas el
// resto de un cuadro a medio enviar mas un cuadro entero.
//
// clientes_max limita cada tipo de stream por separado (video y eventos): una pestana abre uno
// de cada uno. El que sobra recibe 503.
//
// Rutas: GET / (la pagina), GET /video (stream de tramas TRT1), GET /eventos (SSE), GET /hora,
// POST /nivel (cuerpo: un digito), GET /sistema (JSON fijado por el lazo), POST /ajustes y
// POST /reiniciar (ver servidor_accion_pedida), POST /seleccion y POST /comando. Todas las
// respuestas van con Connection: close.
// -------------------------------------------------------------
typedef struct Servidor Servidor;
// -------------------------------------------------------------
typedef struct {
    int clientes_video, clientes_eventos;  // streams abiertos ahora
    long cuadros_enviados;     // cuadros entregados completos al kernel (suma de clientes)
    long cuadros_descartados;  // cuadros reemplazados sin empezar
    long eventos_descartados;
    long cola_max_bytes;       // maximo, por cliente, de lo que guarda el servidor: lo que falta
                               // de la trama en curso mas la siguiente
    long cola_kernel_max_bytes; // maximo, por cliente, de red_cola_envio; -1 si no esta
                                // disponible (Windows)
} EstadisticasServidor;
// -------------------------------------------------------------
// El servidor: descartar, nunca encolar:
// Escucha en p->escucha:p->puerto. NULL, con un mensaje en stderr, si los parametros son
// invalidos (puerto fuera de 1..65535, clientes_max fuera de 1..SERVIDOR_CLIENTES_TOPE, formato
// H.264) o si no pudo escuchar (p. ej. puerto ocupado). La pagina se copia.
#define SERVIDOR_CLIENTES_TOPE 24
Servidor *servidor_crear(const ParamsDashboard *p, const uint8_t *pagina, size_t n_pagina);
void servidor_destruir(Servidor *s);
// -------------------------------------------------------------
// "Sin esperas". Una vuelta: espera hasta espera_ms a que algun socket este listo, acepta, lee
// peticiones y envia lo que quepa sin bloquear. Devuelve 1 si hubo progreso (leyo, envio,
// acepto o cerro algo) y 0 si no: un socket listo sin progreso (p. ej. accept fallando) da 0,
// para que el llamador no gire.
int servidor_atender(Servidor *s, int espera_ms);
// Contadores para el evento de los paneles (panel Latencia de la pagina).
void servidor_estadisticas(const Servidor *s, EstadisticasServidor *e);
// -------------------------------------------------------------
// Lo que viaja por la red:
// Cabecera de cada trama de /video: "TRT1", n_meta (u32 LE), n_jpeg (u32 LE). Devuelve 12.
size_t trama_video_cabecera(uint8_t dst[12], uint32_t n_meta, uint32_t n_jpeg);
// -------------------------------------------------------------
// Parrafo "El video y sus datos, juntos". Copia meta y jpeg una vez, compartidos por todos los
// clientes de video. Reemplaza el cuadro "siguiente" de cada uno (lo cuenta como descartado si
// habia uno sin empezar); nunca interrumpe un cuadro a medio enviar. No toca los sockets: el
// envio ocurre en servidor_atender.
void servidor_publicar_cuadro(Servidor *s, const char *meta, uint32_t n_meta, const uint8_t *jpeg,
                              uint32_t n_jpeg);
// Parrafo "Los paneles, aparte". Misma politica, para SSE: envia "data: <json>\n\n". Los saltos
// de linea del JSON (que lo cortarian en dos eventos) se reemplazan por espacios.
void servidor_publicar_evento(Servidor *s, const char *json, size_t n);
// -------------------------------------------------------------
// JSON que devuelve GET /sistema (se copia; lo arma el lazo al arrancar).
void servidor_fijar_sistema(Servidor *s, const char *json, size_t n);
// -------------------------------------------------------------
// Los pedidos de la pagina:
// Nivel vigente (lo informan las respuestas de /nivel). bloqueado = 1 rechaza POST /nivel con
// 409; los demas POST no miran el candado (la parada y los reinicios tienen que valer en el
// nivel 4).
void servidor_fijar_nivel(Servidor *s, int nivel, int bloqueado);
// 1 si hay un pedido de nivel nuevo (lo consume y lo deja en *nivel). Gana el ultimo pedido.
int servidor_nivel_pedido(Servidor *s, int *nivel);
// -------------------------------------------------------------
// POST /ajustes: lineas seccion.clave=valor, con la clave en PARAMS_CLAVES_AJUSTE y el valor de
// [A-Za-z0-9 _.,+-]. Si todas son validas se escriben a ParamsDashboard.ajustes (temporal +
// rename) y se pide reiniciar el programa. Rangos y opciones los valida la carga al arrancar.
// -------------------------------------------------------------
// Acciones que pide la pagina. Nunca se aplican en caliente: el lazo termina el proceso con el
// codigo de salida correspondiente y systemd lo relanza (config/torreta.service).
// ACCION_NIVEL4 (cuerpo "nivel4") pide reiniciar en el nivel 4 una sola vez: el lazo la acepta
// solo si el chequeo de la ESP32 esta en verde.
// ACCION_APAGAR_PI (cuerpo "apagar") apaga la Pi de forma ordenada (codigo de salida 6).
typedef enum {
    ACCION_NINGUNA = 0, ACCION_REINICIAR_PROGRAMA = 3, ACCION_REINICIAR_PI = 4, ACCION_NIVEL4 = 5,
    ACCION_APAGAR_PI = 6
} AccionServidor;
// La ultima accion pedida (POST /ajustes, POST /reiniciar con cuerpo "programa", "pi",
// "nivel4" o "apagar"); la consume.
AccionServidor servidor_accion_pedida(Servidor *s);
// -------------------------------------------------------------
// POST /seleccion, cuerpo "x y ancho alto" (enteros, px del cuadro, 0..65535): recuadro para el
// perfil general. Devuelve 1 (y lo escribe en r) si hubo un pedido desde la ultima consulta.
int servidor_seleccion_pedida(Servidor *s, int r[4]);
// -------------------------------------------------------------
// POST /comando, cuerpo "parar", "reiniciar", "olvidar" o "cero": orden para la ESP32. Hoy el lazo
// atiende "parar" (deja de enviar planes) y "cero" (trama PROTOCOLO_CERO: con los motores apagados y
// la torreta a mano cerca de (0, 0), la ESP32 fija la vuelta del motor de los dos ejes). Devuelve el
// pedido (COMANDO_*) y lo consume; COMANDO_NINGUNO si no hay.
enum { COMANDO_NINGUNO = 0, COMANDO_PARAR, COMANDO_REINICIAR, COMANDO_OLVIDAR_POSE, COMANDO_CERO };
int servidor_comando_pedido(Servidor *s);
// ==========================================================================================
// Datos de un cuadro (antes datos_cuadro.h):
// dashboard_sencillo.pdf, seccion "Los datos de un cuadro".
// Datos de un cuadro del modo vivo para el dashboard. El hilo del lazo llena un DatosCuadro
// (src/vivo/correr_vivo.cpp y cadena.cpp) y lo publica; el hilo del dashboard lo serializa con
// datos_cuadro_json y lo envia como meta de cada trama de /video (capas sobre el video) y en el
// evento SSE de los paneles. Los campos de cada bloque solo valen desde el nivel indicado.
// Notacion pdf -> campo: ver la tabla de publicador.hpp.
//
// Viajan pero la pagina no los muestra (pagina.html no los lee): hay_z, ekf_activo, phi_k,
// fallos_ekf, ms_qp y ms_ctl (n_horizonte solo acota el arreglo horizonte).
// -------------------------------------------------------------
#define DC_HORIZONTE 11  // MPC_HORIZONTE + 1 (N = 10, pi/3_control/mpc.h)
// -------------------------------------------------------------
typedef struct {
    long long k;
    double t_captura_ms;  // t_SOF estimado (llegada - vivo.latencia_nominal), ms de reloj_pc_ms
    int nivel, bloqueado;
    char fuente[12], perfil[8], estado_perfil[24];
    // percepcion (nivel >= 1)
    int hay_z;
    double z[2], sigma, confianza, ventana[4];  // ventana: x, y, ancho, alto (px); confianza 0..1
    // estimacion (nivel >= 2)
    int ekf_activo, aceptada, dim_nis;
    double s_hat[2], S[4], nis, nis_ref;
    double chi2_puerta;  // umbral chi^2 de la puerta (EKF_CHI2_2); nis_ref es otra cosa
    double phi_k;        // factor de la Q adaptativa
    int fallos_ekf;      // cuadros seguidos sin corregir (EKFPieza.fallos)
    // supervisor del EKF (pi/2_estimacion/seguimiento.h): modo ("sin_blanco", "siguiendo",
    // "prediciendo" o "volviendo"); fuera de "siguiendo", la ultima direccion con certeza en la
    // imagen (px, con la pose del instante de captura; NaN si queda detras de la camara) y los s
    // desde esa certeza. NaN en "siguiendo" o sin certeza.
    char modo_seg[12];
    double s_cert[2], edad_cert;
    // control (nivel >= 3): lo de Mpc tras mpc_resolver. estado_qp = lo que devolvio (0 ok,
    // MPC_SIN_BLANCO = -2 frenando sin blanco, otro: fallo del QP); recuperando = Mpc.recuperando
    int estado_qp, qp_iter, n_horizonte, recuperando;
    double ms_mpc, ms_qp;  // Mpc.ms y Mpc.ms_qp
    // latencia del plan (nivel >= 3): del t_estado con que se calculo hasta que llega a la ESP32,
    // en ms. Su p99 es la L que va en mpc.latencia (docs/LATENCIA_VARIABLE.md 9.3)
    double ms_plan;
    // horizonte = s* + mpc_horizonte_rumbo (px)
    double horizonte[DC_HORIZONTE][2], s_obj[2], centro[2];  // centro = (cu, cv)
    // comunicacion (nivel 4; en sombra solo bytes_plan)
    int bytes_plan, banderas_esp32;  // banderas: las del ultimo Estado (FLAG_* y ESTADO_*, protocolo.h)
    // ESP32 en los niveles 0 a 3: telemetria reciente (< 0,5 s) y pose medida (rad); sus banderas
    // de salud van en banderas_esp32
    int esp_ok;
    double esp_q[2];
    double esp_qd[2];     // velocidad comandada por la ESP32 (rad/s), para las flechas de la pagina
    // costos del hilo del lazo
    double ms_percepcion, ms_ctl, us_publicar;
} DatosCuadro;
// -------------------------------------------------------------
// Todo en NaN (reales) o 0 (enteros), cadenas vacias.
void datos_cuadro_vaciar(DatosCuadro *d);
// -------------------------------------------------------------
// JSON en una linea, con los nombres de los campos como claves; NaN e Inf salen como null y
// el horizonte lleva solo n_horizonte pares. Devuelve el largo, o -1 si no cabe en cap
// (incluido el terminador).
int datos_cuadro_json(const DatosCuadro *d, char *dst, size_t cap);
// ==========================================================================================
// Datos desde la Torreta (antes registrar.h):
// Version reducida de Cadena::registrar (proyecto control, src/vivo/cadena.cpp): llena en un
// DatosCuadro lo que el dashboard muestra del EKF, del MPC y de la ESP32, leyendolo de la Torreta
// (pi/4_torreta/torreta.h) despues de torreta_cuadro.
//
// Uso, por cada cuadro:
//     DatosCuadro d;
//     datos_cuadro_vaciar(&d);
//     d.k = ...; d.t_captura_ms = ...; d.nivel = nivel; ...   // lo general, como antes
//     ... percepcion: z, sigma, confianza, ventana, perfil ...  // como antes (Cadena::percibir)
//     int estado = torreta_cuadro(&t, t_captura, z, sigma, trama, &largo);
//     registrar_torreta(&t, nivel, estado, largo, uart_ahora(), &d);
//     pub.publicar(img, d);
//
// Que llena, segun el nivel (como el original):
//   siempre    s_obj y centro (= (cu, cv)); esp_ok, esp_q, esp_qd y banderas_esp32 del ultimo reporte
//   nivel >= 2 EKF: ekf_activo, hay_z, aceptada, nis, dim_nis, nis_ref, chi2_puerta, s_hat y S (la
//              puerta en la imagen con la pose del instante de captura), phi_k y fallos_ekf;
//              supervisor: modo_seg, s_cert y edad_cert
//   nivel >= 3 MPC: estado_qp, recuperando, qp_iter, ms_mpc, ms_qp, el horizonte en px y bytes_plan
//              (en el nivel 3 el plan se calcula pero no se envia: es la sombra)
// -------------------------------------------------------------
// Telemetria de la ESP32 mas vieja que esto (s) se da por perdida (esp_ok = 0).
#define REGISTRAR_ESP_VIGENTE 0.5
// -------------------------------------------------------------
// estado y largo: lo que devolvio torreta_cuadro en este cuadro. ahora: hora de la Raspberry, en el
// reloj de torreta_recibir (uart_ahora).
void registrar_torreta(const Torreta *t, int nivel, int estado, int largo, double ahora, DatosCuadro *d);

#ifdef __cplusplus
}
#endif

#endif /* DASHBOARD_H */
