// dashboard.h: la parte en C del dashboard web de la torreta (la parte en C++ está en publicador.hpp).
// Ideas clave:
// El dashboard es una página web que muestra el video con capas encima (detección, EKF, horizonte del
// MPC) y paneles con el estado del lazo. Lo sirve un servidor HTTP propio, en un hilo aparte del
// lazo, con una regla central: descartar, nunca encolar (un navegador lento ve menos cuadros, pero
// nunca atrasa el lazo ni a los demás).
//
// Secciones, en el orden en que se apoyan unas en otras (el mismo de dashboard.c):
//  1. Configuración          5. Ritmo del video        8. Datos de un cuadro
//  2. Reloj del computador   6. Salud de la Pi         9. Datos desde la torreta
//  3. Sockets                7. Servidor
//  4. HTTP
#ifndef DASHBOARD_H
#define DASHBOARD_H

#include <stddef.h>
#include <stdint.h>

#include "torreta.h"

#ifdef __cplusplus
extern "C" {
#endif

// ==========================================================================================
// 1. Configuración:
// Lo que el servidor y publicador.hpp necesitan de [dashboard] de parametros.ini (lo llena pi/main.cpp).
// -------------------------------------------------------------
typedef enum { VIDEO_MJPEG = 0, VIDEO_H264 } FormatoVideo; // H264 reservado, sin implementar
typedef struct {
    int habilitado;       // levantar el servidor
    int puerto;
    char escucha[32];     // dirección de escucha; 127.0.0.1 = solo la máquina local
    int clientes_max;     // pestañas simultáneas (la que sobra recibe 503)
    FormatoVideo formato;
    int calidad_jpeg;     // 1..100
    double fps_max;       // tope de cuadros de video por segundo
    double hz_paneles;    // frecuencia de los paneles de datos (Hz)
    char ajustes[256];    // archivo que escribe POST /ajustes (config/ajustes.ini)
} ParamsDashboard;
// -------------------------------------------------------------
// Claves "seccion.clave" que la página puede guardar en ajustes.ini; termina en NULL.
extern const char *const PARAMS_CLAVES_AJUSTE[];

// ==========================================================================================
// 2. Reloj del computador:
// Reloj monotónico (nunca retrocede) del computador donde corre el código, en ms con decimales.
// Mide tiempos de cómputo y marca la llegada de los cuadros para el dashboard.
// -------------------------------------------------------------
double reloj_pc_ms(void);

// ==========================================================================================
// 3. Sockets:
//   Recordemos:
//   - Un socket es la forma estándar de enviar y recibir datos por la red. Windows (Winsock2) y
//     Linux (POSIX) tienen casi la misma API; esta capa esconde las diferencias.
//   - Todo es no bloqueante: si no se puede enviar o recibir ahora, se devuelve 0 y se reintenta
//     después. Así un navegador lento no frena a los demás. Nada de esto se llama desde el lazo.
// -------------------------------------------------------------
// En Windows un SOCKET es un entero sin signo; aquí se guarda con signo y el inválido es SOCK_NULO.
typedef intptr_t Sock;
#define SOCK_NULO ((Sock)-1)
// -------------------------------------------------------------
// Windows: WSAStartup y temporizador a 1 ms. Devuelve 1 si salió bien. Cada llamada exitosa se
// empareja con un red_terminar.
int  red_iniciar(void);
void red_terminar(void);
// -------------------------------------------------------------
// Escucha no bloqueante en ip:puerto. SOCK_NULO si falla (p. ej., puerto ocupado).
Sock red_escuchar(const char *ip, int puerto);
// Acepta una conexión, si la hay (SOCK_NULO si no). El socket queda no bloqueante y con
// TCP_NODELAY (sin Nagle, que con el ACK retardado atrasaría ~40 ms los envíos chicos).
Sock red_aceptar(Sock escucha);
// Conecta como cliente (solo para pruebas). El connect bloquea; el socket queda no bloqueante.
Sock red_conectar(const char *ip, int puerto);
// Envía sin esperar: >0 enviados, 0 = no cabe ahora (incluye falta de memoria de red transitoria),
// -1 = cerrado o error. Nunca levanta SIGPIPE.
long red_enviar(Sock s, const void *d, size_t n);
long red_recibir(Sock s, void *d, size_t n); // >0 leídos, 0 = no hay, -1 = cerrado o error
void red_fijar_sndbuf(Sock s, int bytes);    // tamaño de la cola de envío del sistema
// Bytes en la cola de envío del kernel que el otro extremo aún no confirma (Linux); -1 en Windows.
long red_cola_envio(Sock s);
// -------------------------------------------------------------
// Espera (poll) a lo más espera_ms a que algún socket esté listo (0 = no esperar, <0 = sin plazo).
// Devuelve cuántos tienen algo que informar, 0 si venció el plazo (o lo cortó una señal), -1 si falló.
//   Recordemos:
//   - puede_leer: hay datos o el otro extremo cerró. Al leer salen primero los datos y después -1.
//   - puede_escribir: cabe algo en la cola de envío.
//   - error: el socket falló; leer o escribir devolverá -1.
#define RED_ESPERA_MAX 64 // sockets por llamada
typedef struct { Sock s; int leer, escribir; int puede_leer, puede_escribir, error; } SockEspera;
int  red_esperar(SockEspera *v, int n, int espera_ms);
void red_cerrar(Sock s);

// ==========================================================================================
// 4. HTTP:
// HTTP/1.1 mínimo: de la petición solo se leen la primera línea y Content-Length.
// -------------------------------------------------------------
typedef enum { HTTP_INCOMPLETA = 0, HTTP_LISTA = 1, HTTP_MAL = -1 } ResultadoHttp;
// -------------------------------------------------------------
// Petición: largo_cabecera cuenta hasta el "\r\n\r\n" inclusive (ahí empieza el cuerpo).
typedef struct { char metodo[8], ruta[64]; size_t largo_cabecera, largo_cuerpo; } Peticion;
// -------------------------------------------------------------
// HTTP_LISTA: la cabecera está completa (el cuerpo puede faltar aún).
ResultadoHttp http_analizar(const char *buf, size_t n, Peticion *p);
// -------------------------------------------------------------
// Cabecera de respuesta en dst; largo_cuerpo < 0 = stream sin largo. Devuelve el largo, o -1 si no cabe.
int http_cabecera(char *dst, size_t cap, int codigo, const char *tipo, long largo_cuerpo);

// ==========================================================================================
// 5. Ritmo del video:
// Decide cuándo toca enviar el próximo cuadro para no pasar de fps_max.
//   Recordemos:
//   - Los turnos siguen una grilla de periodo 1/fps_max, no el instante del último envío: si no, el
//     atraso de cada cuadro se sumaría al siguiente.
//   - Tras un envío en t: t_ultimo = max(t_ultimo + periodo, t - periodo). La grilla nunca queda más
//     de un periodo atrás, así que la ráfaga es de a lo más dos cuadros.
// -------------------------------------------------------------
typedef struct {
    double periodo_ms;
    double t_ultimo;  // último punto de la grilla usado (ms, reloj_pc_ms)
} Ritmo;
// -------------------------------------------------------------
void ritmo_iniciar(Ritmo *r, double periodo_ms); // el primer cuadro sale apenas llegue
double ritmo_turno(const Ritmo *r);              // instante desde el que el próximo cuadro tiene turno
void ritmo_enviado(Ritmo *r, double t);          // registra un envío en t (t >= ritmo_turno)

// ==========================================================================================
// 6. Salud de la Pi:
// CPU por núcleo, memoria, temperatura y throttling (la Pi baja su frecuencia por calor o voltaje).
// Se lee desde el hilo del dashboard, nunca desde el del lazo.
// -------------------------------------------------------------
#define SALUD_NUCLEOS_MAX 16
// -------------------------------------------------------------
typedef struct {
    int n_nucleos;
    double cpu[SALUD_NUCLEOS_MAX];  // % de uso por núcleo (en Windows, el total en cpu[0])
    double mem_usada_mb, mem_total_mb, temp_c;
    int throttled;  // máscara de get_throttled (sysfs, sin lanzar procesos)
} Salud;            // temp_c = NaN y throttled = -1 si no están disponibles
// -------------------------------------------------------------
typedef struct {
    unsigned long long previo[SALUD_NUCLEOS_MAX][2];  // {total, ocioso} de la lectura anterior
    int hay_previo;
} MedidorSalud;
// -------------------------------------------------------------
void salud_iniciar(MedidorSalud *m);
// Lee la salud. La CPU es la del intervalo desde la lectura anterior (la primera: desde el arranque).
// Solo lee /proc y /sys (o la API de Windows): nada bloqueante.
void salud_leer(MedidorSalud *m, Salud *s);
// JSON en una línea (lo no disponible sale como null). Devuelve el largo, o -1 si no cabe.
int salud_json(const Salud *s, char *dst, size_t cap);

// ==========================================================================================
// 7. Servidor:
// Sirve la página, el video, los eventos de los paneles y atiende los pedidos de la página. Un solo
// hilo, sin locks y sin esperas: publicar y atender se llaman siempre desde el mismo hilo (no el del lazo).
//   Recordemos la política "descartar, nunca encolar":
//   - Cada cliente de video o de eventos tiene a lo más una trama "en curso" y una "siguiente".
//   - Una trama nueva reemplaza a la que esté sin empezar (cuenta como descartada); una trama a
//     medio enviar nunca se interrumpe.
//   - Así, lo pendiente por cliente es a lo más el resto de un cuadro más un cuadro entero.
//
// Rutas (todas con Connection: close):
//   GET  /         la página                 POST /nivel      un dígito 0..3
//   GET  /video    stream de tramas TRT1     POST /ajustes    ver servidor_accion_pedida
//   GET  /eventos  SSE de los paneles        POST /reiniciar  ver servidor_accion_pedida
//   GET  /hora     reloj_pc_ms               POST /seleccion  recuadro del perfil general
//   GET  /sistema  JSON fijado por el lazo   POST /comando    orden para la ESP32
// clientes_max limita por separado los streams de video y de eventos (una pestaña abre uno de cada
// uno); el que sobra recibe 503.
// -------------------------------------------------------------
typedef struct Servidor Servidor;
// -------------------------------------------------------------
// Contadores para el panel Latencia de la página:
typedef struct {
    int clientes_video, clientes_eventos;  // streams abiertos ahora
    long cuadros_enviados;      // cuadros entregados completos al kernel (suma de clientes)
    long cuadros_descartados;   // cuadros reemplazados sin empezar
    long eventos_descartados;
    long cola_max_bytes;        // máximo por cliente de lo que guarda el servidor (resto en curso + siguiente)
    long cola_kernel_max_bytes; // máximo por cliente de red_cola_envio; -1 si no está disponible (Windows)
} EstadisticasServidor;
// -------------------------------------------------------------
// Crea el servidor y escucha en p->escucha:p->puerto (la página se copia). NULL, con un mensaje en
// stderr, si los parámetros no son válidos o no pudo escuchar (p. ej., puerto ocupado).
#define SERVIDOR_CLIENTES_TOPE 24
Servidor *servidor_crear(const ParamsDashboard *p, const uint8_t *pagina, size_t n_pagina);
void servidor_destruir(Servidor *s);
// -------------------------------------------------------------
// Una vuelta: espera hasta espera_ms a que algún socket esté listo, acepta, lee peticiones y envía
// lo que quepa sin bloquear. Devuelve 1 si hubo progreso y 0 si no (para que el llamador no gire).
int servidor_atender(Servidor *s, int espera_ms);
void servidor_estadisticas(const Servidor *s, EstadisticasServidor *e);
// -------------------------------------------------------------
// Publicar:
// Cabecera de cada trama de /video: "TRT1", n_meta y n_jpeg (u32, el byte menos significativo
// primero). Devuelve 12.
size_t trama_video_cabecera(uint8_t dst[12], uint32_t n_meta, uint32_t n_jpeg);
// Un cuadro (metadatos JSON + JPEG) para todos los clientes de video: se copia una sola vez y lo
// comparten. No toca los sockets: el envío ocurre en servidor_atender.
void servidor_publicar_cuadro(Servidor *s, const char *meta, uint32_t n_meta, const uint8_t *jpeg,
                              uint32_t n_jpeg);
// Un evento SSE ("data: <json>\n\n") para todos los clientes de eventos; los saltos de línea del
// JSON (que lo cortarían en dos eventos) se reemplazan por espacios.
void servidor_publicar_evento(Servidor *s, const char *json, size_t n);
// JSON que devuelve GET /sistema (lo arma el lazo al arrancar; se copia).
void servidor_fijar_sistema(Servidor *s, const char *json, size_t n);
// -------------------------------------------------------------
// Los pedidos de la página:
// El servidor solo los anota; el lazo los consume con servidor_*_pedid* y decide.
//
// Nivel vigente, para responder a POST /nivel. bloqueado = 1 lo rechaza con 409 (es el único POST
// que mira el candado: la parada y los reinicios tienen que valer en el nivel 4).
void servidor_fijar_nivel(Servidor *s, int nivel, int bloqueado);
// 1 si hay un pedido de nivel nuevo (lo deja en *nivel y lo consume). Gana el último.
int servidor_nivel_pedido(Servidor *s, int *nivel);
// -------------------------------------------------------------
// Acciones: nunca se aplican en caliente. El lazo termina el proceso con el código de salida
// correspondiente y systemd lo relanza (config/torreta.service).
//   - POST /ajustes: líneas seccion.clave=valor (clave en PARAMS_CLAVES_AJUSTE, valor de
//     [A-Za-z0-9 _.,+-]). Si todas valen, se escriben a ajustes.ini y se pide reiniciar el programa.
//   - POST /reiniciar: "programa", "pi", "nivel4" (reiniciar en el nivel 4 una sola vez; el lazo
//     lo acepta solo con el chequeo de la ESP32 en verde) o "apagar" (apaga la Pi en orden).
typedef enum {
    ACCION_NINGUNA = 0, ACCION_REINICIAR_PROGRAMA = 3, ACCION_REINICIAR_PI = 4, ACCION_NIVEL4 = 5,
    ACCION_APAGAR_PI = 6
} AccionServidor;
AccionServidor servidor_accion_pedida(Servidor *s); // la última pedida; la consume
// -------------------------------------------------------------
// POST /seleccion, cuerpo "x y ancho alto" (px del cuadro, 0..65535): recuadro del perfil general.
// Devuelve 1 (y lo escribe en r) si hubo un pedido desde la última consulta.
int servidor_seleccion_pedida(Servidor *s, int r[4]);
// -------------------------------------------------------------
// POST /comando, cuerpo "parar", "reiniciar", "olvidar" o "cero": orden para la ESP32. Hoy el lazo
// atiende "parar" (deja de enviar planes) y "cero" (con los motores apagados y la torreta a mano
// cerca de (0, 0), la ESP32 fija la vuelta del motor de los dos ejes). Devuelve el pedido (COMANDO_*)
// y lo consume.
enum { COMANDO_NINGUNO = 0, COMANDO_PARAR, COMANDO_REINICIAR, COMANDO_OLVIDAR_POSE, COMANDO_CERO };
int servidor_comando_pedido(Servidor *s);

// ==========================================================================================
// 8. Datos de un cuadro:
// Todo lo que el dashboard muestra de un cuadro. El lazo (pi/main.cpp) llena un DatosCuadro y lo
// publica; el hilo del dashboard lo pasa a JSON y lo envía como metadatos de cada trama de /video
// (capas sobre el video) y en el evento de los paneles. Los campos de cada bloque solo valen desde
// el nivel indicado; NaN = "sin dato". Notación -> campo: tabla de publicador.hpp.
// Viajan pero la página no los muestra: hay_z, ekf_activo, phi_k, fallos_ekf, ms_qp y ms_ctl.
// -------------------------------------------------------------
#define DC_HORIZONTE 11  // MPC_HORIZONTE + 1 (nodos 0..N)
// -------------------------------------------------------------
typedef struct {
    long long k;          // número de cuadro
    double t_captura_ms;  // captura estimada (llegada - vivo.latencia_camara), ms de reloj_pc_ms
    int nivel, bloqueado;
    char fuente[12], perfil[8], estado_perfil[24];
    // Percepción (nivel >= 1):
    int hay_z;
    double z[2], sigma, confianza, ventana[4];  // ventana: x, y, ancho, alto (px); confianza 0..1
    // Estimación (nivel >= 2):
    int ekf_activo, aceptada, dim_nis;
    double s_hat[2], S[4], nis, nis_ref;  // dónde espera el EKF ver el blanco (px) y su covarianza
    double chi2_puerta;  // umbral de aceptación chi^2 (EKF_CHI2_2); nis_ref es otra cosa
    double phi_k;        // escala de la Q adaptativa
    int fallos_ekf;      // cuadros seguidos sin corregir (EKFPieza.fallos)
    // Supervisor (seguimiento.h): modo ("sin_blanco", "siguiendo", "prediciendo", "volviendo" o
    // "en_cero"). Fuera de "siguiendo": última dirección con certeza en la imagen (px, NaN si queda
    // detrás de la cámara) y s desde esa certeza.
    char modo_seg[12];
    double s_cert[2], edad_cert;
    // Control (nivel >= 3), de Mpc tras mpc_resolver. estado_qp: 0 bien, MPC_SIN_BLANCO = -2
    // frenando sin blanco, otro = falló el QP.
    int estado_qp, qp_iter, n_horizonte, recuperando;
    double ms_mpc, ms_qp;  // Mpc.ms y Mpc.ms_qp
    // Latencia del plan (ms, nivel >= 3): desde su t_estado hasta que llega a la ESP32. Su p99 es la
    // que va en mpc.latencia.
    double ms_plan;
    // Horizonte del MPC: dónde se verá el blanco en cada nodo (px), objetivo y centro = (cu, cv).
    double horizonte[DC_HORIZONTE][2], s_obj[2], centro[2];
    // Comunicación (nivel 4; en sombra solo bytes_plan). banderas: las del último Estado (protocolo.h).
    int bytes_plan, banderas_esp32;
    // ESP32: telemetría reciente (< REGISTRAR_ESP_VIGENTE) y pose medida (rad).
    int esp_ok;
    double esp_q[2];
    double esp_qd[2];     // velocidad comandada (rad/s), para las flechas de la página
    // Costos del hilo del lazo:
    double ms_percepcion, ms_ctl, us_publicar;
} DatosCuadro;
// -------------------------------------------------------------
// Todo en NaN (reales) o 0 (enteros), cadenas vacías.
void datos_cuadro_vaciar(DatosCuadro *d);
// JSON en una línea, con los nombres de los campos como claves (NaN e Inf salen como null; el
// horizonte lleva solo n_horizonte pares). Devuelve el largo, o -1 si no cabe (con el terminador).
int datos_cuadro_json(const DatosCuadro *d, char *dst, size_t cap);

// ==========================================================================================
// 9. Datos desde la torreta:
// Llena en un DatosCuadro lo que el dashboard muestra del EKF, del MPC y de la ESP32, leyéndolo de
// la Torreta después de torreta_cuadro.
//
// Uso, por cada cuadro:
//     datos_cuadro_vaciar(&d);
//     d.k = ...; d.nivel = ...; z, sigma, ventana...           // lo general y la percepción
//     int estado = torreta_cuadro(&t, t_captura, z, sigma, trama, &largo);
//     registrar_torreta(&t, nivel, estado, largo, uart_ahora(), &d);
//
// Qué llena, según el nivel:
//   siempre     s_obj, centro y la ESP32 (esp_ok, esp_q, esp_qd, banderas_esp32)
//   nivel >= 2  EKF (umbral de aceptación en la imagen: s_hat y S) y supervisor (modo_seg, s_cert, edad_cert)
//   nivel >= 3  MPC (estado_qp, qp_iter, tiempos, horizonte en px) y bytes_plan (en el 3 el plan se
//               calcula pero no se envía: es la sombra)
// -------------------------------------------------------------
#define REGISTRAR_ESP_VIGENTE 0.5 // s: telemetría de la ESP32 más vieja se da por perdida (esp_ok = 0)
// -------------------------------------------------------------
// estado y largo: lo que devolvió torreta_cuadro. ahora: hora de la Raspberry (uart_ahora).
void registrar_torreta(const Torreta *t, int nivel, int estado, int largo, double ahora, DatosCuadro *d);

#ifdef __cplusplus
}
#endif

#endif /* DASHBOARD_H */
