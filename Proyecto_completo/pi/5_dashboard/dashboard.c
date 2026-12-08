// dashboard.c: dashboard en C (ver dashboard.h).

// Ideas clave: una seccion por tema (las mismas del header), en este orden: configuracion, sockets,
// reloj del computador, HTTP, ritmo del video, salud de la Pi, servidor, datos de un cuadro y datos
// desde la Torreta. Cada seccion empieza con lo que necesita (#include y macros propios).
#if !defined(_WIN32) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE // POSIX y Linux (sockets, clock_gettime, SIOCOUTQ)
#endif
#ifdef _WIN32
#include <winsock2.h> // antes que windows.h
#endif
#include "dashboard.h"

// ==========================================================================================
// Configuracion del dashboard:
// -------------------------------------------------------------
// Lo que la pagina puede guardar en config/ajustes.ini (POST /ajustes): el nivel de arranque y el
// perfil. pi/main.cpp las lee de parametros.ini y GET /sistema muestra sus valores vigentes. Lo
// demas (camara, EKF, MPC) se cambia en parametros.ini.
const char *const PARAMS_CLAVES_AJUSTE[] = {"vivo.nivel", "vivo.perfil", NULL};
// ==========================================================================================
// Sockets (antes red.c):
// dashboard_sencillo.pdf, seccion "Lo que viaja por la red", parrafo "Un mismo programa en el
// PC y en la Pi".
// Red (ver red.h): envoltorio delgado sobre los "sockets", la forma estandar en que un programa
// manda y recibe datos por la red. Windows y Linux tienen casi la misma API con nombres y
// detalles distintos; este archivo los esconde para que el servidor del dashboard sea uno solo.
// Todos los sockets son "no bloqueantes": enviar o recibir nunca deja esperando al programa;
// si no se puede en ese momento, devuelven 0 y se reintenta despues. Asi un navegador lento no
// frena el video de los demas.

#include <string.h>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <mmsystem.h>
typedef SOCKET sock_nativo;
#define NATIVO_NULO INVALID_SOCKET
#define ULTIMO_ERROR() WSAGetLastError()
#define ES_BLOQUEO(e) ((e) == WSAEWOULDBLOCK)
#define ES_SIN_MEMORIA(e) ((e) == WSAENOBUFS)
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#ifdef __linux__
#include <linux/sockios.h>
#endif
typedef int sock_nativo;
#define NATIVO_NULO (-1)
#define ULTIMO_ERROR() errno
#define ES_BLOQUEO(e) ((e) == EAGAIN || (e) == EWOULDBLOCK || (e) == EINTR)
#define ES_SIN_MEMORIA(e) ((e) == ENOBUFS || (e) == ENOMEM)
#endif
// -------------------------------------------------------------
// Conversion entre el tipo propio Sock y el tipo nativo del sistema (en Windows es un entero
// sin signo; en Linux, un int). Las macros de arriba (NATIVO_NULO, ULTIMO_ERROR, ES_BLOQUEO)
// cumplen el mismo papel para los errores.
static Sock a_sock(sock_nativo s) { return s == NATIVO_NULO ? SOCK_NULO : (Sock)s; }
static sock_nativo a_nativo(Sock s) { return s == SOCK_NULO ? NATIVO_NULO : (sock_nativo)s; }
// -------------------------------------------------------------
// Cierra un socket con la funcion de cada sistema (closesocket en Windows, close en Linux).
static void cerrar_nativo(sock_nativo s) {
#ifdef _WIN32
    closesocket(s);
#else
    close(s);
#endif
}
// -------------------------------------------------------------
// Pone el socket en modo no bloqueante (ver la explicacion al inicio del archivo).
static int hacer_no_bloqueante(sock_nativo s) {
#ifdef _WIN32
    u_long uno = 1;
    return ioctlsocket(s, FIONBIO, &uno) == 0;
#else
    int f = fcntl(s, F_GETFL, 0);
    return f >= 0 && fcntl(s, F_SETFL, f | O_NONBLOCK) == 0;
#endif
}
// -------------------------------------------------------------
// Cambia una opcion del socket (setsockopt): tamano del buffer, reutilizar la direccion, etc.
static void fijar_opcion(sock_nativo s, int nivel, int opcion, int valor) {
#ifdef _WIN32
    setsockopt(s, nivel, opcion, (const char *)&valor, sizeof valor);
#else
    setsockopt(s, nivel, opcion, &valor, sizeof valor);
#endif
}
// -------------------------------------------------------------
// Arma la direccion IPv4 (ip y puerto) en el formato que piden las funciones de sockets.
static int dir_ipv4(const char *ip, int puerto, struct sockaddr_in *a) {
    memset(a, 0, sizeof *a);
    a->sin_family = AF_INET;
    a->sin_port = htons((unsigned short)puerto);
    return inet_pton(AF_INET, ip, &a->sin_addr) == 1;
}
// -------------------------------------------------------------
// En Windows tambien se sube a 1 ms la resolucion del temporizador del proceso: con la de
// fabrica (15,6 ms), un WSAPoll o un Sleep de 2 ms duran ~15,6 ms. WSAStartup/WSACleanup y
// timeBeginPeriod/timeEndPeriod llevan su propio conteo de referencias, asi que cada
// red_iniciar exitoso se empareja con un red_terminar.
int red_iniciar(void) {
#ifdef _WIN32
    WSADATA w;
    if (WSAStartup(MAKEWORD(2, 2), &w) != 0) return 0;
    timeBeginPeriod(1);
    return 1;
#else
    return 1;
#endif
}
// -------------------------------------------------------------
// Libera lo que tomo red_iniciar.
void red_terminar(void) {
#ifdef _WIN32
    timeEndPeriod(1);
    WSACleanup();
#endif
}
// -------------------------------------------------------------
// Abre un socket que "escucha" en ip:puerto, esperando que se conecten navegadores
// (bind = tomar la direccion, listen = empezar a escuchar, con hasta 8 conexiones en espera).
// En Linux, SO_REUSEADDR permite reabrir el puerto apenas se cierra el programa, sin esperar el
// minuto que Linux reserva por defecto; en Windows se usa SO_EXCLUSIVEADDRUSE (ver red.h).
Sock red_escuchar(const char *ip, int puerto) {
    struct sockaddr_in a;
    if (!dir_ipv4(ip, puerto, &a)) return SOCK_NULO;
    sock_nativo s = socket(AF_INET, SOCK_STREAM, 0);
    if (s == NATIVO_NULO) return SOCK_NULO;
#ifdef _WIN32
    fijar_opcion(s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, 1);
#else
    fijar_opcion(s, SOL_SOCKET, SO_REUSEADDR, 1);
#endif
    if (bind(s, (struct sockaddr *)&a, sizeof a) != 0 || listen(s, 8) != 0 ||
        !hacer_no_bloqueante(s)) {
        cerrar_nativo(s);
        return SOCK_NULO;
    }
    return a_sock(s);
}
// -------------------------------------------------------------
// Acepta una conexion pendiente, si la hay (no espera). Devuelve SOCK_NULO si no habia.
Sock red_aceptar(Sock escucha) {
    sock_nativo s = accept(a_nativo(escucha), NULL, NULL);
    if (s == NATIVO_NULO) return SOCK_NULO;
    // El socket aceptado puede heredar el modo de la escucha o no, segun la plataforma.
    if (!hacer_no_bloqueante(s)) {
        cerrar_nativo(s);
        return SOCK_NULO;
    }
    // "Colas cortas tambien en el sistema": sin Nagle (ver red.h).
    fijar_opcion(s, IPPROTO_TCP, TCP_NODELAY, 1);
    return a_sock(s);
}
// -------------------------------------------------------------
// Conecta como cliente a ip:puerto (lo usan las pruebas, que hacen de navegador).
Sock red_conectar(const char *ip, int puerto) {
    struct sockaddr_in a;
    if (!dir_ipv4(ip, puerto, &a)) return SOCK_NULO;
    sock_nativo s = socket(AF_INET, SOCK_STREAM, 0);
    if (s == NATIVO_NULO) return SOCK_NULO;
    if (connect(s, (struct sockaddr *)&a, sizeof a) != 0 || !hacer_no_bloqueante(s)) {
        cerrar_nativo(s);
        return SOCK_NULO;
    }
    return a_sock(s);
}
// -------------------------------------------------------------
// Envia hasta n bytes sin esperar. Devuelve cuantos salieron, 0 si el buffer del sistema esta
// lleno (reintentar luego) o -1 si la conexion se cayo. MSG_NOSIGNAL evita que Linux mate al
// programa con la senal SIGPIPE cuando el otro lado cerro la conexion.
long red_enviar(Sock s, const void *d, size_t n) {
    if (n == 0) return 0;
    if (n > 0x40000000u) n = 0x40000000u;
#ifdef _WIN32
    int r = send(a_nativo(s), (const char *)d, (int)n, 0);
    if (r == SOCKET_ERROR) {
        int e = ULTIMO_ERROR();
        return ES_BLOQUEO(e) || ES_SIN_MEMORIA(e) ? 0 : -1;
    }
    return r;
#else
    int flags = MSG_DONTWAIT;
#ifdef MSG_NOSIGNAL
    flags |= MSG_NOSIGNAL;
#endif
    ssize_t r = send(a_nativo(s), d, n, flags);
    if (r < 0) {
        int e = ULTIMO_ERROR();
        return ES_BLOQUEO(e) || ES_SIN_MEMORIA(e) ? 0 : -1;
    }
    return (long)r;
#endif
}
// -------------------------------------------------------------
// Recibe hasta n bytes sin esperar. Devuelve cuantos llegaron, 0 si no habia nada o -1 si la
// conexion se cerro o fallo.
long red_recibir(Sock s, void *d, size_t n) {
    if (n == 0) return 0;
    if (n > 0x40000000u) n = 0x40000000u;
#ifdef _WIN32
    int r = recv(a_nativo(s), (char *)d, (int)n, 0);
    if (r == SOCKET_ERROR) return ES_BLOQUEO(ULTIMO_ERROR()) ? 0 : -1;
    return r == 0 ? -1 : r;
#else
    ssize_t r = recv(a_nativo(s), d, n, MSG_DONTWAIT);
    if (r < 0) return ES_BLOQUEO(ULTIMO_ERROR()) ? 0 : -1;
    return r == 0 ? -1 : (long)r;
#endif
}
// -------------------------------------------------------------
// "Colas cortas tambien en el sistema". Tamano del buffer de envio del sistema. Uno chico evita que se acumulen cuadros viejos de
// video en camino a un navegador lento (mas latencia).
void red_fijar_sndbuf(Sock s, int bytes) { fijar_opcion(a_nativo(s), SOL_SOCKET, SO_SNDBUF, bytes); }
// -------------------------------------------------------------
// Bytes que todavia esperan salir por el socket (solo Linux, con ioctl SIOCOUTQ); -1 si no se
// puede saber. Hoy solo se informa (cola_kernel_max_bytes del panel Latencia); no decide si se
// manda o se salta un cuadro.
long red_cola_envio(Sock s) {
#if defined(__linux__) && defined(SIOCOUTQ)
    int n = 0;
    if (ioctl(a_nativo(s), SIOCOUTQ, &n) != 0) return -1;
    return n;
#else
    (void)s;
    return -1;
#endif
}
// -------------------------------------------------------------
// "Sin esperas". Espera, como maximo espera_ms, a que alguno de los sockets pueda leer o escribir (poll):
// asi el hilo del dashboard duerme en vez de preguntar en un ciclo. Devuelve cuantos quedaron
// listos, 0 si se acabo el tiempo o -1 si hubo un error.
int red_esperar(SockEspera *v, int n, int espera_ms) {
    if (n <= 0) return 0;
    if (n > RED_ESPERA_MAX) n = RED_ESPERA_MAX;
#ifdef _WIN32
    WSAPOLLFD f[RED_ESPERA_MAX];
#else
    struct pollfd f[RED_ESPERA_MAX];
#endif
    for (int i = 0; i < n; i++) {
        f[i].fd = a_nativo(v[i].s);
        f[i].events = (short)((v[i].leer ? POLLIN : 0) | (v[i].escribir ? POLLOUT : 0));
        f[i].revents = 0;
        v[i].puede_leer = v[i].puede_escribir = v[i].error = 0;
    }
#ifdef _WIN32
    int r = WSAPoll(f, (ULONG)n, espera_ms);
    if (r == SOCKET_ERROR) return -1;
#else
    int r = poll(f, (nfds_t)n, espera_ms);
    if (r < 0) return errno == EINTR ? 0 : -1;
#endif
    if (r == 0) return 0;
    int listos = 0;
    for (int i = 0; i < n; i++) {
        v[i].puede_leer = (f[i].revents & (POLLIN | POLLHUP)) != 0;
        v[i].puede_escribir = (f[i].revents & POLLOUT) != 0;
        v[i].error = (f[i].revents & (POLLERR | POLLNVAL)) != 0;
        if (v[i].puede_leer || v[i].puede_escribir || v[i].error) listos++;
    }
    return listos;
}
// -------------------------------------------------------------
// Cierra el socket (si es valido).
void red_cerrar(Sock s) {
    if (s != SOCK_NULO) cerrar_nativo(a_nativo(s));
}

// ==========================================================================================
// Reloj del computador (antes reloj_pc.c):
// Reloj monotonico (ver dashboard.h). En Windows, QueryPerformanceCounter; en los demas
// sistemas, clock_gettime con CLOCK_MONOTONIC.

// reloj_pc_ms: milisegundos de un reloj "monotonico", que nunca retrocede aunque se cambie la
// hora del sistema. Sirve para medir intervalos, no la hora del dia.
#ifdef _WIN32
#include <windows.h>
double reloj_pc_ms(void)
{
    static LARGE_INTEGER f;
    LARGE_INTEGER c;
    if (!f.QuadPart)
        QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return 1e3 * (double)c.QuadPart / (double)f.QuadPart;
}
#else
#include <time.h>
double reloj_pc_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1e3 * ts.tv_sec + 1e-6 * ts.tv_nsec;
}
#endif

// ==========================================================================================
// HTTP (antes http.c):
// dashboard_sencillo.pdf, seccion "Lo que viaja por la red".
// Lo minimo de HTTP que necesita el dashboard (ver http.h): entender la peticion que manda el
// navegador y escribir la cabecera de la respuesta. HTTP es texto: una linea como
// "GET /ruta HTTP/1.1", luego cabeceras "Nombre: valor" y una linea en blanco ("\r\n\r\n").
// No se usa ninguna libreria web: el servidor es propio para controlar la latencia.

#include <ctype.h>
#include <stdio.h>
#include <string.h>

// Largo maximo aceptado para el cuerpo; las peticiones del dashboard son de unos pocos bytes.
#define HTTP_CUERPO_MAX 65536
// -------------------------------------------------------------
// Busca el fin de las cabeceras (la linea en blanco). Devuelve un puntero a ella, o NULL si
// todavia no llego completa.
static const char *buscar_fin(const char *buf, size_t n) {
    for (size_t i = 0; i + 4 <= n; i++)
        if (buf[i] == '\r' && buf[i + 1] == '\n' && buf[i + 2] == '\r' && buf[i + 3] == '\n')
            return buf + i;
    return NULL;
}
// -------------------------------------------------------------
// Compara n caracteres sin distinguir mayusculas de minusculas ("ci" = case insensitive):
// los nombres de cabecera HTTP se pueden escribir de cualquier forma.
static int igual_ci(const char *a, const char *b, size_t n) {
    for (size_t i = 0; i < n; i++)
        if (tolower((unsigned char)a[i]) != tolower((unsigned char)b[i])) return 0;
    return 1;
}
// -------------------------------------------------------------
// "Cada pedido se revisa caracter por caracter". Analiza una peticion recibida: extrae el metodo (GET, POST...), la ruta y el largo del
// cuerpo. Responde INCOMPLETA si faltan bytes por llegar, MAL si el texto no es HTTP valido
// y LISTA si se pudo leer entera. Se revisa cada caracter para que un mensaje raro no
// pueda desbordar los arreglos de la peticion.
ResultadoHttp http_analizar(const char *buf, size_t n, Peticion *p) {
    const char *fin = buscar_fin(buf, n);
    if (!fin) return HTTP_INCOMPLETA;
    const char *cab_fin = fin + 4;
    const char *linea_fin = memchr(buf, '\r', (size_t)(fin - buf) + 1);

    // Linea de peticion: METODO SP /ruta SP HTTP/x.y
    const char *c = buf;
    size_t lm = 0;
    while (c < linea_fin && *c >= 'A' && *c <= 'Z') { c++; lm++; }
    if (lm == 0 || lm >= sizeof p->metodo || c >= linea_fin || *c != ' ') return HTTP_MAL;
    memcpy(p->metodo, buf, lm);
    p->metodo[lm] = '\0';
    c++;
    if (c >= linea_fin || *c != '/') return HTTP_MAL;
    const char *r = c;
    while (c < linea_fin && *c != ' ') {
        if ((unsigned char)*c <= 0x20 || (unsigned char)*c >= 0x7f) return HTTP_MAL;
        c++;
    }
    size_t lr = (size_t)(c - r);
    if (lr >= sizeof p->ruta || c >= linea_fin) return HTTP_MAL;
    memcpy(p->ruta, r, lr);
    p->ruta[lr] = '\0';
    c++;
    if ((size_t)(linea_fin - c) < 5 || memcmp(c, "HTTP/", 5) != 0) return HTTP_MAL;

    // Content-Length entre las cabeceras restantes.
    p->largo_cuerpo = 0;
    static const char clave[] = "content-length:";
    const size_t kl = sizeof clave - 1;
    const char *l = linea_fin + 2;
    while (l < fin + 2) {
        const char *e = memchr(l, '\r', (size_t)(fin + 2 - l));
        if (!e) break;
        if ((size_t)(e - l) > kl && igual_ci(l, clave, kl)) {
            const char *d = l + kl;
            while (d < e && (*d == ' ' || *d == '\t')) d++;
            size_t v = 0;
            int hay = 0;
            while (d < e && *d >= '0' && *d <= '9') {
                v = v * 10 + (size_t)(*d - '0');
                if (v > HTTP_CUERPO_MAX) return HTTP_MAL;
                d++;
                hay = 1;
            }
            if (!hay) return HTTP_MAL;
            p->largo_cuerpo = v;
        }
        l = e + 2;
    }
    p->largo_cabecera = (size_t)(cab_fin - buf);
    return HTTP_LISTA;
}
// -------------------------------------------------------------
// Texto que acompana a cada codigo de respuesta HTTP (200 = OK, 404 = no encontrado, etc.).
// El 500 que usa guardar_ajustes (servidor.c) no esta en la lista: sale como "500 Error"; el
// navegador solo mira el numero.
static const char *texto_codigo(int codigo) {
    switch (codigo) {
    case 200: return "OK";
    case 204: return "No Content";
    case 400: return "Bad Request";
    case 404: return "Not Found";
    case 405: return "Method Not Allowed";
    case 409: return "Conflict";
    case 503: return "Service Unavailable";
    default:  return "Error";
    }
}
// -------------------------------------------------------------
// Escribe la cabecera de una respuesta. Con largo_cuerpo < 0 no se informa el largo (para
// transmisiones continuas, como el video). "no-store" le pide al navegador no guardar copia.
// Devuelve los bytes escritos, o -1 si no cupo.
int http_cabecera(char *dst, size_t cap, int codigo, const char *tipo, long largo_cuerpo) {
    int n;
    if (largo_cuerpo < 0)
        n = snprintf(dst, cap,
                     "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nCache-Control: no-store\r\n"
                     "Connection: close\r\n\r\n",
                     codigo, texto_codigo(codigo), tipo);
    else
        n = snprintf(dst, cap,
                     "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %ld\r\n"
                     "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                     codigo, texto_codigo(codigo), tipo, largo_cuerpo);
    if (n < 0 || (size_t)n >= cap) return -1;
    return n;
}

// ==========================================================================================
// Ritmo del video (antes ritmo.c):
// dashboard_sencillo.pdf, seccion "El hilo del dashboard", subseccion "El video, a su ritmo".
// Ritmo de envio del video del dashboard (ver ritmo.h): decide cuando toca mandar el siguiente
// cuadro para no superar dashboard.fps_max (30 en torreta.ini). Los paneles no lo usan: van con
// su propio periodo en Publicador::bucle. Es como un metronomo: guarda cuando "deberia" haber
// sonado el ultimo golpe y, a partir de ahi, calcula el siguiente.
// -------------------------------------------------------------
// Arranca el ritmo con un periodo dado. El "ultimo envio" se pone en un pasado muy lejano
// (-1e300 ms) para que el primer envio quede habilitado de inmediato.
void ritmo_iniciar(Ritmo *r, double periodo_ms) {
    r->periodo_ms = periodo_ms;
    r->t_ultimo = -1e300;
}
// -------------------------------------------------------------
// Instante (ms) a partir del cual toca el proximo envio.
double ritmo_turno(const Ritmo *r) { return r->t_ultimo + r->periodo_ms; }
// -------------------------------------------------------------
// Registra que se envio en el instante t. El turno siguiente avanza un periodo desde el
// anterior (asi el ritmo promedio se mantiene exacto), pero sin quedarse mas de un periodo
// atras de t: si el dashboard estuvo pausado, no se intenta "recuperar" con una rafaga.
void ritmo_enviado(Ritmo *r, double t) {
    const double siguiente = r->t_ultimo + r->periodo_ms, minimo = t - r->periodo_ms;
    r->t_ultimo = siguiente > minimo ? siguiente : minimo;
}

// ==========================================================================================
// Salud de la Pi (antes salud.c):
// dashboard_sencillo.pdf, seccion "El hilo del dashboard", subseccion "Los paneles y la salud
// de la Pi".
// Salud de la maquina (ver salud.h): uso de CPU por nucleo, memoria, temperatura y si la
// Raspberry Pi esta bajando su frecuencia por calor o por falta de voltaje ("throttling").
// Se muestra en el dashboard. En Linux se lee de archivos especiales del sistema (/proc y
// /sys), que el kernel actualiza solo; en Windows (el PC de desarrollo) se usan llamadas de
// su API y no hay temperatura.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <windows.h>
#endif
// -------------------------------------------------------------
// Deja el medidor en cero (memset llena la estructura completa con bytes 0).
void salud_iniciar(MedidorSalud *m) { memset(m, 0, sizeof *m); }

// Porcentaje de uso del intervalo; sin intervalo (el total no avanza) da 0.
static double porcentaje(unsigned long long total, unsigned long long ocioso,
                         const unsigned long long previo[2]) {
    if (total <= previo[0]) return 0.0;
    double dt = (double)(total - previo[0]);
    double di = ocioso >= previo[1] ? (double)(ocioso - previo[1]) : 0.0;
    double p = 100.0 * (1.0 - di / dt);
    return p < 0.0 ? 0.0 : p > 100.0 ? 100.0 : p;
}

#ifdef _WIN32
// -------------------------------------------------------------
// Version Windows:
// Windows entrega los tiempos como FILETIME: un numero de 64 bits partido en dos mitades de
// 32. Esta funcion las vuelve a juntar.
static unsigned long long ft64(FILETIME f) {
    return ((unsigned long long)f.dwHighDateTime << 32) | f.dwLowDateTime;
}
// -------------------------------------------------------------
void salud_leer(MedidorSalud *m, Salud *s) {
    s->n_nucleos = 1;
    memset(s->cpu, 0, sizeof s->cpu);
    FILETIME ocioso, nucleo, usuario;
    if (GetSystemTimes(&ocioso, &nucleo, &usuario)) {
        // El tiempo de nucleo ya incluye el ocioso.
        unsigned long long id = ft64(ocioso), tot = ft64(nucleo) + ft64(usuario);
        s->cpu[0] = porcentaje(tot, id, m->previo[0]);
        m->previo[0][0] = tot;
        m->previo[0][1] = id;
        m->hay_previo = 1;
    }
    MEMORYSTATUSEX ms;
    ms.dwLength = sizeof ms;
    if (GlobalMemoryStatusEx(&ms)) {
        s->mem_total_mb = (double)ms.ullTotalPhys / 1048576.0;
        s->mem_usada_mb = (double)(ms.ullTotalPhys - ms.ullAvailPhys) / 1048576.0;
    } else {
        s->mem_total_mb = s->mem_usada_mb = 0.0;
    }
    s->temp_c = NAN;
    s->throttled = -1;
}

#else
// -------------------------------------------------------------
// Version Linux:
// Uso de CPU por nucleo. /proc/stat trae, por nucleo, cuanto tiempo acumulado ha pasado en
// cada estado desde que encendio la maquina. El uso del intervalo sale de comparar con la
// lectura anterior (por eso se guarda "previo").
static void leer_cpu(MedidorSalud *m, Salud *s) {
    s->n_nucleos = 0;
    memset(s->cpu, 0, sizeof s->cpu);
    FILE *f = fopen("/proc/stat", "r");
    if (!f) return;
    char linea[256];
    while (fgets(linea, sizeof linea, f)) {
        int id;
        unsigned long long v[8] = {0};
        // Lineas "cpuN": usuario nice sistema ocioso espera irq softirq robo.
        if (strncmp(linea, "cpu", 3) != 0 || linea[3] < '0' || linea[3] > '9') continue;
        if (sscanf(linea, "cpu%d %llu %llu %llu %llu %llu %llu %llu %llu", &id, &v[0], &v[1],
                   &v[2], &v[3], &v[4], &v[5], &v[6], &v[7]) < 5)
            continue;
        if (s->n_nucleos >= SALUD_NUCLEOS_MAX) break;
        int i = s->n_nucleos++;
        unsigned long long tot = 0;
        for (int j = 0; j < 8; j++) tot += v[j];
        unsigned long long ocioso = v[3] + v[4];
        s->cpu[i] = porcentaje(tot, ocioso, m->previo[i]);
        m->previo[i][0] = tot;
        m->previo[i][1] = ocioso;
    }
    fclose(f);
    m->hay_previo = 1;
}
// -------------------------------------------------------------
// Memoria total y en uso, desde /proc/meminfo. "Disponible" (MemAvailable) es lo que de verdad
// podrian usar los programas; lo usado se calcula como total - disponible.
static void leer_memoria(Salud *s) {
    s->mem_total_mb = s->mem_usada_mb = 0.0;
    FILE *f = fopen("/proc/meminfo", "r");
    if (!f) return;
    char linea[128];
    double total = -1, disp = -1;
    unsigned long long kb;
    while (fgets(linea, sizeof linea, f)) {
        if (sscanf(linea, "MemTotal: %llu kB", &kb) == 1) total = (double)kb;
        else if (sscanf(linea, "MemAvailable: %llu kB", &kb) == 1) disp = (double)kb;
    }
    fclose(f);
    if (total < 0 || disp < 0) return;
    s->mem_total_mb = total / 1024.0;
    s->mem_usada_mb = (total - disp) / 1024.0;
}
// -------------------------------------------------------------
// Temperatura de la CPU: el kernel la publica en milesimas de grado.
static double leer_temperatura(void) {
    FILE *f = fopen("/sys/class/thermal/thermal_zone0/temp", "r");
    if (!f) return NAN;
    long milic;
    int ok = fscanf(f, "%ld", &milic) == 1;
    fclose(f);
    return ok ? milic / 1000.0 : NAN;
}
// -------------------------------------------------------------
// Solo sysfs, sin lanzar procesos: el hilo del dashboard atiende los sockets del video.
static int leer_throttled(void) {
    FILE *f = fopen("/sys/devices/platform/soc/soc:firmware/get_throttled", "r");
    if (!f) return -1;
    char b[32];
    char *fin = NULL;
    unsigned long v = 0;
    if (fgets(b, sizeof b, f)) v = strtoul(b, &fin, 16);
    fclose(f);
    return (fin && fin != b) ? (int)v : -1;
}
// -------------------------------------------------------------
void salud_leer(MedidorSalud *m, Salud *s) {
    leer_cpu(m, s);
    leer_memoria(s);
    s->temp_c = leer_temperatura();
    s->throttled = leer_throttled();
}

#endif
// -------------------------------------------------------------
// Escribe un numero en formato JSON. JSON no admite NaN ni infinito, asi que esos valores
// (por ejemplo, la temperatura en Windows) se escriben como null.
static void real_json(char *dst, size_t cap, double v) {
    if (isfinite(v)) snprintf(dst, cap, "%.6g", v);
    else snprintf(dst, cap, "null");
}
// -------------------------------------------------------------
// Arma el texto JSON con toda la salud, para enviarlo al navegador. Devuelve el largo
// escrito, o -1 si no cupo en dst.
int salud_json(const Salud *s, char *dst, size_t cap) {
    if (cap == 0) return -1;
    size_t n = 0;
    int w;
    char b[40];
// AGREGAR es una macro (un "copiar y pegar" que hace el preprocesador): agrega texto al final
// de dst y, si no cabe, deja dst vacio y sale de la funcion con -1. El do { ... } while (0)
// es el truco habitual para que una macro de varias lineas se comporte como una sola
// instruccion. Se borra con #undef al terminar la funcion.
#define AGREGAR(...)                                          \
    do {                                                      \
        w = snprintf(dst + n, cap - n, __VA_ARGS__);          \
        if (w < 0 || (size_t)w >= cap - n) {                  \
            dst[0] = '\0';                                    \
            return -1;                                        \
        }                                                     \
        n += (size_t)w;                                       \
    } while (0)
    int nn = s->n_nucleos < 0 ? 0 : s->n_nucleos > SALUD_NUCLEOS_MAX ? SALUD_NUCLEOS_MAX : s->n_nucleos;
    AGREGAR("{\"n_nucleos\":%d,\"cpu\":[", nn);
    for (int i = 0; i < nn; i++) {
        real_json(b, sizeof b, s->cpu[i]);
        AGREGAR("%s%s", i ? "," : "", b);
    }
    AGREGAR("],\"mem_usada_mb\":");
    real_json(b, sizeof b, s->mem_usada_mb);
    AGREGAR("%s,\"mem_total_mb\":", b);
    real_json(b, sizeof b, s->mem_total_mb);
    AGREGAR("%s,\"temp_c\":", b);
    real_json(b, sizeof b, s->temp_c);
    AGREGAR("%s,\"throttled\":", b);
    if (s->throttled < 0) AGREGAR("null}");
    else AGREGAR("%d}", s->throttled);
#undef AGREGAR
    return (int)n;
}

// ==========================================================================================
// Servidor (antes servidor.c):
// dashboard_sencillo.pdf, seccion "El servidor: descartar, nunca encolar" (y, para las rutas,
// "Lo que viaja por la red" y "Los pedidos de la pagina").
// Servidor web del dashboard (ver la seccion "Servidor" de dashboard.h, que explica la politica de "descartar, nunca
// encolar"). Atiende al navegador: le entrega la pagina, el video en vivo, los eventos con los
// datos del lazo y recibe sus pedidos (nivel, recuadro, comandos, ajustes, reinicios). Todo
// corre en un solo hilo y sin esperas: en cada vuelta se revisa que sockets tienen algo que leer
// o espacio para escribir, y se avanza un poco en cada uno.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>


// "Colas cortas tambien en el sistema".
#define SNDBUF_CLIENTE (64 * 1024) // cola de envio del kernel por cliente
#define PETICION_MAX 2048 // una peticion sin terminar mas larga se cierra
// "Cuantos a la vez". Conexiones que aun no son streams (peticion en curso o respuesta unica). Si se agotan, la
// peticion ociosa mas antigua cede su lugar (o, si no hay, la respuesta mas antigua): asi las
// que el navegador abre por adelantado y nunca usa no bloquean a las nuevas.
#define CONEXIONES_EXTRA 8
// -------------------------------------------------------------
// Trama compartida entre clientes, con cuenta de referencias: un cuadro se copia una sola vez.
typedef enum { TRAMA_OTRA = 0, TRAMA_CUADRO, TRAMA_EVENTO } ClaseTrama;
typedef struct {
    // Una trama es un bloque de bytes listo para enviar (un cuadro de video, un evento, una
    // respuesta). "refs" cuenta cuantos clientes la estan usando: el mismo cuadro se manda a todos
    // sin copiarlo, y se libera cuando el ultimo termina. "d[]" (arreglo sin tamano al final) es
    // un "miembro flexible" de C: los datos van pegados a la estructura en un solo malloc.
    int refs;
    ClaseTrama clase;
    size_t n;
    uint8_t d[];
} Trama;
// -------------------------------------------------------------
// Conexion con un navegador (peticion en curso, respuesta unica o stream):
typedef enum { CX_LIBRE = 0, CX_PETICION, CX_RESPUESTA, CX_VIDEO, CX_EVENTOS } TipoConexion;

typedef struct {
    Sock s;
    TipoConexion tipo;
    double t_inicio;      // instante de aceptacion (reloj_pc_ms): orden para ceder el lugar
    char pet[PETICION_MAX];
    size_t n_pet;
    Trama *en_curso;      // a medio enviar; nunca se interrumpe
    size_t enviados;      // bytes de en_curso ya entregados al kernel
    Trama *siguiente;     // la proxima; publicar la reemplaza
} Conexion;
// -------------------------------------------------------------
// Estado completo del servidor:
struct Servidor {
    Sock escucha;
    int clientes_max;     // streams simultaneos de cada tipo (video, eventos)
    int n_cx;
    Conexion *cx;
    Trama *pagina;        // respuesta completa de GET /, compartida
    int nivel, bloqueado;
    int nivel_pedido, hay_pedido;
    Trama *sistema;       // respuesta de GET /sistema; NULL hasta que el lazo la fija
    char ruta_ajustes[256];
    AccionServidor accion;
    int seleccion[4], hay_seleccion;
    int comando;          // COMANDO_*: ultimo pedido de POST /comando, sin consumir
    EstadisticasServidor est;
    int progreso;         // la vuelta actual de servidor_atender leyo, envio, acepto o cerro
};
// -------------------------------------------------------------
// Tramas:
// "El servidor: descartar, nunca encolar", parrafo "Un cuadro, una copia".
// -------------------------------------------------------------
// Reserva una trama de n bytes con una referencia (la de quien la crea).
static Trama *trama_nueva(size_t n, ClaseTrama clase) {
    Trama *t = malloc(sizeof *t + n);
    if (!t) return NULL;
    t->refs = 1;
    t->clase = clase;
    t->n = n;
    return t;
}
// -------------------------------------------------------------
// Suelta una referencia; la ultima en soltarse libera la memoria.
static void trama_soltar(Trama *t) {
    if (t && --t->refs == 0) free(t);
}
// -------------------------------------------------------------
// Respuesta HTTP completa (cabecera y cuerpo) en una trama.
static Trama *trama_respuesta(int codigo, const char *tipo, const void *cuerpo, size_t n) {
    char cab[256];
    int nc = http_cabecera(cab, sizeof cab, codigo, tipo, (long)n);
    if (nc < 0) return NULL;
    Trama *t = trama_nueva((size_t)nc + n, TRAMA_OTRA);
    if (!t) return NULL;
    memcpy(t->d, cab, (size_t)nc);
    if (n) memcpy(t->d + nc, cuerpo, n);
    return t;
}
// -------------------------------------------------------------
// Conexiones:
// "El servidor: descartar, nunca encolar", parrafos "Una trama en curso y una siguiente" y
// "Cuantos a la vez".
// Cierra la conexion y suelta sus tramas pendientes; el lugar queda libre para otra.
static void cx_cerrar(Conexion *c) {
    red_cerrar(c->s);
    trama_soltar(c->en_curso);
    trama_soltar(c->siguiente);
    c->s = SOCK_NULO;
    c->tipo = CX_LIBRE;
    c->n_pet = 0;
    c->en_curso = c->siguiente = NULL;
    c->enviados = 0;
}
// -------------------------------------------------------------
// Cuantas conexiones abiertas hay de un tipo (por ejemplo, clientes de video).
static int contar(const Servidor *s, TipoConexion tipo) {
    int n = 0;
    for (int i = 0; i < s->n_cx; i++) n += s->cx[i].tipo == tipo;
    return n;
}
// -------------------------------------------------------------
// Lo que guarda el servidor para un cliente (lo que falta de en curso mas la siguiente) y,
// aparte, la cola del kernel cuando el sistema la informa.
static void actualizar_cola_max(Servidor *s) {
    for (int i = 0; i < s->n_cx; i++) {
        const Conexion *c = &s->cx[i];
        if (c->tipo == CX_LIBRE) continue;
        long n = 0;
        if (c->en_curso) n += (long)(c->en_curso->n - c->enviados);
        if (c->siguiente) n += (long)c->siguiente->n;
        if (n > s->est.cola_max_bytes) s->est.cola_max_bytes = n;
        long k = red_cola_envio(c->s);
        if (k > s->est.cola_kernel_max_bytes) s->est.cola_kernel_max_bytes = k;
    }
}
// -------------------------------------------------------------
// Entrega t a c. Reemplaza la trama sin empezar: la en curso si es de la misma clase y aun no
// salio ningun byte (la cabecera HTTP del stream no se pisa), si no la siguiente. La
// reemplazada se cuenta en *descartados. Con en curso sin empezar, la siguiente esta vacia.
static void encolar(Conexion *c, Trama *t, long *descartados) {
    t->refs++;
    if (!c->en_curso) {
        c->en_curso = t;
        c->enviados = 0;
        return;
    }
    Trama **destino = (c->enviados == 0 && c->en_curso->clase == t->clase) ? &c->en_curso
                                                                            : &c->siguiente;
    if (*destino) {
        trama_soltar(*destino);
        if (descartados) (*descartados)++;
    }
    *destino = t;
}
// -------------------------------------------------------------
// Respuesta unica: se envia y despues se cierra la conexion.
static void responder(Conexion *c, Trama *t) {
    if (!t) {
        cx_cerrar(c);
        return;
    }
    c->tipo = CX_RESPUESTA;
    encolar(c, t, NULL);
    trama_soltar(t);
}
// -------------------------------------------------------------
// Respuesta corta en JSON con el nivel vigente (la usa POST /nivel).
static void responder_json(Conexion *c, int codigo, int nivel) {
    char cuerpo[32];
    int n = snprintf(cuerpo, sizeof cuerpo, "{\"nivel\":%d}", nivel);
    responder(c, trama_respuesta(codigo, "application/json", cuerpo, (size_t)n));
}
// -------------------------------------------------------------
// Convierte la conexion en un "stream": una respuesta que nunca termina, por la que se van
// mandando cuadros (video) o eventos. Si ya hay demasiados clientes de ese tipo, responde
// 503 ("servicio no disponible").
static void abrir_stream(Servidor *s, Conexion *c, TipoConexion tipo, const char *contenido) {
    if (contar(s, tipo) >= s->clientes_max) {
        static const char cuerpo[] = "demasiados clientes\n";
        responder(c, trama_respuesta(503, "text/plain", cuerpo, sizeof cuerpo - 1));
        return;
    }
    char cab[256];
    int nc = http_cabecera(cab, sizeof cab, 200, contenido, -1);
    Trama *t = nc > 0 ? trama_nueva((size_t)nc, TRAMA_OTRA) : NULL;
    if (!t) {
        cx_cerrar(c);
        return;
    }
    memcpy(t->d, cab, (size_t)nc);
    c->tipo = tipo;
    encolar(c, t, NULL);
    trama_soltar(t);
}
// -------------------------------------------------------------
// Los pedidos de la pagina:
// Seccion "Los pedidos de la pagina": se revisan, se anotan en el Servidor y se responde; el
// lazo los lee con servidor_*_pedida (por el publicador). Van antes de procesar, que los usa.
// POST /nivel: el navegador pide cambiar el nivel de operacion. Solo se anota el pedido; el
// lazo lo lee con servidor_nivel_pedido y decide. Si el nivel esta bloqueado responde 409 (es el
// unico POST que mira el candado: la parada y los reinicios valen tambien en el nivel 4).
static void pedir_nivel(Servidor *s, Conexion *c, const char *cuerpo, size_t n) {
    if (s->bloqueado) {
        responder_json(c, 409, s->nivel);
        return;
    }
    // Un digito 0..3, admitiendo espacios o un fin de linea detras.
    int valido = n >= 1 && cuerpo[0] >= '0' && cuerpo[0] <= '3';
    for (size_t i = 1; valido && i < n; i++)
        valido = cuerpo[i] == ' ' || cuerpo[i] == '\r' || cuerpo[i] == '\n' || cuerpo[i] == '\t';
    if (!valido) {
        responder_json(c, 400, s->nivel);
        return;
    }
    s->nivel_pedido = cuerpo[0] - '0';
    s->hay_pedido = 1;
    responder_json(c, 200, s->nivel_pedido);
}
// -------------------------------------------------------------
// 1 si la linea [a, a+n) es una clave de la lista blanca, "=" y un valor de caracteres seguros
// (letras, digitos, espacio y _.,+-); sin comillas ni saltos que puedan romper el .ini.
static int linea_ajuste_valida(const char *a, size_t n) {
    const char *igual = memchr(a, '=', n);
    if (!igual) return 0;
    size_t nk = (size_t)(igual - a);
    int conocida = 0;
    for (int i = 0; PARAMS_CLAVES_AJUSTE[i]; i++)
        conocida |= strlen(PARAMS_CLAVES_AJUSTE[i]) == nk && memcmp(PARAMS_CLAVES_AJUSTE[i], a, nk) == 0;
    if (!conocida || igual + 1 == a + n) return 0;
    for (const char *v = igual + 1; v < a + n; v++)
        if (!((*v >= 'a' && *v <= 'z') || (*v >= 'A' && *v <= 'Z') || (*v >= '0' && *v <= '9') ||
              strchr(" _.,+-", *v)))
            return 0;
    return 1;
}
// -------------------------------------------------------------
// POST /ajustes: valida todas las lineas y, solo si todas valen, escribe el archivo entero de
// una vez (temporal + rename: un corte de luz deja el archivo viejo o el nuevo, nunca uno a medias).
static void guardar_ajustes(Servidor *s, Conexion *c, const char *cuerpo, size_t n) {
    static const char malo[] = "ajuste invalido\n", fallo[] = "no se pudo escribir\n", ok[] = "ok\n";
    for (size_t i = 0; i < n;) {
        size_t j = i;
        while (j < n && cuerpo[j] != '\n') j++;
        size_t fin = j > i && cuerpo[j - 1] == '\r' ? j - 1 : j;
        if (fin > i && !linea_ajuste_valida(cuerpo + i, fin - i)) {
            responder(c, trama_respuesta(400, "text/plain", malo, sizeof malo - 1));
            return;
        }
        i = j + 1;
    }
    char tmp[sizeof s->ruta_ajustes + 8];
    snprintf(tmp, sizeof tmp, "%s.tmp", s->ruta_ajustes);
    FILE *f = fopen(tmp, "wb");
    int bien = f && fwrite(cuerpo, 1, n, f) == n && fflush(f) == 0;
    if (f && fclose(f) != 0) bien = 0;
#ifdef _WIN32
    remove(s->ruta_ajustes);  // en Windows rename no reemplaza; en Linux si, y de forma atomica
#endif
    if (!bien || rename(tmp, s->ruta_ajustes) != 0) {
        responder(c, trama_respuesta(500, "text/plain", fallo, sizeof fallo - 1));
        return;
    }
    s->accion = ACCION_REINICIAR_PROGRAMA;
    responder(c, trama_respuesta(200, "text/plain", ok, sizeof ok - 1));
}
// -------------------------------------------------------------
// POST /reiniciar: cuerpo "programa", "pi", "nivel4" o "apagar" (AccionServidor, dashboard.h).
static void pedir_reinicio(Servidor *s, Conexion *c, const char *cuerpo, size_t n) {
    static const char malo[] = "programa, pi, apagar o nivel4\n", ok[] = "ok\n";
    while (n && (cuerpo[n - 1] == '\n' || cuerpo[n - 1] == '\r' || cuerpo[n - 1] == ' ')) n--;
    if (n == 8 && memcmp(cuerpo, "programa", 8) == 0) s->accion = ACCION_REINICIAR_PROGRAMA;
    else if (n == 2 && memcmp(cuerpo, "pi", 2) == 0) s->accion = ACCION_REINICIAR_PI;
    else if (n == 6 && memcmp(cuerpo, "nivel4", 6) == 0) s->accion = ACCION_NIVEL4;
    else if (n == 6 && memcmp(cuerpo, "apagar", 6) == 0) s->accion = ACCION_APAGAR_PI;
    else {
        responder(c, trama_respuesta(400, "text/plain", malo, sizeof malo - 1));
        return;
    }
    responder(c, trama_respuesta(200, "text/plain", ok, sizeof ok - 1));
}
// -------------------------------------------------------------
// POST /seleccion: cuatro enteros "x y ancho alto" separados por espacios.
static void pedir_seleccion(Servidor *s, Conexion *c, const char *cuerpo, size_t n) {
    static const char malo[] = "x y ancho alto\n", ok[] = "ok\n";
    char txt[64];
    int r[4], fin = 0;
    const size_t m = n < sizeof txt - 1 ? n : sizeof txt - 1;
    memcpy(txt, cuerpo, m);
    txt[m] = '\0';
    int valido = n < sizeof txt && sscanf(txt, "%d %d %d %d %n", &r[0], &r[1], &r[2], &r[3], &fin) == 4 &&
                 txt[fin] == '\0';
    for (int i = 0; valido && i < 4; i++)
        valido = r[i] >= 0 && r[i] <= 65535;
    if (!valido || r[2] == 0 || r[3] == 0) {
        responder(c, trama_respuesta(400, "text/plain", malo, sizeof malo - 1));
        return;
    }
    memcpy(s->seleccion, r, sizeof r);
    s->hay_seleccion = 1;
    responder(c, trama_respuesta(200, "text/plain", ok, sizeof ok - 1));
}
// -------------------------------------------------------------
// POST /comando: "parar", "reiniciar", "olvidar" o "cero" (ver dashboard.h).
static void pedir_comando(Servidor *s, Conexion *c, const char *cuerpo, size_t n) {
    static const char malo[] = "parar, reiniciar, olvidar o cero\n", ok[] = "ok\n";
    static const char *const palabras[] = {"parar", "reiniciar", "olvidar", "cero"};
    while (n && (cuerpo[n - 1] == '\n' || cuerpo[n - 1] == '\r' || cuerpo[n - 1] == ' ')) n--;
    for (int i = 0; i < 4; i++)
        if (n == strlen(palabras[i]) && memcmp(cuerpo, palabras[i], n) == 0) {
            s->comando = COMANDO_PARAR + i;
            responder(c, trama_respuesta(200, "text/plain", ok, sizeof ok - 1));
            return;
        }
    responder(c, trama_respuesta(400, "text/plain", malo, sizeof malo - 1));
}
// -------------------------------------------------------------
// Lo que viaja por la red:
// Seccion "Lo que viaja por la red" (rutas) y "El servidor: descartar, nunca encolar",
// parrafo "Sin esperas" (leer y enviar sin bloquear).
// Atiende una peticion completa segun su ruta (ver la lista de rutas en dashboard.h). Lo que
// venga despues de "?" en la ruta se ignora (el navegador lo usa para evitar su cache).
static void procesar(Servidor *s, Conexion *c, const Peticion *p) {
    char ruta[sizeof p->ruta];
    strcpy(ruta, p->ruta);
    char *q = strchr(ruta, '?');
    if (q) *q = '\0';
    int get = strcmp(p->metodo, "GET") == 0, post = strcmp(p->metodo, "POST") == 0;

    if (get && strcmp(ruta, "/") == 0) {
        s->pagina->refs++;
        responder(c, s->pagina);
    } else if (get && strcmp(ruta, "/video") == 0) {
        abrir_stream(s, c, CX_VIDEO, "application/octet-stream");
    } else if (get && strcmp(ruta, "/eventos") == 0) {
        abrir_stream(s, c, CX_EVENTOS, "text/event-stream");
    } else if (get && strcmp(ruta, "/hora") == 0) {
        char cuerpo[48];
        int n = snprintf(cuerpo, sizeof cuerpo, "{\"t_ms\":%.3f}", reloj_pc_ms());
        responder(c, trama_respuesta(200, "application/json", cuerpo, (size_t)n));
    } else if (post && strcmp(ruta, "/nivel") == 0) {
        pedir_nivel(s, c, c->pet + p->largo_cabecera, p->largo_cuerpo);
    } else if (get && strcmp(ruta, "/sistema") == 0 && s->sistema) {
        s->sistema->refs++;
        responder(c, s->sistema);
    } else if (post && strcmp(ruta, "/ajustes") == 0) {
        guardar_ajustes(s, c, c->pet + p->largo_cabecera, p->largo_cuerpo);
    } else if (post && strcmp(ruta, "/comando") == 0) {
        pedir_comando(s, c, c->pet + p->largo_cabecera, p->largo_cuerpo);
    } else if (post && strcmp(ruta, "/seleccion") == 0) {
        pedir_seleccion(s, c, c->pet + p->largo_cabecera, p->largo_cuerpo);
    } else if (post && strcmp(ruta, "/reiniciar") == 0) {
        pedir_reinicio(s, c, c->pet + p->largo_cabecera, p->largo_cuerpo);
    } else {
        static const char cuerpo[] = "no encontrado\n";
        responder(c, trama_respuesta(404, "text/plain", cuerpo, sizeof cuerpo - 1));
    }
}
// -------------------------------------------------------------
// Lee lo disponible. Mientras la peticion no esta completa la acumula y, al completarse, la
// atiende; despues de eso, lo que llegue se descarta. Devuelve 0 si el cliente cerro, fallo
// o mando una peticion demasiado larga (ya cerrado aqui).
static int leer(Servidor *s, Conexion *c) {
    for (;;) {
        if (c->tipo != CX_PETICION) {
            char basura[512];
            long r = red_recibir(c->s, basura, sizeof basura);
            if (r != 0) s->progreso = 1;
            if (r < 0) {
                cx_cerrar(c);
                return 0;
            }
            if (r == 0) return 1;
            continue;
        }
        if (c->n_pet == PETICION_MAX) {
            cx_cerrar(c);
            return 0;
        }
        long r = red_recibir(c->s, c->pet + c->n_pet, PETICION_MAX - c->n_pet);
        if (r != 0) s->progreso = 1;
        if (r < 0) {
            cx_cerrar(c);
            return 0;
        }
        if (r == 0) return 1;
        c->n_pet += (size_t)r;
        Peticion p;
        ResultadoHttp h = http_analizar(c->pet, c->n_pet, &p);
        if (h == HTTP_MAL) {
            static const char cuerpo[] = "peticion invalida\n";
            responder(c, trama_respuesta(400, "text/plain", cuerpo, sizeof cuerpo - 1));
        } else if (h == HTTP_LISTA && c->n_pet >= p.largo_cabecera + p.largo_cuerpo) {
            procesar(s, c, &p);
        } else if (h == HTTP_LISTA && p.largo_cabecera + p.largo_cuerpo > PETICION_MAX) {
            cx_cerrar(c);
            return 0;
        }
        // Atendida la peticion, lo que siga (incluido un cierre) se ve en la proxima vuelta:
        // asi la respuesta alcanza a salir si el cliente solo cerro su lado de escritura.
        if (c->tipo != CX_PETICION) return 1;
    }
}
// -------------------------------------------------------------
// Envia lo que quepa sin bloquear. Al terminar la trama en curso pasa a la siguiente; una
// respuesta unica ya enviada se cierra.
static void enviar(Servidor *s, Conexion *c) {
    while (c->en_curso) {
        Trama *t = c->en_curso;
        long r = red_enviar(c->s, t->d + c->enviados, t->n - c->enviados);
        if (r != 0) s->progreso = 1;
        if (r < 0) {
            cx_cerrar(c);
            return;
        }
        if (r == 0) return;
        c->enviados += (size_t)r;
        if (c->enviados < t->n) continue;
        if (t->clase == TRAMA_CUADRO) s->est.cuadros_enviados++;
        trama_soltar(t);
        c->en_curso = c->siguiente;
        c->siguiente = NULL;
        c->enviados = 0;
    }
    if (c->tipo == CX_RESPUESTA) cx_cerrar(c);
}
// -------------------------------------------------------------
// Conexiones nuevas:
// "El servidor: descartar, nunca encolar", parrafo "Cuantos a la vez": lugares de paso.
// La conexion mas antigua del tipo dado, o -1.
static int mas_antigua(const Servidor *s, TipoConexion tipo) {
    int viejo = -1;
    for (int i = 0; i < s->n_cx; i++)
        if (s->cx[i].tipo == tipo && (viejo < 0 || s->cx[i].t_inicio < s->cx[viejo].t_inicio))
            viejo = i;
    return viejo;
}
// -------------------------------------------------------------
// Lugar para una conexion ya aceptada: uno libre o, si no hay, el de la peticion ociosa mas
// antigua y, en ultimo caso, el de la respuesta en curso mas antigua, que se cierran. -1 si
// todos son streams (no ocurre: hay CONEXIONES_EXTRA lugares por sobre los streams).
static int lugar_libre(Servidor *s) {
    for (int i = 0; i < s->n_cx; i++)
        if (s->cx[i].tipo == CX_LIBRE) return i;
    int i = mas_antigua(s, CX_PETICION);
    if (i < 0) i = mas_antigua(s, CX_RESPUESTA);
    if (i >= 0) cx_cerrar(&s->cx[i]);
    return i;
}
// -------------------------------------------------------------
// Acepta las conexiones nuevas que esten esperando y les asigna un lugar.
static void aceptar(Servidor *s) {
    for (;;) {
        Sock n = red_aceptar(s->escucha);
        if (n == SOCK_NULO) return;
        s->progreso = 1;
        int i = lugar_libre(s);
        if (i < 0) {
            red_cerrar(n);
            return;
        }
        Conexion *c = &s->cx[i];
        red_fijar_sndbuf(n, SNDBUF_CLIENTE);
        c->s = n;
        c->tipo = CX_PETICION;
        c->t_inicio = reloj_pc_ms();
        c->n_pet = 0;
        // La peticion suele llegar junto con la conexion: se atiende en esta misma vuelta.
        if (leer(s, c) && c->en_curso) enviar(s, c);
    }
}
// -------------------------------------------------------------
// Interfaz ("El servidor: descartar, nunca encolar"):
// -------------------------------------------------------------
// Crea el servidor: abre el puerto de escucha y prepara la pagina (que ya viene embebida en
// el programa como un arreglo de bytes). Devuelve NULL si no pudo abrir el puerto.
Servidor *servidor_crear(const ParamsDashboard *p, const uint8_t *pagina, size_t n_pagina) {
    if (p->puerto < 1 || p->puerto > 65535) {
        fprintf(stderr, "dashboard: puerto %d fuera de 1..65535\n", p->puerto);
        return NULL;
    }
    if (p->clientes_max < 1 || p->clientes_max > SERVIDOR_CLIENTES_TOPE) {
        fprintf(stderr, "dashboard: clientes_max %d fuera de 1..%d\n", p->clientes_max,
                SERVIDOR_CLIENTES_TOPE);
        return NULL;
    }
    if (p->formato != VIDEO_MJPEG) {
        fprintf(stderr, "dashboard: formato de video no implementado (solo mjpeg)\n");
        return NULL;
    }
    if (!red_iniciar()) {
        fprintf(stderr, "dashboard: no se pudo iniciar la red\n");
        return NULL;
    }
    Servidor *s = calloc(1, sizeof *s);
    if (s) {
        s->n_cx = 2 * p->clientes_max + CONEXIONES_EXTRA;
        s->cx = calloc((size_t)s->n_cx, sizeof *s->cx);
        s->pagina = trama_respuesta(200, "text/html; charset=utf-8", pagina, n_pagina);
        snprintf(s->ruta_ajustes, sizeof s->ruta_ajustes, "%s", p->ajustes);
        s->escucha = red_escuchar(p->escucha, p->puerto);
    }
    if (!s || !s->cx || !s->pagina || s->escucha == SOCK_NULO) {
        if (s && s->escucha == SOCK_NULO)
            fprintf(stderr, "dashboard: no se pudo escuchar en %s:%d (puerto ocupado?)\n",
                    p->escucha, p->puerto);
        if (s) {
            free(s->cx);
            trama_soltar(s->pagina);
            red_cerrar(s->escucha);
            free(s);
        }
        red_terminar();
        return NULL;
    }
    for (int i = 0; i < s->n_cx; i++) s->cx[i].s = SOCK_NULO;
    s->clientes_max = p->clientes_max;
    s->est.cola_kernel_max_bytes = -1;
    return s;
}
// -------------------------------------------------------------
// Cierra todas las conexiones y libera el servidor.
void servidor_destruir(Servidor *s) {
    if (!s) return;
    for (int i = 0; i < s->n_cx; i++)
        if (s->cx[i].tipo != CX_LIBRE) cx_cerrar(&s->cx[i]);
    red_cerrar(s->escucha);
    trama_soltar(s->pagina);
    if (s->sistema) trama_soltar(s->sistema);
    free(s->cx);
    free(s);
    red_terminar();
}
// -------------------------------------------------------------
// Una vuelta del servidor: espera como maximo espera_ms a que algun socket este listo y
// avanza en cada uno (leer peticiones, enviar lo pendiente, aceptar conexiones nuevas).
// Devuelve 1 si hubo progreso.
int servidor_atender(Servidor *s, int espera_ms) {
    SockEspera v[RED_ESPERA_MAX];
    int idx[RED_ESPERA_MAX];
    int nv = 0;
    v[nv] = (SockEspera){ s->escucha, 1, 0, 0, 0, 0 };
    idx[nv++] = -1;
    for (int i = 0; i < s->n_cx; i++) {
        Conexion *c = &s->cx[i];
        if (c->tipo == CX_LIBRE) continue;
        // Escribir solo si hay algo que enviar; leer siempre, para notar el cierre.
        v[nv] = (SockEspera){ c->s, 1, c->en_curso != NULL, 0, 0, 0 };
        idx[nv++] = i;
    }
    s->progreso = 0;
    if (red_esperar(v, nv, espera_ms) <= 0) {
        actualizar_cola_max(s);
        return 0;
    }
    // Primero los clientes ya conocidos (aceptar puede reciclar un lugar de la lista).
    for (int k = 1; k < nv; k++) {
        Conexion *c = &s->cx[idx[k]];
        int era_peticion = c->tipo == CX_PETICION;
        if (v[k].puede_leer || v[k].error) {
            if (!leer(s, c)) continue;
            if (v[k].error) {
                cx_cerrar(c);
                s->progreso = 1;
                continue;
            }
        }
        // Una peticion recien atendida intenta enviar su respuesta en esta misma vuelta.
        if (c->en_curso && (v[k].puede_escribir || era_peticion)) enviar(s, c);
    }
    if (v[0].puede_leer) aceptar(s);
    actualizar_cola_max(s);
    return s->progreso;
}
// -------------------------------------------------------------
// Contadores del servidor (clientes, cuadros descartados, cola maxima), para el evento de los
// paneles (publicador.cpp, panel Latencia de la pagina).
void servidor_estadisticas(const Servidor *s, EstadisticasServidor *e) {
    *e = s->est;
    e->clientes_video = contar(s, CX_VIDEO);
    e->clientes_eventos = contar(s, CX_EVENTOS);
}
// -------------------------------------------------------------
// "Lo que viaja por la red": publicar cuadros (con su cabecera TRT1) y eventos, y /sistema.
// -------------------------------------------------------------
// Cabecera de 12 bytes de cada cuadro del stream de video: la marca "TRT1", el largo de los
// metadatos y el largo del JPEG, en 4 bytes cada uno con el byte menos significativo primero.
// Con eso el navegador sabe donde termina cada parte.
size_t trama_video_cabecera(uint8_t dst[12], uint32_t n_meta, uint32_t n_jpeg) {
    memcpy(dst, "TRT1", 4);
    for (int i = 0; i < 4; i++) {
        dst[4 + i] = (uint8_t)(n_meta >> (8 * i));
        dst[8 + i] = (uint8_t)(n_jpeg >> (8 * i));
    }
    return 12;
}

// Publica un cuadro de video (metadatos + JPEG) a todos los clientes de video. Se arma una
// sola trama y cada cliente recibe una referencia a ella.
void servidor_publicar_cuadro(Servidor *s, const char *meta, uint32_t n_meta, const uint8_t *jpeg,
                              uint32_t n_jpeg) {
    if (contar(s, CX_VIDEO) == 0) return;
    Trama *t = trama_nueva(12 + (size_t)n_meta + n_jpeg, TRAMA_CUADRO);
    if (!t) return;
    trama_video_cabecera(t->d, n_meta, n_jpeg);
    memcpy(t->d + 12, meta, n_meta);
    memcpy(t->d + 12 + n_meta, jpeg, n_jpeg);
    for (int i = 0; i < s->n_cx; i++)
        if (s->cx[i].tipo == CX_VIDEO) encolar(&s->cx[i], t, &s->est.cuadros_descartados);
    trama_soltar(t);
    actualizar_cola_max(s);
}
// -------------------------------------------------------------
// Publica un evento (texto JSON) a todos los clientes de eventos, en el formato SSE
// ("data: ...\n\n") que el navegador lee con EventSource.
void servidor_publicar_evento(Servidor *s, const char *json, size_t n) {
    if (contar(s, CX_EVENTOS) == 0) return;
    static const char ini[] = "data: ", fin[] = "\n\n";
    const size_t ni = sizeof ini - 1, nf = sizeof fin - 1;
    Trama *t = trama_nueva(ni + n + nf, TRAMA_EVENTO);
    if (!t) return;
    memcpy(t->d, ini, ni);
    for (size_t i = 0; i < n; i++)
        t->d[ni + i] = (json[i] == '\n' || json[i] == '\r') ? ' ' : (uint8_t)json[i];
    memcpy(t->d + ni + n, fin, nf);
    for (int i = 0; i < s->n_cx; i++)
        if (s->cx[i].tipo == CX_EVENTOS) encolar(&s->cx[i], t, &s->est.eventos_descartados);
    trama_soltar(t);
    actualizar_cola_max(s);
}
// -------------------------------------------------------------
// El lazo fija el JSON de GET /sistema (una vez, al arrancar).
void servidor_fijar_sistema(Servidor *s, const char *json, size_t n) {
    Trama *t = trama_respuesta(200, "application/json", json, n);
    if (!t) return;
    if (s->sistema) trama_soltar(s->sistema);
    s->sistema = t;
}
// -------------------------------------------------------------
// "Los pedidos de la pagina": nivel vigente y pedidos que consume el lazo.
// -------------------------------------------------------------
// El lazo informa el nivel vigente y si esta bloqueado, para responder a la pagina.
void servidor_fijar_nivel(Servidor *s, int nivel, int bloqueado) {
    s->nivel = nivel;
    s->bloqueado = bloqueado;
}
// -------------------------------------------------------------
// Devuelve 1 (y el nivel) si la pagina pidio un cambio desde la ultima consulta.
int servidor_nivel_pedido(Servidor *s, int *nivel) {
    if (!s->hay_pedido) return 0;
    s->hay_pedido = 0;
    *nivel = s->nivel_pedido;
    return 1;
}
// -------------------------------------------------------------
// Devuelve la ultima accion pedida por la pagina y la consume.
AccionServidor servidor_accion_pedida(Servidor *s) {
    AccionServidor a = s->accion;
    s->accion = ACCION_NINGUNA;
    return a;
}
// -------------------------------------------------------------
// Devuelve el ultimo recuadro pedido por la pagina y lo consume.
int servidor_seleccion_pedida(Servidor *s, int r[4]) {
    if (!s->hay_seleccion) return 0;
    s->hay_seleccion = 0;
    memcpy(r, s->seleccion, sizeof s->seleccion);
    return 1;
}
// -------------------------------------------------------------
// Devuelve el ultimo comando pedido por la pagina y lo consume.
int servidor_comando_pedido(Servidor *s) {
    const int p = s->comando;
    s->comando = COMANDO_NINGUNO;
    return p;
}

// ==========================================================================================
// Datos de un cuadro (antes datos_cuadro.c):
// dashboard_sencillo.pdf, seccion "Los datos de un cuadro".
// Datos de un cuadro para el dashboard (ver dashboard.h): todo lo que se sabe de un cuadro
// de video (deteccion, estimacion del EKF, plan del MPC, comunicacion, tiempos) se guarda en
// la estructura DatosCuadro y aqui se convierte a texto JSON para mandarlo al navegador.
// JSON es el formato de texto {"clave": valor, ...} que JavaScript entiende directamente.

#include <math.h>
#include <stdio.h>
#include <string.h>

// Escritor con largo acumulado: tras un desborde ya no escribe y deja ok = 0.
typedef struct {
    char *dst;
    size_t cap, n;
    int ok;
} Esc;
// -------------------------------------------------------------
// Agrega len bytes al final del texto. Si no caben, marca el escritor como fallido y, desde
// ahi, las demas escrituras no hacen nada (asi no hay que revisar cada llamada).
static void esc_crudo(Esc *e, const char *s, size_t len) {
    if (!e->ok) return;
    if (e->n + len + 1 > e->cap) {
        e->ok = 0;
        return;
    }
    memcpy(e->dst + e->n, s, len);
    e->n += len;
    e->dst[e->n] = '\0';
}
// -------------------------------------------------------------
// Variantes del escritor: texto, entero y real. Un real que no es finito (NaN = "no hay
// dato") se escribe como null, porque JSON no tiene NaN.
static void esc_txt(Esc *e, const char *s) { esc_crudo(e, s, strlen(s)); }
// -------------------------------------------------------------
static void esc_ent(Esc *e, long long v) {
    char b[32];
    int n = snprintf(b, sizeof b, "%lld", v);
    esc_crudo(e, b, (size_t)n);
}
// -------------------------------------------------------------
static void esc_real(Esc *e, double v) {
    if (!isfinite(v)) {
        esc_txt(e, "null");
        return;
    }
    char b[40];
    int n = snprintf(b, sizeof b, "%.6g", v);
    esc_crudo(e, b, (size_t)n);
}
// -------------------------------------------------------------
// Instante absoluto en ms desde el arranque: %.3f conserva el microsegundo con valores de
// hasta 1e15; mas alla (no es un instante real) se cae a %.6g para acotar el largo.
static void esc_tiempo(Esc *e, double v) {
    if (!isfinite(v)) {
        esc_txt(e, "null");
        return;
    }
    if (fabs(v) >= 1e15) {
        esc_real(e, v);
        return;
    }
    char b[40];
    int n = snprintf(b, sizeof b, "%.3f", v);
    esc_crudo(e, b, (size_t)n);
}
// -------------------------------------------------------------
// Cadena JSON con comillas; escapa comillas, barra y caracteres de control.
static void esc_cad(Esc *e, const char *s, size_t max) {
    esc_crudo(e, "\"", 1);
    for (size_t i = 0; i < max && s[i]; i++) {
        unsigned char c = (unsigned char)s[i];
        char b[8];
        if (c == '"' || c == '\\') {
            b[0] = '\\';
            b[1] = (char)c;
            esc_crudo(e, b, 2);
        } else if (c == '\n') {
            esc_txt(e, "\\n");
        } else if (c == '\r') {
            esc_txt(e, "\\r");
        } else if (c == '\t') {
            esc_txt(e, "\\t");
        } else if (c < 0x20) {
            int n = snprintf(b, sizeof b, "\\u%04x", c);
            esc_crudo(e, b, (size_t)n);
        } else {
            esc_crudo(e, (const char *)&c, 1);
        }
    }
    esc_crudo(e, "\"", 1);
}
// -------------------------------------------------------------
// Escribe ,"clave": antes de un valor. Las funciones k_* que siguen combinan la clave con su
// valor: k_ent (entero), k_real (real), k_cad (texto) y k_arr (arreglo de reales).
static void clave(Esc *e, const char *k) {
    esc_txt(e, ",\"");
    esc_txt(e, k);
    esc_txt(e, "\":");
}
// -------------------------------------------------------------
static void k_ent(Esc *e, const char *k, long long v) {
    clave(e, k);
    esc_ent(e, v);
}
// -------------------------------------------------------------
static void k_real(Esc *e, const char *k, double v) {
    clave(e, k);
    esc_real(e, v);
}
// -------------------------------------------------------------
static void k_cad(Esc *e, const char *k, const char *s, size_t max) {
    clave(e, k);
    esc_cad(e, s, max);
}
// -------------------------------------------------------------
static void k_arr(Esc *e, const char *k, const double *v, int n) {
    clave(e, k);
    esc_txt(e, "[");
    for (int i = 0; i < n; i++) {
        if (i) esc_txt(e, ",");
        esc_real(e, v[i]);
    }
    esc_txt(e, "]");
}
// -------------------------------------------------------------
// Deja un DatosCuadro "vacio": enteros en 0 y reales en NaN. NaN significa "este cuadro no
// tiene ese dato" (por ejemplo, sin deteccion no hay z), y el navegador lo recibe como null.
// El arreglo "reales" guarda las direcciones de los campos reales para ponerlos todos en NaN
// con un solo ciclo.
void datos_cuadro_vaciar(DatosCuadro *d) {
    memset(d, 0, sizeof *d);
    double *reales[] = {&d->t_captura_ms, &d->sigma, &d->confianza, &d->nis, &d->nis_ref, &d->chi2_puerta, &d->phi_k,
                        &d->ms_mpc, &d->ms_qp, &d->ms_plan, &d->ms_percepcion, &d->ms_ctl, &d->us_publicar, &d->edad_cert};
    for (size_t i = 0; i < sizeof reales / sizeof reales[0]; i++) *reales[i] = NAN;
    for (int i = 0; i < 2; i++) d->z[i] = d->s_hat[i] = d->s_obj[i] = d->centro[i] = NAN;
    for (int i = 0; i < 2; i++) d->esp_q[i] = d->esp_qd[i] = d->s_cert[i] = NAN;
    for (int i = 0; i < 4; i++) d->ventana[i] = d->S[i] = NAN;
    for (int i = 0; i < DC_HORIZONTE; i++) d->horizonte[i][0] = d->horizonte[i][1] = NAN;
}
// -------------------------------------------------------------
// Convierte el cuadro completo a JSON. Devuelve el largo escrito, o -1 si no cupo en dst.
// El orden de las claves no importa para el navegador, pero se agrupan por tema.
int datos_cuadro_json(const DatosCuadro *d, char *dst, size_t cap) {
    Esc e = {dst, cap, 0, cap > 0};
    esc_txt(&e, "{\"k\":");
    esc_ent(&e, d->k);
    clave(&e, "t_captura_ms");
    esc_tiempo(&e, d->t_captura_ms);
    k_ent(&e, "nivel", d->nivel);
    k_ent(&e, "bloqueado", d->bloqueado);
    k_cad(&e, "fuente", d->fuente, sizeof d->fuente);
    k_cad(&e, "perfil", d->perfil, sizeof d->perfil);
    k_cad(&e, "estado_perfil", d->estado_perfil, sizeof d->estado_perfil);

    k_ent(&e, "hay_z", d->hay_z);
    k_arr(&e, "z", d->z, 2);
    k_real(&e, "sigma", d->sigma);
    k_real(&e, "confianza", d->confianza);
    k_arr(&e, "ventana", d->ventana, 4);

    k_ent(&e, "ekf_activo", d->ekf_activo);
    k_ent(&e, "aceptada", d->aceptada);
    k_ent(&e, "dim_nis", d->dim_nis);
    k_arr(&e, "s_hat", d->s_hat, 2);
    k_arr(&e, "S", d->S, 4);
    k_real(&e, "nis", d->nis);
    k_real(&e, "nis_ref", d->nis_ref);
    k_real(&e, "chi2_puerta", d->chi2_puerta);
    k_real(&e, "phi_k", d->phi_k);
    k_ent(&e, "fallos_ekf", d->fallos_ekf);
    k_cad(&e, "modo_seg", d->modo_seg, sizeof d->modo_seg);
    k_arr(&e, "s_cert", d->s_cert, 2);
    k_real(&e, "edad_cert", d->edad_cert);

    k_ent(&e, "estado_qp", d->estado_qp);
    k_ent(&e, "qp_iter", d->qp_iter);
    k_ent(&e, "n_horizonte", d->n_horizonte);
    k_ent(&e, "recuperando", d->recuperando);
    k_real(&e, "ms_mpc", d->ms_mpc);
    k_real(&e, "ms_qp", d->ms_qp);
    clave(&e, "horizonte");
    esc_txt(&e, "[");
    int nh = d->n_horizonte < 0 ? 0 : d->n_horizonte > DC_HORIZONTE ? DC_HORIZONTE : d->n_horizonte;
    for (int i = 0; i < nh; i++) {
        if (i) esc_txt(&e, ",");
        esc_txt(&e, "[");
        esc_real(&e, d->horizonte[i][0]);
        esc_txt(&e, ",");
        esc_real(&e, d->horizonte[i][1]);
        esc_txt(&e, "]");
    }
    esc_txt(&e, "]");
    k_arr(&e, "s_obj", d->s_obj, 2);
    k_arr(&e, "centro", d->centro, 2);

    k_ent(&e, "bytes_plan", d->bytes_plan);
    k_ent(&e, "banderas_esp32", d->banderas_esp32);
    k_ent(&e, "esp_ok", d->esp_ok);
    k_arr(&e, "esp_q", d->esp_q, 2);
    k_arr(&e, "esp_qd", d->esp_qd, 2);

    k_real(&e, "ms_percepcion", d->ms_percepcion);
    k_real(&e, "ms_ctl", d->ms_ctl);
    k_real(&e, "ms_plan", d->ms_plan);
    k_real(&e, "us_publicar", d->us_publicar);
    esc_txt(&e, "}");
    if (!e.ok && cap > 0) dst[0] = '\0';
    return e.ok ? (int)e.n : -1;
}

// ==========================================================================================
// Datos desde la Torreta (antes registrar.c):
// Version reducida de Cadena::registrar (ver dashboard.h).

#include <math.h>

#if DC_HORIZONTE != MPC_HORIZONTE + 1
#error "DC_HORIZONTE (dashboard.h) tiene que ser MPC_HORIZONTE + 1"
#endif

void registrar_torreta(const Torreta *t, int nivel, int estado, int largo, double ahora, DatosCuadro *d)
{
    const Geometria *g = &t->mpc.cfg.geo;
    d->centro[0] = d->s_obj[0] = g->cu;
    d->centro[1] = d->s_obj[1] = g->cv;

    // ESP32: su ultimo reporte de estado, en todos los niveles.
    if (t->hist_n > 0) {
        const Estado *e = &t->hist[(t->hist_pos + TORRETA_HISTORIA - 1) % TORRETA_HISTORIA];
        d->esp_ok = ahora - t->t_llegada <= REGISTRAR_ESP_VIGENTE;
        d->banderas_esp32 = e->flags;
        d->esp_q[0] = e->q_enc[0];
        d->esp_q[1] = e->q_enc[1];
        d->esp_qd[0] = e->qd[0];
        d->esp_qd[1] = e->qd[1];
    }

    // Nivel 2: el EKF.
    if (nivel < 2)
        return;
    const EKFPieza *ekf = &t->seg.ekf;
    d->ekf_activo = ekf->inicializado;
    d->hay_z = t->hay_z;
    d->aceptada = t->aceptada;
    d->nis = t->nis;
    d->dim_nis = 2; // la medicion es el pixel
    d->nis_ref = EKF_NIS_REF_2;
    d->chi2_puerta = EKF_CHI2_2;
    if (ekf->inicializado) {
        d->phi_k = ekf->phi_k;
        d->fallos_ekf = ekf->fallos;
        // La puerta en la imagen, con la pose del instante de captura. Sin ninguna deteccion todavia
        // no hay sigma: se dibuja solo con la incertidumbre del EKF.
        const double sigma = isfinite(t->sigma_ultima) ? t->sigma_ultima : 0.0;
        if (!isfinite(t->t_m)
            || !ekf_puerta_imagen(ekf, g, t->q_m, t->t_m, sigma, d->s_hat, d->S))
            d->s_hat[0] = d->s_hat[1] = d->S[0] = d->S[1] = d->S[2] = d->S[3] = NAN;
    }
    // Supervisor: el modo y, fuera de SIGUIENDO, donde quedo la ultima certeza en la imagen.
    static const char *const MODOS[] = {"sin_blanco", "siguiendo", "prediciendo", "volviendo"};
    const Seguimiento *seg = &t->seg;
    snprintf(d->modo_seg, sizeof d->modo_seg, "%s", MODOS[seg->modo]);
    if (seg->hay_cert && seg->modo != SEG_SIGUIENDO && isfinite(t->t_m)) {
        d->edad_cert = t->t_m - seg->t_cert;
        if (geo_az(t->q_m, seg->psi_cert) > 0.0)
            geo_h(g, t->q_m, seg->psi_cert, d->s_cert);
    }

    // Nivel 3: el MPC. Si torreta_cuadro no llego a resolverlo, no hay plan de este cuadro.
    if (nivel < 3)
        return;
    d->estado_qp = estado;
    d->bytes_plan = largo;
    if (estado == TORRETA_SIN_ESTADO || estado == TORRETA_SIN_ESTADO_NUEVO)
        return;
    const Mpc *m = &t->mpc;
    d->recuperando = m->recuperando;
    d->qp_iter = m->qp_iter;
    d->ms_mpc = m->ms;
    d->ms_qp = m->ms_qp;
    double r[MPC_HORIZONTE + 1][2];
    d->n_horizonte = mpc_horizonte_rumbo(m, r);
    for (int i = 0; i < d->n_horizonte; ++i) {
        d->horizonte[i][0] = g->cu + r[i][0];
        d->horizonte[i][1] = g->cv + r[i][1];
    }
}
