// dashboard.c: la parte en C del dashboard (ver dashboard.h).

// El dashboard le muestra a una persona lo que pasa dentro del lazo. Este archivo tiene todo lo que
// no depende de OpenCV ni de C++: la red (sockets y HTTP), el servidor que reparte el video y los
// eventos a los navegadores, la salud de la Pi y el paso de los datos de cada cuadro a JSON.
//
// Orden del archivo: las mismas secciones del header, cada una con sus propios #include y macros.
#if !defined(_WIN32) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE // POSIX y Linux (sockets, clock_gettime, SIOCOUTQ)
#endif
#ifdef _WIN32
#include <winsock2.h> // antes que windows.h
#endif
#include "dashboard.h"

// ==========================================================================================
// 1. Configuración:
// -------------------------------------------------------------
// Lo que la página puede guardar en config/ajustes.ini (POST /ajustes): el nivel de arranque y el
// perfil. Lo demás (cámara, EKF, MPC) se cambia en parametros.ini.
const char *const PARAMS_CLAVES_AJUSTE[] = {"vivo.nivel", "vivo.perfil", NULL};

// ==========================================================================================
// 2. Reloj del computador:
// Windows: QueryPerformanceCounter. Linux: clock_gettime con CLOCK_MONOTONIC.
#ifdef _WIN32
#include <windows.h>
double reloj_pc_ms(void)
{
    static LARGE_INTEGER f; // frecuencia del contador (se lee una vez)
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
// 3. Sockets:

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
#define ES_BLOQUEO(e) ((e) == EAGAIN || (e) == EWOULDBLOCK || (e) == EINTR) // "no se puede ahora"
#define ES_SIN_MEMORIA(e) ((e) == ENOBUFS || (e) == ENOMEM)                 // falta memoria de red pasajera
#endif
// -------------------------------------------------------------
// Conversión entre Sock y el tipo nativo de cada sistema.
static Sock a_sock(sock_nativo s) { return s == NATIVO_NULO ? SOCK_NULO : (Sock)s; }
static sock_nativo a_nativo(Sock s) { return s == SOCK_NULO ? NATIVO_NULO : (sock_nativo)s; }
// -------------------------------------------------------------
// Cierra un socket (closesocket en Windows, close en Linux).
static void cerrar_nativo(sock_nativo s) {
#ifdef _WIN32
    closesocket(s);
#else
    close(s);
#endif
}
// -------------------------------------------------------------
// Pone el socket en modo no bloqueante.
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
// Cambia una opción del socket (setsockopt): tamaño del buffer, reutilizar la dirección, etc.
static void fijar_opcion(sock_nativo s, int nivel, int opcion, int valor) {
#ifdef _WIN32
    setsockopt(s, nivel, opcion, (const char *)&valor, sizeof valor);
#else
    setsockopt(s, nivel, opcion, &valor, sizeof valor);
#endif
}
// -------------------------------------------------------------
// Arma la dirección IPv4 (ip y puerto) en el formato de las funciones de sockets.
static int dir_ipv4(const char *ip, int puerto, struct sockaddr_in *a) {
    memset(a, 0, sizeof *a);
    a->sin_family = AF_INET;
    a->sin_port = htons((unsigned short)puerto);
    return inet_pton(AF_INET, ip, &a->sin_addr) == 1;
}
// -------------------------------------------------------------
// Windows: inicia Winsock y sube a 1 ms la resolución del temporizador (con la de fábrica, 15,6 ms,
// una espera de 2 ms dura ~15,6 ms). Ambos llevan su propio conteo, por eso cada red_iniciar exitoso
// se empareja con un red_terminar.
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
// Libera lo que tomó red_iniciar.
void red_terminar(void) {
#ifdef _WIN32
    timeEndPeriod(1);
    WSACleanup();
#endif
}
// -------------------------------------------------------------
// Abre un socket que escucha en ip:puerto (bind toma la dirección, listen empieza a escuchar con
// hasta 8 conexiones en espera).
//   Recordemos:
//   - Linux, SO_REUSEADDR: reabrir el puerto apenas se cierra el programa, sin esperar el minuto
//     que reserva por defecto.
//   - Windows, SO_EXCLUSIVEADDRUSE: con SO_REUSEADDR permitiría dos escuchas en el mismo puerto.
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
// Acepta una conexión pendiente, si la hay (no espera).
Sock red_aceptar(Sock escucha) {
    sock_nativo s = accept(a_nativo(escucha), NULL, NULL);
    if (s == NATIVO_NULO) return SOCK_NULO;
    if (!hacer_no_bloqueante(s)) { // según la plataforma, puede no heredar el modo de la escucha
        cerrar_nativo(s);
        return SOCK_NULO;
    }
    fijar_opcion(s, IPPROTO_TCP, TCP_NODELAY, 1); // sin Nagle: los envíos chicos salen de inmediato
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
// Envía hasta n bytes sin esperar. MSG_NOSIGNAL evita que Linux mate al programa con SIGPIPE
// cuando el otro lado ya cerró.
long red_enviar(Sock s, const void *d, size_t n) {
    if (n == 0) return 0;
    if (n > 0x40000000u) n = 0x40000000u; // cabe en un int (Windows)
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
// Recibe hasta n bytes sin esperar. recv = 0 significa que el otro lado cerró: se devuelve -1.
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
// Tamaño de la cola de envío del sistema. Una chica evita que se acumulen cuadros viejos camino a
// un navegador lento («Colas cortas también en el sistema»).
void red_fijar_sndbuf(Sock s, int bytes) { fijar_opcion(a_nativo(s), SOL_SOCKET, SO_SNDBUF, bytes); }
// -------------------------------------------------------------
// Bytes que aún esperan en la cola de envío (Linux, SIOCOUTQ). Solo se informa en el panel
// Latencia; no decide si se envía o se salta un cuadro.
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
// Espera a que algún socket pueda leer o escribir (poll): el hilo del dashboard duerme en vez de
// preguntar en un ciclo («Sin esperas»).
int red_esperar(SockEspera *v, int n, int espera_ms) {
    if (n <= 0) return 0;
    if (n > RED_ESPERA_MAX) n = RED_ESPERA_MAX;
#ifdef _WIN32
    WSAPOLLFD f[RED_ESPERA_MAX];
#else
    struct pollfd f[RED_ESPERA_MAX];
#endif
    // Qué interesa de cada socket:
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
    if (r < 0) return errno == EINTR ? 0 : -1; // una señal cortó la espera: no es un error
#endif
    if (r == 0) return 0;
    // Qué pasó en cada uno (ver el contrato en dashboard.h):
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
// Cierra el socket (si es válido).
void red_cerrar(Sock s) {
    if (s != SOCK_NULO) cerrar_nativo(a_nativo(s));
}

// ==========================================================================================
// 4. HTTP:
//   Recordemos:
//   - HTTP es texto: una línea "GET /ruta HTTP/1.1", cabeceras "Nombre: valor" y una línea en blanco
//     ("\r\n\r\n"); después, si hay, el cuerpo.
//   - El servidor es propio, sin librerías web, para controlar la latencia.

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#define HTTP_CUERPO_MAX 65536 // largo máximo del cuerpo; los pedidos del dashboard son de pocos bytes
// -------------------------------------------------------------
// Fin de las cabeceras (la línea en blanco), o NULL si todavía no llega completa.
static const char *buscar_fin(const char *buf, size_t n) {
    for (size_t i = 0; i + 4 <= n; i++)
        if (buf[i] == '\r' && buf[i + 1] == '\n' && buf[i + 2] == '\r' && buf[i + 3] == '\n')
            return buf + i;
    return NULL;
}
// -------------------------------------------------------------
// Compara n caracteres sin distinguir mayúsculas (los nombres de cabecera se escriben de cualquier forma).
static int igual_ci(const char *a, const char *b, size_t n) {
    for (size_t i = 0; i < n; i++)
        if (tolower((unsigned char)a[i]) != tolower((unsigned char)b[i])) return 0;
    return 1;
}
// -------------------------------------------------------------
// Analiza una petición: método, ruta y largo del cuerpo. Se revisa carácter por carácter para que
// un mensaje raro no pueda desbordar los arreglos de Peticion.
ResultadoHttp http_analizar(const char *buf, size_t n, Peticion *p) {
    const char *fin = buscar_fin(buf, n);
    if (!fin) return HTTP_INCOMPLETA;
    const char *cab_fin = fin + 4;
    const char *linea_fin = memchr(buf, '\r', (size_t)(fin - buf) + 1);

    // 1. Primera línea: METODO /ruta HTTP/x.y
    const char *c = buf;
    size_t largo_metodo = 0;
    while (c < linea_fin && *c >= 'A' && *c <= 'Z') { c++; largo_metodo++; } // método: mayúsculas
    if (largo_metodo == 0 || largo_metodo >= sizeof p->metodo || c >= linea_fin || *c != ' ') return HTTP_MAL;
    memcpy(p->metodo, buf, largo_metodo);
    p->metodo[largo_metodo] = '\0';
    c++;
    if (c >= linea_fin || *c != '/') return HTTP_MAL;
    const char *ruta = c;
    while (c < linea_fin && *c != ' ') { // ruta: solo caracteres visibles
        if ((unsigned char)*c <= 0x20 || (unsigned char)*c >= 0x7f) return HTTP_MAL;
        c++;
    }
    size_t largo_ruta = (size_t)(c - ruta);
    if (largo_ruta >= sizeof p->ruta || c >= linea_fin) return HTTP_MAL;
    memcpy(p->ruta, ruta, largo_ruta);
    p->ruta[largo_ruta] = '\0';
    c++;
    if ((size_t)(linea_fin - c) < 5 || memcmp(c, "HTTP/", 5) != 0) return HTTP_MAL;

    // 2. Content-Length, entre las demás cabeceras (una por línea):
    p->largo_cuerpo = 0;
    static const char clave[] = "content-length:";
    const size_t largo_clave = sizeof clave - 1;
    const char *linea = linea_fin + 2;
    while (linea < fin + 2) {
        const char *fin_linea = memchr(linea, '\r', (size_t)(fin + 2 - linea));
        if (!fin_linea) break;
        if ((size_t)(fin_linea - linea) > largo_clave && igual_ci(linea, clave, largo_clave)) {
            const char *d = linea + largo_clave;
            while (d < fin_linea && (*d == ' ' || *d == '\t')) d++; // espacios antes del número
            size_t valor = 0;
            int hay_digitos = 0;
            while (d < fin_linea && *d >= '0' && *d <= '9') {
                valor = valor * 10 + (size_t)(*d - '0');
                if (valor > HTTP_CUERPO_MAX) return HTTP_MAL;
                d++;
                hay_digitos = 1;
            }
            if (!hay_digitos) return HTTP_MAL;
            p->largo_cuerpo = valor;
        }
        linea = fin_linea + 2;
    }
    p->largo_cabecera = (size_t)(cab_fin - buf);
    return HTTP_LISTA;
}
// -------------------------------------------------------------
// Texto de cada código de respuesta. Los que no están (el 500 de guardar_ajustes) salen como
// "Error": el navegador solo mira el número.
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
// Cabecera de una respuesta. Con largo_cuerpo < 0 no se informa el largo (streams, como el video).
// "no-store" le pide al navegador no guardar copia.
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
// 5. Ritmo del video:
// Como un metrónomo: guarda cuándo "debió" sonar el último golpe y desde ahí calcula el siguiente.
// Solo lo usa el video; los paneles van con su propio periodo (Publicador::bucle).
// -------------------------------------------------------------
// El último envío se pone en un pasado muy lejano: el primer cuadro sale de inmediato.
void ritmo_iniciar(Ritmo *r, double periodo_ms) {
    r->periodo_ms = periodo_ms;
    r->t_ultimo = -1e300;
}
// -------------------------------------------------------------
// Instante (ms) desde el que toca el próximo envío.
double ritmo_turno(const Ritmo *r) { return r->t_ultimo + r->periodo_ms; }
// -------------------------------------------------------------
// Registra un envío en t: la grilla avanza un periodo (la tasa media queda exacta), pero sin quedar
// más de un periodo atrás de t (tras una pausa no se "recupera" con una ráfaga).
void ritmo_enviado(Ritmo *r, double t) {
    const double siguiente = r->t_ultimo + r->periodo_ms, minimo = t - r->periodo_ms;
    r->t_ultimo = siguiente > minimo ? siguiente : minimo;
}

// ==========================================================================================
// 6. Salud de la Pi:
// Linux: archivos que el kernel mantiene al día (/proc y /sys). Windows (el PC de desarrollo): su
// API, sin temperatura ni throttling.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <windows.h>
#endif
// -------------------------------------------------------------
// Deja el medidor sin lectura anterior.
void salud_iniciar(MedidorSalud *m) { memset(m, 0, sizeof *m); }
// -------------------------------------------------------------
// Uso de CPU (%) del intervalo desde la lectura anterior.
//   Recordemos: el sistema da tiempos acumulados (total y ocioso) desde el arranque; el uso del
//   intervalo es 1 - (ocioso que pasó) / (total que pasó). Sin intervalo (el total no avanza) da 0.
static double porcentaje(unsigned long long total, unsigned long long ocioso,
                         const unsigned long long previo[2]) {
    if (total <= previo[0]) return 0.0;
    double d_total = (double)(total - previo[0]);
    double d_ocioso = ocioso >= previo[1] ? (double)(ocioso - previo[1]) : 0.0;
    double uso = 100.0 * (1.0 - d_ocioso / d_total);
    return uso < 0.0 ? 0.0 : uso > 100.0 ? 100.0 : uso;
}

#ifdef _WIN32
// -------------------------------------------------------------
// Versión Windows:
// Junta las dos mitades de 32 bits de un FILETIME en un número de 64.
static unsigned long long ft64(FILETIME f) {
    return ((unsigned long long)f.dwHighDateTime << 32) | f.dwLowDateTime;
}
// -------------------------------------------------------------
// CPU total (en cpu[0]) y memoria; sin temperatura ni throttling.
void salud_leer(MedidorSalud *m, Salud *s) {
    s->n_nucleos = 1;
    memset(s->cpu, 0, sizeof s->cpu);
    FILETIME ocioso, nucleo, usuario;
    if (GetSystemTimes(&ocioso, &nucleo, &usuario)) {
        unsigned long long t_ocioso = ft64(ocioso), t_total = ft64(nucleo) + ft64(usuario); // el de núcleo ya incluye el ocioso
        s->cpu[0] = porcentaje(t_total, t_ocioso, m->previo[0]);
        m->previo[0][0] = t_total;
        m->previo[0][1] = t_ocioso;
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
// Versión Linux:
// Uso de CPU por núcleo, desde /proc/stat (una línea "cpuN" por núcleo con sus tiempos acumulados).
static void leer_cpu(MedidorSalud *m, Salud *s) {
    s->n_nucleos = 0;
    memset(s->cpu, 0, sizeof s->cpu);
    FILE *f = fopen("/proc/stat", "r");
    if (!f) return;
    char linea[256];
    while (fgets(linea, sizeof linea, f)) {
        int num_cpu;
        unsigned long long v[8] = {0}; // usuario, nice, sistema, ocioso, espera, irq, softirq, robo
        if (strncmp(linea, "cpu", 3) != 0 || linea[3] < '0' || linea[3] > '9') continue; // no es "cpuN"
        if (sscanf(linea, "cpu%d %llu %llu %llu %llu %llu %llu %llu %llu", &num_cpu, &v[0], &v[1],
                   &v[2], &v[3], &v[4], &v[5], &v[6], &v[7]) < 5)
            continue;
        if (s->n_nucleos >= SALUD_NUCLEOS_MAX) break;
        int nucleo = s->n_nucleos++;
        unsigned long long total = 0;
        for (int campo = 0; campo < 8; campo++) total += v[campo];
        unsigned long long ocioso = v[3] + v[4]; // ocioso + esperando disco
        s->cpu[nucleo] = porcentaje(total, ocioso, m->previo[nucleo]);
        m->previo[nucleo][0] = total;
        m->previo[nucleo][1] = ocioso;
    }
    fclose(f);
    m->hay_previo = 1;
}
// -------------------------------------------------------------
// Memoria, desde /proc/meminfo: usada = total - disponible (MemAvailable: lo que de verdad podrían
// usar los programas).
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
// Temperatura de la CPU (el kernel la da en milésimas de grado).
static double leer_temperatura(void) {
    FILE *f = fopen("/sys/class/thermal/thermal_zone0/temp", "r");
    if (!f) return NAN;
    long milic;
    int ok = fscanf(f, "%ld", &milic) == 1;
    fclose(f);
    return ok ? milic / 1000.0 : NAN;
}
// -------------------------------------------------------------
// Máscara de throttling (hexadecimal). Solo sysfs, sin lanzar procesos (vcgencmd): este hilo
// también atiende los sockets del video.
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
// Un real en JSON; NaN e infinito (que JSON no admite) salen como null.
static void real_json(char *dst, size_t cap, double v) {
    if (isfinite(v)) snprintf(dst, cap, "%.6g", v);
    else snprintf(dst, cap, "null");
}
// -------------------------------------------------------------
// La salud en JSON, para el navegador.
int salud_json(const Salud *s, char *dst, size_t cap) {
    if (cap == 0) return -1;
    size_t n = 0;
    int w;
    char b[40];
// AGREGAR: agrega texto al final de dst; si no cabe, deja dst vacío y sale con -1.
// (do { ... } while (0) hace que la macro se comporte como una sola instrucción.)
#define AGREGAR(...)                                          \
    do {                                                      \
        w = snprintf(dst + n, cap - n, __VA_ARGS__);          \
        if (w < 0 || (size_t)w >= cap - n) {                  \
            dst[0] = '\0';                                    \
            return -1;                                        \
        }                                                     \
        n += (size_t)w;                                       \
    } while (0)
    int n_nuc = s->n_nucleos < 0 ? 0 : s->n_nucleos > SALUD_NUCLEOS_MAX ? SALUD_NUCLEOS_MAX : s->n_nucleos;
    AGREGAR("{\"n_nucleos\":%d,\"cpu\":[", n_nuc);
    for (int nucleo = 0; nucleo < n_nuc; nucleo++) {
        real_json(b, sizeof b, s->cpu[nucleo]);
        AGREGAR("%s%s", nucleo ? "," : "", b);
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
// 7. Servidor:
// Atiende a los navegadores: la página, el video, los eventos de los paneles y los pedidos. Todo
// en un hilo y sin esperas: en cada vuelta se ve qué sockets tienen algo que leer o espacio para
// escribir, y se avanza un poco en cada uno.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SNDBUF_CLIENTE (64 * 1024) // cola de envío del kernel por cliente («Colas cortas también en el sistema»)
#define PETICION_MAX 2048          // una petición sin terminar más larga se cierra
// Conexiones que aún no son streams (petición en curso o respuesta única), por sobre los streams.
// Si se agotan, la petición ociosa más antigua cede su lugar: así las que el navegador abre por
// adelantado y nunca usa no bloquean a las nuevas («Cuántos a la vez»).
#define CONEXIONES_EXTRA 8
// -------------------------------------------------------------
// Trama: un bloque de bytes listo para enviar (un cuadro, un evento o una respuesta).
//   Recordemos:
//   - refs cuenta cuántos clientes la usan: el mismo cuadro se envía a todos sin copiarlo y se
//     libera cuando el último termina («Un cuadro, una copia»).
//   - d[] (arreglo sin tamaño al final) es un "miembro flexible" de C: los datos van pegados a la
//     estructura, en un solo malloc.
typedef enum { TRAMA_OTRA = 0, TRAMA_CUADRO, TRAMA_EVENTO } ClaseTrama;
typedef struct {
    int refs;
    ClaseTrama clase;
    size_t n;
    uint8_t d[];
} Trama;
// -------------------------------------------------------------
// Conexión con un navegador: libre, petición en curso, respuesta única o stream (video o eventos).
typedef enum { CX_LIBRE = 0, CX_PETICION, CX_RESPUESTA, CX_VIDEO, CX_EVENTOS } TipoConexion;

typedef struct {
    Sock s;
    TipoConexion tipo;
    double t_inicio;      // instante de aceptación (reloj_pc_ms): decide quién cede el lugar
    char pet[PETICION_MAX]; // petición recibida hasta ahora
    size_t n_pet;
    Trama *en_curso;      // a medio enviar; nunca se interrumpe
    size_t enviados;      // bytes de en_curso ya entregados al kernel
    Trama *siguiente;     // la próxima; publicar la reemplaza
} Conexion;
// -------------------------------------------------------------
// Estado completo del servidor:
struct Servidor {
    Sock escucha;
    int clientes_max;     // streams simultáneos de cada tipo (video, eventos)
    int n_cx;
    Conexion *cx;
    Trama *pagina;        // respuesta completa de GET /, compartida
    int nivel, bloqueado;
    int nivel_pedido, hay_pedido;
    Trama *sistema;       // respuesta de GET /sistema; NULL hasta que el lazo la fija
    char ruta_ajustes[256];
    AccionServidor accion;
    int seleccion[4], hay_seleccion;
    int comando;          // COMANDO_*: último pedido de POST /comando, sin consumir
    EstadisticasServidor est;
    int progreso;         // la vuelta actual de servidor_atender leyó, envió, aceptó o cerró algo
};
// -------------------------------------------------------------
// Tramas:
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
// Suelta una referencia; la última libera la memoria.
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
// Conexiones («Una trama en curso y una siguiente»):
// -------------------------------------------------------------
// Cierra la conexión y suelta sus tramas; el lugar queda libre para otra.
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
// Cuántas conexiones abiertas hay de un tipo.
static int contar(const Servidor *s, TipoConexion tipo) {
    int n = 0;
    for (int i = 0; i < s->n_cx; i++) n += s->cx[i].tipo == tipo;
    return n;
}
// -------------------------------------------------------------
// Actualiza los máximos de cola: lo que guarda el servidor por cliente (resto de la en curso + la
// siguiente) y, aparte, la cola del kernel si el sistema la informa.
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
// Entrega la trama t a la conexión c, aplicando "descartar, nunca encolar".
//   Recordemos:
//   - Sin trama en curso: t pasa a ser la en curso.
//   - Si la en curso es de la misma clase y aún no sale ningún byte, t la reemplaza (así nunca se
//     pisa la cabecera HTTP del stream). Si no, t reemplaza a la siguiente.
//   - La reemplazada se cuenta en *descartados.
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
// Respuesta única: se envía y después se cierra la conexión.
static void responder(Conexion *c, Trama *t) {
    if (!t) {
        cx_cerrar(c);
        return;
    }
    c->tipo = CX_RESPUESTA;
    encolar(c, t, NULL);
    trama_soltar(t); // ahora la referencia es de la conexión
}
// -------------------------------------------------------------
// Respuesta JSON con el nivel vigente (para POST /nivel).
static void responder_json(Conexion *c, int codigo, int nivel) {
    char cuerpo[32];
    int n = snprintf(cuerpo, sizeof cuerpo, "{\"nivel\":%d}", nivel);
    responder(c, trama_respuesta(codigo, "application/json", cuerpo, (size_t)n));
}
// -------------------------------------------------------------
// Convierte la conexión en un stream: una respuesta sin fin por la que van saliendo cuadros o
// eventos. Si ya hay demasiados clientes de ese tipo, responde 503.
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
// Los pedidos de la página («Los pedidos de la página»):
// Se revisan, se anotan en el Servidor y se responde; el lazo los consume con servidor_*_pedid*.
// -------------------------------------------------------------
// POST /nivel: un dígito 0..3. Rechazado con 409 si el nivel está bloqueado.
static void pedir_nivel(Servidor *s, Conexion *c, const char *cuerpo, size_t n) {
    if (s->bloqueado) {
        responder_json(c, 409, s->nivel);
        return;
    }
    int valido = n >= 1 && cuerpo[0] >= '0' && cuerpo[0] <= '3';
    for (size_t i = 1; valido && i < n; i++) // detrás solo se admiten espacios o fin de línea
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
// 1 si la línea [a, a+n) es "clave=valor" con la clave en la lista blanca y el valor de caracteres
// seguros (letras, dígitos, espacio y _.,+-): sin comillas ni saltos que rompan el .ini.
static int linea_ajuste_valida(const char *a, size_t n) {
    const char *igual = memchr(a, '=', n);
    if (!igual) return 0;
    size_t nk = (size_t)(igual - a); // largo de la clave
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
// POST /ajustes: valida todas las líneas y, solo si todas valen, escribe el archivo de una vez
// (temporal + rename: un corte de luz deja el archivo viejo o el nuevo, nunca uno a medias).
static void guardar_ajustes(Servidor *s, Conexion *c, const char *cuerpo, size_t n) {
    static const char malo[] = "ajuste invalido\n", fallo[] = "no se pudo escribir\n", ok[] = "ok\n";
    for (size_t inicio = 0; inicio < n;) { // línea por línea
        size_t salto = inicio;
        while (salto < n && cuerpo[salto] != '\n') salto++;
        size_t fin = salto > inicio && cuerpo[salto - 1] == '\r' ? salto - 1 : salto; // sin el \r
        if (fin > inicio && !linea_ajuste_valida(cuerpo + inicio, fin - inicio)) {
            responder(c, trama_respuesta(400, "text/plain", malo, sizeof malo - 1));
            return;
        }
        inicio = salto + 1;
    }
    char tmp[sizeof s->ruta_ajustes + 8];
    snprintf(tmp, sizeof tmp, "%s.tmp", s->ruta_ajustes);
    FILE *f = fopen(tmp, "wb");
    int bien = f && fwrite(cuerpo, 1, n, f) == n && fflush(f) == 0;
    if (f && fclose(f) != 0) bien = 0;
#ifdef _WIN32
    remove(s->ruta_ajustes);  // en Windows rename no reemplaza; en Linux sí, y de forma atómica
#endif
    if (!bien || rename(tmp, s->ruta_ajustes) != 0) {
        responder(c, trama_respuesta(500, "text/plain", fallo, sizeof fallo - 1));
        return;
    }
    s->accion = ACCION_REINICIAR_PROGRAMA;
    responder(c, trama_respuesta(200, "text/plain", ok, sizeof ok - 1));
}
// -------------------------------------------------------------
// POST /reiniciar: "programa", "pi", "nivel4" o "apagar" (AccionServidor).
static void pedir_reinicio(Servidor *s, Conexion *c, const char *cuerpo, size_t n) {
    static const char malo[] = "programa, pi, apagar o nivel4\n", ok[] = "ok\n";
    while (n && (cuerpo[n - 1] == '\n' || cuerpo[n - 1] == '\r' || cuerpo[n - 1] == ' ')) n--; // sin espacios finales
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
    memcpy(txt, cuerpo, m); // copia con terminador, para sscanf
    txt[m] = '\0';
    int valido = n < sizeof txt && sscanf(txt, "%d %d %d %d %n", &r[0], &r[1], &r[2], &r[3], &fin) == 4 &&
                 txt[fin] == '\0'; // nada más después de los cuatro números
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
// POST /comando: "parar", "reiniciar", "olvidar" o "cero" (en el orden de COMANDO_*).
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
// Leer y enviar («Lo que viaja por la red» y «Sin esperas»):
// -------------------------------------------------------------
// Atiende una petición completa según su ruta (lista en dashboard.h). Lo que venga después de "?"
// se ignora (el navegador lo usa para evitar su caché).
static void procesar(Servidor *s, Conexion *c, const Peticion *p) {
    char ruta[sizeof p->ruta];
    strcpy(ruta, p->ruta);
    char *q = strchr(ruta, '?');
    if (q) *q = '\0';
    int get = strcmp(p->metodo, "GET") == 0, post = strcmp(p->metodo, "POST") == 0;

    if (get && strcmp(ruta, "/") == 0) {
        s->pagina->refs++; // responder suelta una referencia: la página compartida debe seguir viva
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
// Lee lo disponible: acumula la petición hasta que esté completa y la atiende; después, lo que
// llegue se descarta. Devuelve 0 si la conexión se cerró (el cliente cerró, falló o mandó una
// petición demasiado larga).
static int leer(Servidor *s, Conexion *c) {
    for (;;) {
        // Ya atendida: se lee y se descarta (solo interesa notar el cierre).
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
        // Petición en curso: acumular y analizar.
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
        } else if (h == HTTP_LISTA && c->n_pet >= p.largo_cabecera + p.largo_cuerpo) { // llegó el cuerpo
            procesar(s, c, &p);
        } else if (h == HTTP_LISTA && p.largo_cabecera + p.largo_cuerpo > PETICION_MAX) { // no cabría
            cx_cerrar(c);
            return 0;
        }
        // Atendida, lo que siga (incluido un cierre) se ve en la próxima vuelta: así la respuesta
        // alcanza a salir si el cliente solo cerró su lado de escritura.
        if (c->tipo != CX_PETICION) return 1;
    }
}
// -------------------------------------------------------------
// Envía lo que quepa sin bloquear. Al terminar la trama en curso pasa a la siguiente; una respuesta
// única ya enviada se cierra.
static void enviar(Servidor *s, Conexion *c) {
    while (c->en_curso) {
        Trama *t = c->en_curso;
        long r = red_enviar(c->s, t->d + c->enviados, t->n - c->enviados);
        if (r != 0) s->progreso = 1;
        if (r < 0) {
            cx_cerrar(c);
            return;
        }
        if (r == 0) return; // la cola del sistema está llena: se sigue en otra vuelta
        c->enviados += (size_t)r;
        if (c->enviados < t->n) continue;
        // Trama completa: pasa la siguiente.
        if (t->clase == TRAMA_CUADRO) s->est.cuadros_enviados++;
        trama_soltar(t);
        c->en_curso = c->siguiente;
        c->siguiente = NULL;
        c->enviados = 0;
    }
    if (c->tipo == CX_RESPUESTA) cx_cerrar(c);
}
// -------------------------------------------------------------
// Conexiones nuevas («Cuántos a la vez»):
// -------------------------------------------------------------
// La conexión más antigua del tipo dado, o -1.
static int mas_antigua(const Servidor *s, TipoConexion tipo) {
    int viejo = -1;
    for (int i = 0; i < s->n_cx; i++)
        if (s->cx[i].tipo == tipo && (viejo < 0 || s->cx[i].t_inicio < s->cx[viejo].t_inicio))
            viejo = i;
    return viejo;
}
// -------------------------------------------------------------
// Lugar para una conexión nueva, de mejor a peor: uno libre, el de la petición ociosa más antigua
// o el de la respuesta más antigua (estos dos se cierran). -1 si todos son streams (no ocurre: hay
// CONEXIONES_EXTRA lugares por sobre los streams).
static int lugar_libre(Servidor *s) {
    for (int i = 0; i < s->n_cx; i++)
        if (s->cx[i].tipo == CX_LIBRE) return i;
    int i = mas_antigua(s, CX_PETICION);
    if (i < 0) i = mas_antigua(s, CX_RESPUESTA);
    if (i >= 0) cx_cerrar(&s->cx[i]);
    return i;
}
// -------------------------------------------------------------
// Acepta las conexiones que estén esperando y les asigna un lugar.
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
        if (leer(s, c) && c->en_curso) enviar(s, c); // la petición suele llegar con la conexión
    }
}
// -------------------------------------------------------------
// Interfaz:
// -------------------------------------------------------------
// Crea el servidor: valida los parámetros, abre el puerto y prepara la página (embebida en el
// programa como un arreglo de bytes).
Servidor *servidor_crear(const ParamsDashboard *p, const uint8_t *pagina, size_t n_pagina) {
    // 1. Validaciones:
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
    // 2. Memoria, página y escucha (lugares: video + eventos de cada cliente + los extra):
    Servidor *s = calloc(1, sizeof *s);
    if (s) {
        s->n_cx = 2 * p->clientes_max + CONEXIONES_EXTRA;
        s->cx = calloc((size_t)s->n_cx, sizeof *s->cx);
        s->pagina = trama_respuesta(200, "text/html; charset=utf-8", pagina, n_pagina);
        snprintf(s->ruta_ajustes, sizeof s->ruta_ajustes, "%s", p->ajustes);
        s->escucha = red_escuchar(p->escucha, p->puerto);
    }
    // 3. Si algo falló, se libera lo que alcanzó a crearse:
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
// Una vuelta del servidor.
//   Recordemos el flujo:
//   1. Arma la lista de sockets que interesan: la escucha y cada conexión abierta.
//   2. Espera (poll) a lo más espera_ms a que alguno esté listo.
//   3. Avanza en cada conexión (leer y enviar) y después acepta las nuevas.
int servidor_atender(Servidor *s, int espera_ms) {
    // 1. Lista de sockets (idx: a qué conexión corresponde cada uno; -1 = la escucha):
    SockEspera v[RED_ESPERA_MAX];
    int idx[RED_ESPERA_MAX];
    int nv = 0;
    v[nv] = (SockEspera){ s->escucha, 1, 0, 0, 0, 0 };
    idx[nv++] = -1;
    for (int i = 0; i < s->n_cx; i++) {
        Conexion *c = &s->cx[i];
        if (c->tipo == CX_LIBRE) continue;
        v[nv] = (SockEspera){ c->s, 1, c->en_curso != NULL, 0, 0, 0 }; // leer siempre (para notar el cierre); escribir si hay algo
        idx[nv++] = i;
    }
    // 2. Espera:
    s->progreso = 0;
    if (red_esperar(v, nv, espera_ms) <= 0) {
        actualizar_cola_max(s);
        return 0;
    }
    // 3. Primero los clientes ya conocidos (aceptar puede reciclar un lugar de la lista):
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
        if (c->en_curso && (v[k].puede_escribir || era_peticion)) enviar(s, c); // una petición recién atendida responde ya
    }
    if (v[0].puede_leer) aceptar(s);
    actualizar_cola_max(s);
    return s->progreso;
}
// -------------------------------------------------------------
// Contadores del servidor, para el panel Latencia.
void servidor_estadisticas(const Servidor *s, EstadisticasServidor *e) {
    *e = s->est;
    e->clientes_video = contar(s, CX_VIDEO);
    e->clientes_eventos = contar(s, CX_EVENTOS);
}
// -------------------------------------------------------------
// Publicar:
// -------------------------------------------------------------
// Cabecera de 12 bytes de cada cuadro de /video: "TRT1" y los largos de los metadatos y del JPEG
// (4 bytes cada uno, el menos significativo primero). Con ella el navegador separa las partes.
size_t trama_video_cabecera(uint8_t dst[12], uint32_t n_meta, uint32_t n_jpeg) {
    memcpy(dst, "TRT1", 4);
    for (int byte = 0; byte < 4; byte++) {
        dst[4 + byte] = (uint8_t)(n_meta >> (8 * byte));
        dst[8 + byte] = (uint8_t)(n_jpeg >> (8 * byte));
    }
    return 12;
}
// -------------------------------------------------------------
// Un cuadro (metadatos + JPEG) para todos los clientes de video: una sola trama, compartida.
void servidor_publicar_cuadro(Servidor *s, const char *meta, uint32_t n_meta, const uint8_t *jpeg,
                              uint32_t n_jpeg) {
    if (contar(s, CX_VIDEO) == 0) return; // nadie mirando: ni se copia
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
// Un evento JSON para todos los clientes de eventos, en formato SSE ("data: ...\n\n"), que el
// navegador lee con EventSource.
void servidor_publicar_evento(Servidor *s, const char *json, size_t n) {
    if (contar(s, CX_EVENTOS) == 0) return;
    static const char ini[] = "data: ", fin[] = "\n\n";
    const size_t ni = sizeof ini - 1, nf = sizeof fin - 1;
    Trama *t = trama_nueva(ni + n + nf, TRAMA_EVENTO);
    if (!t) return;
    memcpy(t->d, ini, ni);
    for (size_t i = 0; i < n; i++) // un salto de línea cortaría el evento en dos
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
// Pedidos que consume el lazo:
// -------------------------------------------------------------
// El lazo informa el nivel vigente y si está bloqueado.
void servidor_fijar_nivel(Servidor *s, int nivel, int bloqueado) {
    s->nivel = nivel;
    s->bloqueado = bloqueado;
}
// -------------------------------------------------------------
// 1 (y el nivel) si la página pidió un cambio desde la última consulta.
int servidor_nivel_pedido(Servidor *s, int *nivel) {
    if (!s->hay_pedido) return 0;
    s->hay_pedido = 0;
    *nivel = s->nivel_pedido;
    return 1;
}
// -------------------------------------------------------------
// La última acción pedida; la consume.
AccionServidor servidor_accion_pedida(Servidor *s) {
    AccionServidor a = s->accion;
    s->accion = ACCION_NINGUNA;
    return a;
}
// -------------------------------------------------------------
// El último recuadro pedido; lo consume.
int servidor_seleccion_pedida(Servidor *s, int r[4]) {
    if (!s->hay_seleccion) return 0;
    s->hay_seleccion = 0;
    memcpy(r, s->seleccion, sizeof s->seleccion);
    return 1;
}
// -------------------------------------------------------------
// El último comando pedido; lo consume.
int servidor_comando_pedido(Servidor *s) {
    const int p = s->comando;
    s->comando = COMANDO_NINGUNO;
    return p;
}

// ==========================================================================================
// 8. Datos de un cuadro:
// DatosCuadro a JSON ({"clave": valor, ...}, el formato que JavaScript lee directamente).

#include <math.h>
#include <stdio.h>
#include <string.h>

// -------------------------------------------------------------
// Escritor de texto con largo acumulado. Tras un desborde deja ok = 0 y ya no escribe: así no hay
// que revisar cada llamada, solo ok al final.
typedef struct {
    char *dst;
    size_t cap, n;
    int ok;
} Esc;
// -------------------------------------------------------------
// Agrega len bytes al final (si caben, con el terminador).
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
// Texto, entero y real. Un real no finito (NaN = "sin dato") sale como null: JSON no tiene NaN.
static void esc_txt(Esc *e, const char *s) { esc_crudo(e, s, strlen(s)); }
static void esc_ent(Esc *e, long long v) {
    char b[32];
    int n = snprintf(b, sizeof b, "%lld", v);
    esc_crudo(e, b, (size_t)n);
}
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
// Instante absoluto en ms: %.3f conserva el microsegundo hasta 1e15; más allá (no es un instante
// real) se usa %.6g para acotar el largo.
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
// Cadena JSON entre comillas; escapa comillas, barra invertida y caracteres de control.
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
// ,"clave": antes de un valor. Las k_* combinan la clave con su valor: entero, real, texto o arreglo.
static void clave(Esc *e, const char *k) {
    esc_txt(e, ",\"");
    esc_txt(e, k);
    esc_txt(e, "\":");
}
static void k_ent(Esc *e, const char *k, long long v) {
    clave(e, k);
    esc_ent(e, v);
}
static void k_real(Esc *e, const char *k, double v) {
    clave(e, k);
    esc_real(e, v);
}
static void k_cad(Esc *e, const char *k, const char *s, size_t max) {
    clave(e, k);
    esc_cad(e, s, max);
}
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
// Deja un DatosCuadro sin datos: enteros en 0 y reales en NaN (el navegador los recibe como null).
// reales[] junta las direcciones de los campos reales sueltos para ponerlos en NaN en un ciclo.
void datos_cuadro_vaciar(DatosCuadro *d) {
    memset(d, 0, sizeof *d);
    double *reales[] = {&d->t_captura_ms, &d->sigma, &d->confianza, &d->nis, &d->nis_ref, &d->chi2_puerta, &d->phi_k,
                        &d->ms_mpc, &d->ms_qp, &d->ms_plan, &d->ms_percepcion, &d->ms_ctl, &d->us_publicar, &d->edad_cert};
    for (size_t i = 0; i < sizeof reales / sizeof reales[0]; i++) *reales[i] = NAN;
    for (int eje = 0; eje < 2; eje++) d->z[eje] = d->s_hat[eje] = d->s_obj[eje] = d->centro[eje] = NAN;
    for (int eje = 0; eje < 2; eje++) d->esp_q[eje] = d->esp_qd[eje] = d->s_cert[eje] = NAN;
    for (int k = 0; k < 4; k++) d->ventana[k] = d->S[k] = NAN;
    for (int nodo = 0; nodo < DC_HORIZONTE; nodo++) d->horizonte[nodo][0] = d->horizonte[nodo][1] = NAN;
}
// -------------------------------------------------------------
// El cuadro completo en JSON, con las claves agrupadas por tema (al navegador no le importa el orden).
int datos_cuadro_json(const DatosCuadro *d, char *dst, size_t cap) {
    Esc e = {dst, cap, 0, cap > 0};
    // General:
    esc_txt(&e, "{\"k\":");
    esc_ent(&e, d->k);
    clave(&e, "t_captura_ms");
    esc_tiempo(&e, d->t_captura_ms);
    k_ent(&e, "nivel", d->nivel);
    k_ent(&e, "bloqueado", d->bloqueado);
    k_cad(&e, "fuente", d->fuente, sizeof d->fuente);
    k_cad(&e, "perfil", d->perfil, sizeof d->perfil);
    k_cad(&e, "estado_perfil", d->estado_perfil, sizeof d->estado_perfil);
    // Percepción:
    k_ent(&e, "hay_z", d->hay_z);
    k_arr(&e, "z", d->z, 2);
    k_real(&e, "sigma", d->sigma);
    k_real(&e, "confianza", d->confianza);
    k_arr(&e, "ventana", d->ventana, 4);
    // Estimación y supervisor:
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
    // Control (el horizonte es un arreglo de pares [u, v], solo los n_horizonte válidos):
    k_ent(&e, "estado_qp", d->estado_qp);
    k_ent(&e, "qp_iter", d->qp_iter);
    k_ent(&e, "n_horizonte", d->n_horizonte);
    k_ent(&e, "recuperando", d->recuperando);
    k_real(&e, "ms_mpc", d->ms_mpc);
    k_real(&e, "ms_qp", d->ms_qp);
    clave(&e, "horizonte");
    esc_txt(&e, "[");
    int nh = d->n_horizonte < 0 ? 0 : d->n_horizonte > DC_HORIZONTE ? DC_HORIZONTE : d->n_horizonte;
    for (int nodo = 0; nodo < nh; nodo++) {
        if (nodo) esc_txt(&e, ",");
        esc_txt(&e, "[");
        esc_real(&e, d->horizonte[nodo][0]);
        esc_txt(&e, ",");
        esc_real(&e, d->horizonte[nodo][1]);
        esc_txt(&e, "]");
    }
    esc_txt(&e, "]");
    k_arr(&e, "s_obj", d->s_obj, 2);
    k_arr(&e, "centro", d->centro, 2);
    // Comunicación y ESP32:
    k_ent(&e, "bytes_plan", d->bytes_plan);
    k_ent(&e, "banderas_esp32", d->banderas_esp32);
    k_ent(&e, "esp_ok", d->esp_ok);
    k_arr(&e, "esp_q", d->esp_q, 2);
    k_arr(&e, "esp_qd", d->esp_qd, 2);
    // Costos:
    k_real(&e, "ms_percepcion", d->ms_percepcion);
    k_real(&e, "ms_ctl", d->ms_ctl);
    k_real(&e, "ms_plan", d->ms_plan);
    k_real(&e, "us_publicar", d->us_publicar);
    esc_txt(&e, "}");
    if (!e.ok && cap > 0) dst[0] = '\0';
    return e.ok ? (int)e.n : -1;
}

// ==========================================================================================
// 9. Datos desde la torreta:

#include <math.h>

#if DC_HORIZONTE != MPC_HORIZONTE + 1
#error "DC_HORIZONTE (dashboard.h) tiene que ser MPC_HORIZONTE + 1"
#endif

// -------------------------------------------------------------
// Llena d con lo que el dashboard muestra de la torreta, según el nivel (ver dashboard.h).
void registrar_torreta(const Torreta *t, int nivel, int estado, int largo, double ahora, DatosCuadro *d)
{
    const Geometria *g = &t->mpc.cfg.geo;
    d->centro[0] = d->s_obj[0] = g->cu; // el objetivo es el centro de la imagen
    d->centro[1] = d->s_obj[1] = g->cv;

    // Siempre: el último reporte de estado de la ESP32.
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
    d->dim_nis = 2; // la medición es el píxel
    d->nis_ref = EKF_NIS_REF_2;
    d->chi2_puerta = EKF_CHI2_2;
    if (ekf->inicializado) {
        d->phi_k = ekf->phi_k;
        d->fallos_ekf = ekf->fallos;
        // Umbral de aceptación en la imagen, con la pose del instante de captura. Sin ninguna
        // detección todavía no hay sigma: se dibuja solo con la incertidumbre del EKF.
        const double sigma = isfinite(t->sigma_ultima) ? t->sigma_ultima : 0.0;
        if (!isfinite(t->t_m)
            || !ekf_umbral_imagen(ekf, g, t->q_m, t->t_m, sigma, d->s_hat, d->S))
            d->s_hat[0] = d->s_hat[1] = d->S[0] = d->S[1] = d->S[2] = d->S[3] = NAN;
    }
    // Supervisor: el modo y, fuera de "siguiendo", dónde quedó la última certeza en la imagen.
    static const char *const MODOS[] = {"sin_blanco", "siguiendo", "prediciendo", "volviendo", "en_cero"};
    const Seguimiento *seg = &t->seg;
    snprintf(d->modo_seg, sizeof d->modo_seg, "%s", MODOS[seg->modo]);
    if (seg->hay_cert && seg->modo != SEG_SIGUIENDO && isfinite(t->t_m)) {
        d->edad_cert = t->t_m - seg->t_cert;
        if (geo_az(t->q_m, seg->psi_cert) > 0.0) // delante de la cámara
            geo_h(g, t->q_m, seg->psi_cert, d->s_cert);
    }

    // Nivel 3: el MPC. Si torreta_cuadro no llegó a resolverlo, no hay plan de este cuadro.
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
    double r[MPC_HORIZONTE + 1][2]; // rumbo relativo al centro
    d->n_horizonte = mpc_horizonte_rumbo(m, r);
    for (int nodo = 0; nodo < d->n_horizonte; ++nodo) {
        d->horizonte[nodo][0] = g->cu + r[nodo][0];
        d->horizonte[nodo][1] = g->cv + r[nodo][1];
    }
}
