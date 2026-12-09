// main.cpp: programa "torreta" de la Raspberry. Version basica del modo vivo del proyecto anterior
// (control/src/vivo), sobre pi/4_torreta/torreta.h: camara de la Pi -> detector (laser o avion) -> EKF + MPC
// (torreta_cuadro) -> plan por la UART, con el dashboard.

// Ideas clave:
// Uso:
//     torreta [--config config/parametros.ini] [seccion.clave=valor ...]
//
// Configuracion, en capas (gana la ultima): config/parametros.ini, config/ajustes.ini (lo escribe el
// dashboard) y la linea de comandos. Si con los ajustes no carga, ajustes.ini se aparta como
// ajustes.ini.rechazado. La marca config/arranque_nivel4 (la deja el dashboard) pide arrancar una
// vez en el nivel 4. Todas las rutas son relativas a la carpeta de trabajo (la del proyecto).
//
// Niveles (vivo.nivel): 0 video y telemetria de la ESP32; 1 + deteccion; 2 + EKF; 3 + MPC en sombra
// (planifica pero no envia); 4 envia los planes. 0 a 3 se cambian en vivo desde la pagina; el 4 solo
// al arrancar y queda bloqueado. Para salir del 4: la parada o un reinicio.
//
// Codigos de salida (los usa config/torreta.service): 0 fin normal (Ctrl+C), 1 error, 3 reiniciar el
// programa, 4 reiniciar la Pi, 6 apagarla.
//
// Hilos: el principal (camara, deteccion, torreta, publicar), uno que lee la UART y sella la hora
// de llegada de cada lectura (torreta_recibir necesita esa hora precisa: con ella estima el reloj
// de la ESP32) y el del dashboard (publicador.hpp).
//
// Orden del archivo: lector INI, variables globales, configuracion (cargar), clases (Camara,
// LectorUart, Deteccion), funciones del dashboard y main (pasos 1 a 5, numerados en el codigo).
#include "avion.h"
#include "general.h"
#include "detector.h"
#include "publicador.hpp" // incluye dashboard.h, y este torreta.h

#include <opencv2/imgproc.hpp>

#include <sys/stat.h>

#include <atomic>
#include <cctype>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#define popen _popen
#define pclose _pclose
#define SIN_STDERR "2>NUL"
#else
#define SIN_STDERR "2>/dev/null"
#endif

// ==========================================================================================
// Lector de configuracion INI (copiado del proyecto anterior):
// En C (lo usan la aplicacion C++ y los ejecutables C).
//
// Formato: lineas "[seccion]", lineas "clave = valor" y comentarios que empiezan con ';' o
// '#'. Lo que aparece antes de la primera seccion es de [general]. Un ';' o '#' dentro de
// un valor solo inicia un comentario si va al principio o despues de un espacio; un valor
// entre comillas se toma literal.
//
// Se usa en dos etapas. Primero se juntan los textos: el archivo y luego las asignaciones
// "seccion.clave=valor" de la linea de comandos, que pisan a las del archivo (sin seccion
// se entiende [general]). Despues, cada modulo pide sus claves con ini_leer_*: si la clave
// no se escribio, el destino conserva su valor por defecto; si se escribio con un valor
// invalido, se informa por stderr y el destino no cambia. ini_terminar() informa las
// claves que nadie pidio (errores de tipeo) y dice si hubo algun error.
// -------------------------------------------------------------
#define INI_MAX_ENTRADAS 512
// -------------------------------------------------------------
// Una clave leida del archivo o de la linea de comandos:
typedef struct {
    char clave[64];   // "seccion.clave"
    char texto[256];  // valor sin comentario ni comillas
    char origen[160]; // "archivo:linea" o "linea de comandos", para los mensajes
    int usada;
} IniEntrada;
// -------------------------------------------------------------
// El lector completo (todas las claves y la cuenta de errores):
typedef struct {
    int n;
    int errores;
    IniEntrada e[INI_MAX_ENTRADAS];
} Ini;
// -------------------------------------------------------------
// Funciones del lector (definidas mas abajo):
void ini_iniciar(Ini *ini);
// Devuelve 0 si el archivo no se puede leer o tiene un error de formato.
int ini_cargar_archivo(Ini *ini, const char *ruta);
// "seccion.clave=valor". Devuelve 0 si no tiene '='.
int ini_asignar(Ini *ini, const char *asignacion, const char *origen);

// Texto de la clave (marcandola como usada), o NULL si no se escribio.
const char *ini_texto(Ini *ini, const char *clave);

void ini_leer_double(Ini *ini, const char *clave, double *x);
void ini_leer_float(Ini *ini, const char *clave, float *x);
void ini_leer_int(Ini *ini, const char *clave, int *x);
void ini_leer_u64(Ini *ini, const char *clave, uint64_t *x);
// Acepta true/si/1 y false/no/0, sin distinguir mayusculas.
void ini_leer_bool(Ini *ini, const char *clave, int *x);
// Matriz 2x2 diagonal: "w" (ambos ejes) o "w_pan, w_tilt".
void ini_leer_diagonal(Ini *ini, const char *clave, double W[4]);
void ini_leer_texto(Ini *ini, const char *clave, char *dst, size_t n);
// Indice del valor en la lista de opciones. Si la clave no se escribio, *idx no cambia y
// devuelve 1; si el valor no esta en la lista, informa las opciones validas y devuelve 0.
int ini_leer_opcion(Ini *ini, const char *clave, const char *const opciones[], int n, int *idx);

// Marca como leidas todas las claves de [seccion] (las de otro programa).
void ini_ignorar_seccion(Ini *ini, const char *seccion);

// Cada clave de [seccion] se escribe como "seccion.clave = valor" y se aplica como una
// asignacion que pisa o agrega esa clave; las de [seccion] quedan leidas. Se llama antes de leer
// las demas (p. ej. [usb]: lo que cambia con la camara USB).
void ini_superponer_seccion(Ini *ini, const char *seccion);

// Informa las claves que nadie leyo. Devuelve 1 si no hubo ningun error.
int ini_terminar(Ini *ini);
// -------------------------------------------------------------
// Un archivo INI es texto con secciones [nombre] y lineas "clave = valor" (config/torreta.ini).
// Este lector guarda todas las claves como texto ("seccion.clave" -> "valor") y despues cada
// modulo pide las suyas con el tipo que necesita (numero, entero, booleano, texto).
//
// Sin memoria dinamica: las entradas viven en un arreglo fijo dentro de Ini. Los errores no
// cortan la lectura: se informan por stderr, se cuentan y se sigue, para que el usuario vea
// todos los problemas de una vez.
// -------------------------------------------------------------
// Deja el lector vacio, sin claves ni errores.
void ini_iniciar(Ini *ini)
{
    ini->n = 0;
    ini->errores = 0;
}
// -------------------------------------------------------------
// Quita los espacios del comienzo y del final, en el lugar.
static char *recortar(char *s)
{
    while (isspace((unsigned char)*s))
        s++;
    char *f = s + strlen(s);
    while (f > s && isspace((unsigned char)f[-1]))
        *--f = '\0';
    return s;
}
// -------------------------------------------------------------
// Copia un texto truncandolo a n - 1 caracteres y siempre termina en '\0'.
static void copiar(char *dst, size_t n, const char *src)
{
    snprintf(dst, n, "%s", src);
}
// -------------------------------------------------------------
// Guarda (o pisa) el texto de una clave.
static void fijar(Ini *ini, const char *clave, const char *texto, const char *origen)
{
    int i = 0;
    while (i < ini->n && strcmp(ini->e[i].clave, clave))
        i++;
    if (i == ini->n) {
        if (ini->n == INI_MAX_ENTRADAS) {
            fprintf(stderr, "%s: demasiadas claves (maximo %d)\n", origen, INI_MAX_ENTRADAS);
            ini->errores++;
            return;
        }
        ini->n++;
        copiar(ini->e[i].clave, sizeof(ini->e[i].clave), clave);
    }
    copiar(ini->e[i].texto, sizeof(ini->e[i].texto), texto);
    copiar(ini->e[i].origen, sizeof(ini->e[i].origen), origen);
    ini->e[i].usada = 0;
}
// -------------------------------------------------------------
// Valor a la derecha del '=': sin comentario al final y sin comillas. Modifica s.
static char *valor(char *s)
{
    s = recortar(s);
    if (*s == '"') {
        char *fin = strchr(s + 1, '"');
        if (fin)
            *fin = '\0';
        return s + 1;
    }
    for (char *p = s; *p; ++p)
        if ((*p == ';' || *p == '#') && (p == s || isspace((unsigned char)p[-1]))) {
            *p = '\0';
            break;
        }
    return recortar(s);
}
// -------------------------------------------------------------
// Lee el archivo linea por linea: recuerda la seccion vigente y guarda cada clave con el
// nombre "seccion.clave". Devuelve 0 si el archivo no se pudo abrir.
int ini_cargar_archivo(Ini *ini, const char *ruta)
{
    FILE *f = fopen(ruta, "r");
    if (!f) {
        fprintf(stderr, "no se pudo leer la configuracion '%s'\n", ruta);
        ini->errores++;
        return 0;
    }
    char linea[512], seccion[64] = "general", clave[160], origen[160];
    for (int n = 1; fgets(linea, sizeof(linea), f); n++) {
        char *l = recortar(linea);
        if (!*l || *l == ';' || *l == '#')
            continue;
        snprintf(origen, sizeof(origen), "%s:%d", ruta, n);
        if (*l == '[') {
            char *fin = strchr(l, ']');
            if (!fin) {
                fprintf(stderr, "%s: falta ']'\n", origen);
                ini->errores++;
                fclose(f);
                return 0;
            }
            *fin = '\0';
            copiar(seccion, sizeof(seccion), recortar(l + 1));
            continue;
        }
        char *igual = strchr(l, '=');
        if (!igual) {
            fprintf(stderr, "%s: se esperaba clave = valor\n", origen);
            ini->errores++;
            fclose(f);
            return 0;
        }
        *igual = '\0';
        snprintf(clave, sizeof(clave), "%s.%s", seccion, recortar(l));
        fijar(ini, clave, valor(igual + 1), origen);
    }
    fclose(f);
    return 1;
}
// -------------------------------------------------------------
// Una asignacion "seccion.clave=valor" escrita en la linea de comandos: pisa la del archivo.
int ini_asignar(Ini *ini, const char *asignacion, const char *origen)
{
    char buf[512], clave[160];
    copiar(buf, sizeof(buf), asignacion);
    char *igual = strchr(buf, '=');
    if (!igual || igual == buf) {
        fprintf(stderr, "%s: se esperaba seccion.clave=valor en '%s'\n", origen, asignacion);
        ini->errores++;
        return 0;
    }
    *igual = '\0';
    const char *c = recortar(buf);
    if (strchr(c, '.'))
        copiar(clave, sizeof(clave), c);
    else
        snprintf(clave, sizeof(clave), "general.%s", c);
    fijar(ini, clave, recortar(igual + 1), origen);
    return 1;
}
// -------------------------------------------------------------
// Busca una clave y la marca como usada (para avisar despues de las que nadie pidio).
static IniEntrada *tomar(Ini *ini, const char *clave)
{
    for (int i = 0; i < ini->n; ++i)
        if (!strcmp(ini->e[i].clave, clave)) {
            ini->e[i].usada = 1;
            return &ini->e[i];
        }
    return NULL;
}
// -------------------------------------------------------------
// Informa y cuenta un valor que no tiene el tipo esperado.
static void invalido(Ini *ini, const char *clave, const IniEntrada *e, const char *esperado)
{
    fprintf(stderr, "%s: %s = '%s': se esperaba %s\n", e->origen, clave, e->texto, esperado);
    ini->errores++;
}
// -------------------------------------------------------------
// Texto crudo de una clave, o NULL si no existe.
const char *ini_texto(Ini *ini, const char *clave)
{
    const IniEntrada *e = tomar(ini, clave);
    return e ? e->texto : NULL;
}
// -------------------------------------------------------------
// Numero estricto: despues del numero solo pueden quedar espacios. El programa no cambia
// el locale, asi que el separador decimal es siempre el punto.
static int numero(const char *s, double *x)
{
    char *fin;
    errno = 0;
    const double v = strtod(s, &fin);
    if (fin == s || errno == ERANGE)
        return 0;
    while (isspace((unsigned char)*fin))
        fin++;
    if (*fin)
        return 0;
    *x = v;
    return 1;
}
// -------------------------------------------------------------
// Entero estricto: como numero(), pero sin decimales.
static int entero(const char *s, long long *x)
{
    char *fin;
    errno = 0;
    const long long v = strtoll(s, &fin, 10);
    if (fin == s || errno == ERANGE)
        return 0;
    while (isspace((unsigned char)*fin))
        fin++;
    if (*fin)
        return 0;
    *x = v;
    return 1;
}
// -------------------------------------------------------------
// Las funciones ini_leer_* buscan una clave y, si existe y es valida, escriben el valor en x.
// Si no existe, x conserva su valor por defecto: por eso cada modulo llena primero sus
// defectos y despues lee el INI encima.
void ini_leer_double(Ini *ini, const char *clave, double *x)
{
    const IniEntrada *e = tomar(ini, clave);
    if (e && !numero(e->texto, x))
        invalido(ini, clave, e, "un numero");
}
// -------------------------------------------------------------
void ini_leer_float(Ini *ini, const char *clave, float *x)
{
    double v = *x;
    ini_leer_double(ini, clave, &v);
    *x = (float)v;
}
// -------------------------------------------------------------
void ini_leer_int(Ini *ini, const char *clave, int *x)
{
    const IniEntrada *e = tomar(ini, clave);
    long long v;
    if (!e)
        return;
    if (entero(e->texto, &v))
        *x = (int)v;
    else
        invalido(ini, clave, e, "un entero");
}
// -------------------------------------------------------------
void ini_leer_u64(Ini *ini, const char *clave, uint64_t *x)
{
    const IniEntrada *e = tomar(ini, clave);
    long long v;
    if (!e)
        return;
    if (entero(e->texto, &v) && v >= 0)
        *x = (uint64_t)v;
    else
        invalido(ini, clave, e, "un entero no negativo");
}
// -------------------------------------------------------------
void ini_leer_bool(Ini *ini, const char *clave, int *x)
{
    const IniEntrada *e = tomar(ini, clave);
    if (!e)
        return;
    char t[16];
    size_t i = 0;
    for (; e->texto[i] && i < sizeof(t) - 1; ++i)
        t[i] = (char)tolower((unsigned char)e->texto[i]);
    t[i] = '\0';
    if (!strcmp(t, "true") || !strcmp(t, "si") || !strcmp(t, "1"))
        *x = 1;
    else if (!strcmp(t, "false") || !strcmp(t, "no") || !strcmp(t, "0"))
        *x = 0;
    else
        invalido(ini, clave, e, "true o false");
}
// -------------------------------------------------------------
// Una matriz diagonal 2x2 escrita como "a, b" (los dos elementos de la diagonal).
void ini_leer_diagonal(Ini *ini, const char *clave, double W[4])
{
    const IniEntrada *e = tomar(ini, clave);
    if (!e)
        return;
    char a[256], b[256];
    const char *coma = strchr(e->texto, ',');
    copiar(a, sizeof(a), e->texto);
    if (coma) {
        a[coma - e->texto] = '\0';
        copiar(b, sizeof(b), coma + 1);
    } else
        copiar(b, sizeof(b), e->texto);
    double wa, wb;
    if (numero(a, &wa) && numero(b, &wb)) {
        W[0] = wa;
        W[1] = W[2] = 0.0;
        W[3] = wb;
    } else
        invalido(ini, clave, e, "un numero o dos separados por coma");
}
// -------------------------------------------------------------
// Texto de una clave, copiado a dst (truncado a n - 1 caracteres).
void ini_leer_texto(Ini *ini, const char *clave, char *dst, size_t n)
{
    const IniEntrada *e = tomar(ini, clave);
    if (e)
        copiar(dst, n, e->texto);
}
// -------------------------------------------------------------
// Una clave que debe ser una de varias palabras (por ejemplo "laser" u "objeto"): devuelve en
// idx su posicion en la lista de opciones.
int ini_leer_opcion(Ini *ini, const char *clave, const char *const opciones[], int n, int *idx)
{
    const IniEntrada *e = tomar(ini, clave);
    if (!e)
        return 1;
    for (int i = 0; i < n; ++i)
        if (!strcmp(e->texto, opciones[i])) {
            *idx = i;
            return 1;
        }
    fprintf(stderr, "%s: %s = '%s': se esperaba ", e->origen, clave, e->texto);
    for (int i = 0; i < n; ++i)
        fprintf(stderr, "%s%s", i ? " | " : "", opciones[i]);
    fprintf(stderr, "\n");
    ini->errores++;
    return 0;
}
// -------------------------------------------------------------
// Marca como usadas todas las claves de una seccion que este programa no lee (para que no se
// informen como desconocidas).
void ini_ignorar_seccion(Ini *ini, const char *seccion)
{
    const size_t n = strlen(seccion);
    for (int i = 0; i < ini->n; ++i)
        if (!strncmp(ini->e[i].clave, seccion, n) && ini->e[i].clave[n] == '.')
            ini->e[i].usada = 1;
}
// -------------------------------------------------------------
// Aplica cada clave de [seccion] como una asignacion "seccion.clave=valor" (sin seccion, de
// [general]) y la deja leida. La copia conserva el origen del texto: si nadie la pide, el mensaje
// dice donde se escribio.
void ini_superponer_seccion(Ini *ini, const char *seccion)
{
    const size_t n = strlen(seccion);
    const int n0 = ini->n; // las que agrega fijar() son de otras secciones
    for (int i = 0; i < n0; ++i) {
        IniEntrada *e = &ini->e[i];
        if (strncmp(e->clave, seccion, n) || e->clave[n] != '.')
            continue;
        const char *resto = e->clave + n + 1;
        char clave[160], texto[256], de[160];
        if (strchr(resto, '.'))
            copiar(clave, sizeof(clave), resto);
        else
            snprintf(clave, sizeof(clave), "general.%s", resto);
        copiar(texto, sizeof(texto), e->texto);
        copiar(de, sizeof(de), e->origen);
        e->usada = 1;
        fijar(ini, clave, texto, de);
    }
}
// -------------------------------------------------------------
// Informa las claves que nadie pidio (probablemente mal escritas) y devuelve cuantos errores
// hubo en total.
int ini_terminar(Ini *ini)
{
    for (int i = 0; i < ini->n; ++i)
        if (!ini->e[i].usada) {
            fprintf(stderr, "%s: clave desconocida '%s'\n", ini->e[i].origen, ini->e[i].clave);
            ini->errores++;
        }
    return ini->errores == 0;
}
// ==========================================================================================
// Variables globales:
// -------------------------------------------------------------
// pi/5_dashboard/pagina.html, embebida por cmake/embeber.cmake (pagina_embebida.c, en el build).
extern "C" {
extern const unsigned char pagina_html[];
extern const size_t pagina_html_n;
}
// -------------------------------------------------------------
// Parametros del detector (pi/1_percepcion/detector.h), leidos de vivo.cvproj.
Parametros gParametros;

namespace { // Agrupa los nombres y variables del archivo (como en la ESP32).
// ==========================================================================================
// Constantes y estado del programa:
// -------------------------------------------------------------
const char *const RUTA_AJUSTES = "config/ajustes.ini";
const char *const MARCA_NIVEL4 = "config/arranque_nivel4";
const double SONDEO_S = 0.3;        // escucha de la ESP32 al arrancar
const int ESPERA_ACCION_MS = 300;   // para que salga la respuesta HTTP antes de terminar
const int REVISAR_CVPROJ = 10;      // cada cuantos cuadros se mira si cambio config/cvproj.txt
// -------------------------------------------------------------
// Ctrl+C o la parada de systemd (SIGINT/SIGTERM): el lazo principal termina al final del cuadro.
std::atomic<bool> interrumpido{false};
extern "C" void al_interrumpir(int) { interrumpido = true; }
// -------------------------------------------------------------
// Hora (s) del reloj de la Raspberry en que van la llegada de los reportes y la captura de los
// cuadros: CLOCK_BOOTTIME (uart_ahora, torreta.h). Fuera de Linux no hay puerto serie: el programa
// corre sin ESP32.
double ahora_s() { return uart_ahora(); }
// ==========================================================================================
// Configuracion:
// -------------------------------------------------------------
// Toda la configuracion del programa (parametros.ini + ajustes.ini + linea de comandos):
struct Config {
    MpcConfig mpc;
    ConfigEKF ekf;
    ConfigSeguimiento seg;
    ParamsDashboard dash;
    int nivel = 0;
    char perfil[8] = "laser"; // laser (detector cvproj), avion (avion.h) o general (general.h)
    char puerto[64] = "/dev/serial0";
    int ancho = 640, alto = 480;
    double fps = 50;
    char camara[256] = "";
    int shutter = 10000;     // exposicion con que parte la camara; despues la ajusta el detector
    double ganancia = 8;
    double latencia_camara = 0;
    char cvproj[256] = "config/cvproj.txt";
    double sigma_px = 1.5;
    ParametrosAvion avion;   // [avion], solo con perfil = avion
    ParametrosGeneral kcf;   // [kcf], solo con perfil = general
    std::vector<std::pair<std::string, std::string>> ajustables; // clave y valor vigente, para /sistema
};
// -------------------------------------------------------------
// Ini pesa ~250 kB: va estatico, no en la pila.
Ini ini;
// -------------------------------------------------------------
// Avisa si parametros.ini no coincide con lo que se grabo en la ESP32 (parametros.h): manda la
// ESP32, y la Pi planifica con los mismos valores que ella ejecuta.
void comparar(const char *clave, double valor_h)
{
    double x = valor_h;
    ini_leer_double(&ini, clave, &x);
    if (std::fabs(x - valor_h) > 1e-9)
        std::fprintf(stderr, "torreta: %s = %g en el ini, pero la ESP32 se compilo con %g (parametros.h): se usa %g\n",
                     clave, x, valor_h, valor_h);
}
// -------------------------------------------------------------
// Lee toda la configuracion en c: el archivo, despues las asignaciones, y cada seccion con sus
// valores por defecto. Devuelve false si algo no carga (los errores se informan por stderr).
bool cargar(const char *ruta, const std::vector<std::string> &asignaciones, Config &c)
{
    ini_iniciar(&ini);
    if (!ini_cargar_archivo(&ini, ruta)) {
        std::fprintf(stderr, "torreta: no se pudo leer %s\n", ruta);
        return false;
    }
    for (const std::string &a : asignaciones)
        if (!ini_asignar(&ini, a.c_str(), "ajustes o linea de comandos")) {
            std::fprintf(stderr, "torreta: asignacion sin '=': %s\n", a.c_str());
            return false;
        }

    // [camara], [mpc], [actuador], [limites]: el MPC con los valores de la ESP32.
    c.mpc = torreta_config_mpc();
    ini_leer_double(&ini, "camara.fu", &c.mpc.geo.fu);
    ini_leer_double(&ini, "camara.fv", &c.mpc.geo.fv);
    ini_leer_double(&ini, "camara.cu", &c.mpc.geo.cu);
    ini_leer_double(&ini, "camara.cv", &c.mpc.geo.cv);
    ini_leer_double(&ini, "mpc.latencia", &c.mpc.latencia);
    ini_leer_double(&ini, "mpc.W_u", &c.mpc.W_u);
    ini_leer_double(&ini, "mpc.r_fov", &c.mpc.r_fov);
    comparar("actuador.u_max", U_MAX);
    comparar("actuador.qd_max", QD_MAX);
    comparar("actuador.frenado", FRENADO);
    comparar("limites.pan_min", Q_MIN_PAN);
    comparar("limites.pan_max", Q_MAX_PAN);
    comparar("limites.tilt_min", Q_MIN_TILT);
    comparar("limites.tilt_max", Q_MAX_TILT);
    comparar("limites.margen", MARGEN_LIMITE);

    // [ekf]
    c.ekf = ekf_config_por_defecto();
    ini_leer_double(&ini, "ekf.tau_m", &c.ekf.tau_m);
    ini_leer_double(&ini, "ekf.sigma_m", &c.ekf.sigma_m);
    ini_leer_double(&ini, "ekf.sigma_q", &c.ekf.sigma_q);
    ini_leer_bool(&ini, "ekf.adaptativo", &c.ekf.adaptativo);
    ini_leer_int(&ini, "ekf.max_fallos", &c.ekf.max_fallos);
    ini_leer_double(&ini, "ekf.sigma_perdido", &c.ekf.sigma_perdido);

    // [solver]: tiene que ser el del solver generado.
    int N = MPC_GEN_N;
    ini_leer_double(&ini, "solver.fps", &c.fps);
    ini_leer_int(&ini, "solver.N", &N);
    bool ok = true;
    if (std::fabs(1.0 / c.fps - MPC_GEN_TS) > 1e-9 || N != MPC_GEN_N) {
        std::fprintf(stderr, "torreta: solver.fps = %g y solver.N = %d, pero el solver se genero con T_s = %g s y N = %d"
                             " (regenerarlo con pi/3_control/codegen/mpc.py)\n", c.fps, N, MPC_GEN_TS, MPC_GEN_N);
        ok = false;
    }

    // [vivo]
    ini_leer_int(&ini, "vivo.nivel", &c.nivel);
    ini_leer_texto(&ini, "vivo.puerto", c.puerto, sizeof c.puerto);
    ini_leer_int(&ini, "vivo.ancho", &c.ancho);
    ini_leer_int(&ini, "vivo.alto", &c.alto);
    ini_leer_texto(&ini, "vivo.camara", c.camara, sizeof c.camara);
    ini_leer_int(&ini, "vivo.shutter", &c.shutter);
    ini_leer_double(&ini, "vivo.ganancia", &c.ganancia);
    ini_leer_double(&ini, "vivo.latencia_camara", &c.latencia_camara);
    ini_leer_texto(&ini, "vivo.cvproj", c.cvproj, sizeof c.cvproj);
    ini_leer_double(&ini, "vivo.sigma_px", &c.sigma_px);
    ini_leer_texto(&ini, "vivo.perfil", c.perfil, sizeof c.perfil);
    const bool es_avion = !std::strcmp(c.perfil, "avion");
    const bool es_general = !std::strcmp(c.perfil, "general");
    if (std::strcmp(c.perfil, "laser") != 0 && !es_avion && !es_general) {
        std::fprintf(stderr, "torreta: vivo.perfil = %s no existe (laser, avion o general)\n", c.perfil);
        ok = false;
    }

    // [avion]: detector del perfil avion (pi/1_percepcion/avion.h). Con otro perfil no se lee.
    if (es_avion) {
        ParametrosAvion &a = c.avion;
        ini_leer_int(&ini, "avion.tono_min", &a.tonoMin);
        ini_leer_int(&ini, "avion.tono_max", &a.tonoMax);
        ini_leer_int(&ini, "avion.saturacion_min", &a.saturacionMin);
        ini_leer_int(&ini, "avion.brillo_min", &a.brilloMin);
        ini_leer_double(&ini, "avion.area_min_milesimas", &a.areaMinMilesimas);
        ini_leer_int(&ini, "avion.radio_min", &a.radioMin);
        ini_leer_int(&ini, "avion.perdidos_max", &a.perdidosMax);
        if (a.tonoMin < 0 || a.tonoMin > 179 || a.tonoMax < 0 || a.tonoMax > 179 || a.saturacionMin < 0
            || a.saturacionMin > 255 || a.brilloMin < 0 || a.brilloMin > 255 || !(a.areaMinMilesimas > 0)
            || a.radioMin <= 0 || a.perdidosMax < 1) {
            std::fprintf(stderr, "torreta: avion: tono de 0 a 179, saturacion y brillo de 0 a 255,"
                                 " area_min_milesimas > 0, radio_min > 0 y perdidos_max >= 1\n");
            ok = false;
        }
    } else {
        ini_ignorar_seccion(&ini, "avion");
    }

    // [kcf]: seguidor del perfil general (pi/1_percepcion/general.h). Con otro perfil no se lee.
    if (es_general) {
        ParametrosGeneral &g = c.kcf;
        ini_leer_float(&ini, "kcf.interp_factor", &g.interpFactor);
        ini_leer_float(&ini, "kcf.padding", &g.padding);
        ini_leer_int(&ini, "kcf.template_size", &g.templateSize);
        ini_leer_float(&ini, "kcf.scale_step", &g.scaleStep);
        ini_leer_float(&ini, "kcf.psr_min", &g.psrMin);
        ini_leer_float(&ini, "kcf.psr_caida", &g.psrCaida);
        ini_leer_float(&ini, "kcf.psr_caida_sin_colores", &g.psrCaidaSinColores);
        ini_leer_int(&ini, "kcf.perdidos_ampliar", &g.perdidosAmpliar);
        ini_leer_int(&ini, "kcf.ventanas_por_cuadro", &g.ventanasPorCuadro);
        ini_leer_float(&ini, "kcf.paso_frac", &g.pasoFrac);
        ini_leer_float(&ini, "kcf.psr_reenganche", &g.psrReenganche);
        ini_leer_float(&ini, "kcf.parecido_min", &g.parecidoMin);
        if (!(g.interpFactor > 0 && g.interpFactor <= 1) || !(g.padding > 1) || g.templateSize < 16
            || !(g.scaleStep >= 1) || !(g.psrMin > 0) || !(g.psrCaida >= 0 && g.psrCaida < 1)
            || !(g.psrCaidaSinColores >= 0 && g.psrCaidaSinColores < 1)
            || g.perdidosAmpliar < 1 || g.ventanasPorCuadro < 1 || !(g.pasoFrac > 0 && g.pasoFrac <= 1)
            || !(g.psrReenganche >= 0 && g.psrReenganche <= 1) || !(g.parecidoMin >= 0 && g.parecidoMin <= 1)) {
            std::fprintf(stderr, "torreta: kcf: interp_factor en (0, 1], padding > 1, template_size >= 16,"
                                 " scale_step >= 1, psr_min > 0, psr_caida y psr_caida_sin_colores en [0, 1), perdidos_ampliar y"
                                 " ventanas_por_cuadro >= 1, paso_frac en (0, 1], psr_reenganche y parecido_min en [0, 1]\n");
            ok = false;
        }
    } else {
        ini_ignorar_seccion(&ini, "kcf");
    }

    // [seguimiento.<perfil>]: supervisor del EKF (seguimiento.h). Solo se lee la
    // seccion del perfil elegido; las de los otros perfiles quedan para cuando se elijan.
    c.seg = seguimiento_config_por_defecto();
    for (const char *p : {"laser", "avion", "general"}) {
        char sec[32];
        std::snprintf(sec, sizeof sec, "seguimiento.%s", p);
        if (std::strcmp(p, c.perfil) != 0) {
            ini_ignorar_seccion(&ini, sec);
            continue;
        }
        const std::string pre = std::string(sec) + ".";
        ini_leer_double(&ini, (pre + "t_prediccion").c_str(), &c.seg.t_prediccion);
        ini_leer_double(&ini, (pre + "deriva_max").c_str(), &c.seg.deriva_max);
        ini_leer_double(&ini, (pre + "t_cero").c_str(), &c.seg.t_cero);
        ini_leer_int(&ini, (pre + "confirmar").c_str(), &c.seg.confirmar);
        ini_leer_double(&ini, (pre + "radio_confirmar").c_str(), &c.seg.radio_confirmar);
    }
    if (!(c.seg.t_prediccion >= 0.0) || !(c.seg.deriva_max > 0.0) || !(c.seg.radio_confirmar > 0.0)
        || !(c.seg.t_cero > c.seg.t_prediccion) || c.seg.confirmar < 2 || c.seg.confirmar > SEG_CONFIRMAR_MAX) {
        std::fprintf(stderr, "torreta: seguimiento.%s: t_prediccion >= 0, deriva_max > 0, radio_confirmar > 0,"
                     " t_cero > t_prediccion y confirmar de 2 a %d\n", c.perfil, SEG_CONFIRMAR_MAX);
        ok = false;
    }
    if (c.nivel < 0 || c.nivel > 4) {
        std::fprintf(stderr, "torreta: vivo.nivel = %d (va de 0 a 4)\n", c.nivel);
        ok = false;
    }
    if (c.ancho != 640 || c.alto <= 0 || c.alto % 2) {
        std::fprintf(stderr, "torreta: el detector trabaja a 640 px de ancho y el alto tiene que ser par\n");
        ok = false;
    }
    if (std::strstr(c.camara, "--shutter") || std::strstr(c.camara, "--gain")) {
        std::fprintf(stderr, "torreta: vivo.camara no lleva --shutter ni --gain: van en vivo.shutter y vivo.ganancia"
                             " (el detector los ajusta)\n");
        ok = false;
    }

    // [dashboard]
    ParamsDashboard &d = c.dash;
    std::memset(&d, 0, sizeof d);
    d.habilitado = 1;
    d.puerto = 8080;
    std::snprintf(d.escucha, sizeof d.escucha, "127.0.0.1");
    d.clientes_max = 4;
    d.formato = VIDEO_MJPEG;
    d.calidad_jpeg = 80;
    d.fps_max = 30;
    d.hz_paneles = 10;
    ini_leer_bool(&ini, "dashboard.habilitado", &d.habilitado);
    ini_leer_int(&ini, "dashboard.puerto", &d.puerto);
    ini_leer_texto(&ini, "dashboard.escucha", d.escucha, sizeof d.escucha);
    ini_leer_int(&ini, "dashboard.clientes_max", &d.clientes_max);
    ini_leer_int(&ini, "dashboard.calidad_jpeg", &d.calidad_jpeg);
    ini_leer_double(&ini, "dashboard.fps_max", &d.fps_max);
    ini_leer_double(&ini, "dashboard.hz_paneles", &d.hz_paneles);
    std::snprintf(d.ajustes, sizeof d.ajustes, "%s", RUTA_AJUSTES);

    // Valores vigentes de lo que la pagina puede cambiar (ya leidos arriba).
    c.ajustables.clear();
    for (int i = 0; PARAMS_CLAVES_AJUSTE[i]; ++i) {
        const char *t = ini_texto(&ini, PARAMS_CLAVES_AJUSTE[i]);
        c.ajustables.emplace_back(PARAMS_CLAVES_AJUSTE[i], t ? t : "");
    }

    ini_ignorar_seccion(&ini, "esp32"); // solo el firmware
    return ini_terminar(&ini) && ok;
}
// -------------------------------------------------------------
// Lineas seccion.clave=valor de un archivo de ajustes (vacio si no existe).
std::vector<std::string> leerAjustes(const char *ruta)
{
    std::vector<std::string> v;
    std::ifstream f(ruta);
    for (std::string l; std::getline(f, l);) {
        if (!l.empty() && l.back() == '\r') l.pop_back();
        if (!l.empty() && l[0] != ';' && l[0] != '#') v.push_back(l);
    }
    return v;
}
// ==========================================================================================
// Clases:
// -------------------------------------------------------------
// Camara de la Pi: rpicam-vid entrega YUV420 crudo por un pipe. Sin SensorTimestamp: la captura es
// la llegada menos la latencia supuesta. rpicam-vid no cambia la exposicion en marcha: para eso se
// reinicia (reabrir).
class Camara {
public:
    ~Camara() { cerrar(); }
    // Lanza rpicam-vid con la exposicion e (false si no se pudo).
    bool abrir(int ancho, int alto, double fps, const char *opciones, const Exposicion &e)
    {
        ancho_ = ancho;
        alto_ = alto;
        fps_ = fps;
        opciones_ = opciones;
        const std::string op = conDenoise(opciones_, e.denoiseColor);
        char cmd[640];
        std::snprintf(cmd, sizeof cmd,
                      "rpicam-vid -n -t 0 --codec yuv420 --flush --width %d --height %d --framerate %g"
                      " --shutter %d --gain %.1f %s -o - " SIN_STDERR,
                      ancho, alto, fps, e.shutter, e.ganancia, op.c_str());
#ifdef _WIN32
        pipe_ = popen(cmd, "rb");
#else
        pipe_ = popen(cmd, "r");
#endif
        return pipe_ != nullptr;
    }
    // Otra exposicion. Se botan los primeros cuadros, mientras la camara aplica los controles.
    bool reabrir(const Exposicion &e)
    {
        cerrar();
        if (!abrir(ancho_, alto_, fps_, opciones_.c_str(), e)) return false;
        cv::Mat descarte;
        for (int i = 0; i < 2; ++i)
            if (!siguiente(descarte)) return false;
        return true;
    }
    // Al cerrar el pipe rpicam-vid termina; pclose espera a que suelte la camara.
    void cerrar()
    {
        if (pipe_) pclose(pipe_);
        pipe_ = nullptr;
    }
    // Un cuadro nuevo en bgr (un cv::Mat nuevo por cuadro: el publicador conserva el anterior).
    // false si rpicam-vid termino.
    bool siguiente(cv::Mat &bgr)
    {
        cv::Mat yuv(alto_ * 3 / 2, ancho_, CV_8UC1);
        if (!pipe_ || std::fread(yuv.data, 1, yuv.total(), pipe_) != yuv.total()) return false;
        bgr = cv::Mat();
        cv::cvtColor(yuv, bgr, cv::COLOR_YUV2BGR_I420);
        return true;
    }

private:
    // Las opciones con --denoise cdn_off en vez del valor que traigan (o agregado), si no va el
    // denoise de color. Con denoiseColor quedan tal cual.
    static std::string conDenoise(const std::string &op, bool denoiseColor)
    {
        if (denoiseColor) return op;
        const size_t i = op.find("--denoise");
        if (i == std::string::npos) return op + " --denoise cdn_off";
        size_t ini = op.find_first_not_of(' ', i + 9), fin = op.find(' ', ini);
        if (ini == std::string::npos) ini = fin = op.size();
        if (fin == std::string::npos) fin = op.size();
        return op.substr(0, i) + "--denoise cdn_off" + op.substr(fin);
    }

    std::FILE *pipe_ = nullptr;
    int ancho_ = 0, alto_ = 0;
    double fps_ = 0;
    std::string opciones_;
};
// -------------------------------------------------------------
// UART: un hilo lee sin parar y sella cada lectura con su hora; el principal las pasa a la torreta
// (que no es de varios hilos) antes de cada cuadro.
class LectorUart {
public:
    // Lanza el hilo lector (si la UART esta abierta); el destructor lo detiene y lo espera.
    explicit LectorUart(int fd) : fd_(fd)
    {
        if (fd_ >= 0) hilo_ = std::thread(&LectorUart::bucle, this);
    }
    ~LectorUart()
    {
        correr_ = false;
        if (hilo_.joinable()) hilo_.join();
    }
    // Entrega a la torreta lo leido desde la llamada anterior.
    void vaciar(Torreta &t)
    {
        std::vector<Lectura> v;
        {
            std::lock_guard<std::mutex> g(m_);
            v.swap(cola_);
        }
        for (const Lectura &l : v) torreta_recibir(&t, l.b.data(), (int)l.b.size(), l.t);
    }

private:
    struct Lectura {
        double t;
        std::vector<uint8_t> b;
    };
    // Hilo lector: lee la UART sin parar y guarda cada lectura con su hora de llegada.
    void bucle()
    {
        uint8_t b[512];
        while (correr_) {
            const int n = uart_leer(fd_, b, sizeof b);
            if (n > 0) {
                const double t = ahora_s();
                std::lock_guard<std::mutex> g(m_);
                if (cola_.size() < 2000) cola_.push_back({t, std::vector<uint8_t>(b, b + n)});
            } else {
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        }
    }
    int fd_;
    std::atomic<bool> correr_{true};
    std::mutex m_;
    std::vector<Lectura> cola_;
    std::thread hilo_;
};
// -------------------------------------------------------------
// Detector del perfil elegido:
//  - laser: cvproj, con sus parametros en config/cvproj.txt (se recargan si cambia el archivo).
//    Usa la puerta del EKF y ajusta la exposicion (ver exposicionPedida).
//  - avion: avion.h, con los parametros de [avion]. Sin puerta ni ajuste de exposicion.
//  - general: general.h (KCF sobre el recuadro elegido en el dashboard), con los parametros de
//    [kcf]. De la puerta del EKF usa solo el pixel predicho, para anclar la busqueda al perderse.
class Deteccion {
public:
    // Prepara el detector del perfil. Laser: lee los parametros (o crea el archivo con los valores
    // por defecto).
    Deteccion(const Config &c, const Exposicion &inicial)
        : archivo_(c.cvproj),
          perfil_(!std::strcmp(c.perfil, "avion") ? Perfil::Avion : !std::strcmp(c.perfil, "general") ? Perfil::General : Perfil::Laser)
    {
        if (perfil_ == Perfil::Avion) {
            avion_.fijarParametros(c.avion);
            return;
        }
        if (perfil_ == Perfil::General) {
            general_.fijarParametros(c.kcf);
            std::snprintf(estado_, sizeof estado_, "%s", general_.textoEstado());
            return;
        }
        recargarSiCambio();
        if (mtime_ == 0) { // sin archivo: se crea con los valores por defecto
            gParametros.escribirArchivo(archivo_);
            recargarSiCambio();
        }
        det_.iniciarCamara(c.fps, inicial);
    }
    // Detecta en el cuadro completo. Devuelve si hubo blanco; z, confianza y caja.
    bool procesar(const cv::Mat &bgr, double z[2], double &confianza, double caja[4])
    {
        if (perfil_ == Perfil::Avion) return procesarAvion(bgr, z, caja);
        if (perfil_ == Perfil::General) return procesarGeneral(bgr, z, confianza, caja);
        if (++desde_revision_ >= REVISAR_CVPROJ) {
            desde_revision_ = 0;
            recargarSiCambio();
        }
        const Candidato g = det_.procesar(bgr);
        const int n = (int)det_.candidatos().size();
        if (!g.esLaser) {
            std::snprintf(estado_, sizeof estado_, "BUSCANDO (%d cand)", n);
            return false;
        }
        z[0] = g.x;
        z[1] = g.y;
        confianza = std::min(g.puntaje / 100.0, 1.0);
        const double r = std::max(3.0, std::sqrt(g.areaCirculoMin / CV_PI));
        caja[0] = g.x - r;
        caja[1] = g.y - r;
        caja[2] = caja[3] = 2 * r;
        std::snprintf(estado_, sizeof estado_, "LASER %.0f pts (%d)%s", g.puntaje, n, g.enPuerta ? " P" : "");
        return true;
    }
    // Candidatos del laser sobre el video (avion y general no dibujan: la pagina ya muestra su caja)
    void dibujar(cv::Mat &img) const { if (perfil_ == Perfil::Laser) det_.dibujar(img); }
    void fijarPuerta(const double s[2], const double S[4], double chi2)
    {
        if (perfil_ == Perfil::Laser) det_.fijarPuerta(s, S, chi2);
        else if (perfil_ == Perfil::General) general_.fijarPrediccion((float)s[0], (float)s[1]);
    }
    // true si el detector pide otra exposicion (hay que reiniciar la camara con e)
    bool exposicionPedida(Exposicion &e) { return perfil_ == Perfil::Laser && det_.exposicionPedida(e); }
    // Recuadro pedido desde el dashboard (POST /seleccion): el blanco nuevo del perfil general. Con
    // otro perfil se descarta.
    void seleccionar(const int r[4], const cv::Mat &bgr)
    {
        if (perfil_ != Perfil::General) return;
        if (general_.seleccionar(cv::Rect(r[0], r[1], r[2], r[3]), bgr))
            std::printf("general: blanco nuevo %d %d %d %d\n", r[0], r[1], r[2], r[3]);
        else
            std::printf("general: recuadro ignorado (menos de 8 px por lado dentro del cuadro)\n");
        std::snprintf(estado_, sizeof estado_, "%s", general_.textoEstado());
    }
    const char *estado() const { return estado_; }

private:
    // Avion: z es el centroide y la caja, la de la mancha. Sin puntaje: la confianza queda sin dato.
    bool procesarAvion(const cv::Mat &bgr, double z[2], double caja[4])
    {
        const DeteccionAvion a = avion_.procesar(bgr);
        if (!a.hay) {
            std::snprintf(estado_, sizeof estado_, "BUSCANDO (%d cand)", a.candidatos);
            return false;
        }
        z[0] = a.x;
        z[1] = a.y;
        caja[0] = a.caja.x;
        caja[1] = a.caja.y;
        caja[2] = a.caja.width;
        caja[3] = a.caja.height;
        std::snprintf(estado_, sizeof estado_, "AVION (%d cand)", a.candidatos);
        return true;
    }
    // General: z es el centro de la caja del KCF; confianza = PSR / 10 (10 es un pico "ideal").
    bool procesarGeneral(const cv::Mat &bgr, double z[2], double &confianza, double caja[4])
    {
        const DeteccionGeneral g = general_.procesar(bgr);
        std::snprintf(estado_, sizeof estado_, "%s", general_.textoEstado());
        if (!g.hay) return false;
        z[0] = g.x;
        z[1] = g.y;
        confianza = std::min(g.psr / 10.0, 1.0);
        caja[0] = g.caja.x;
        caja[1] = g.caja.y;
        caja[2] = g.caja.width;
        caja[3] = g.caja.height;
        return true;
    }
    // Relee el archivo de parametros si cambio su fecha de modificacion.
    void recargarSiCambio()
    {
        struct stat st;
        if (stat(archivo_.c_str(), &st) != 0) return;
        const long long t = (long long)st.st_mtime;
        if (t == mtime_) return;
        mtime_ = t;
        gParametros.leerArchivo(archivo_);
        std::fprintf(stderr, "cvproj: parametros de %s\n", archivo_.c_str());
    }
    enum class Perfil { Laser, Avion, General };
    std::string archivo_;
    Perfil perfil_;
    DetectorLaser det_;
    DetectorAvion avion_;
    SeguidorGeneral general_;
    long long mtime_ = 0;
    int desde_revision_ = 0;
    char estado_[24] = "-";
};
// ==========================================================================================
// Funciones del dashboard:
// -------------------------------------------------------------
// GET /sistema: lo que la pagina muestra de la configuracion y el chequeo de la ESP32 al arrancar.
// -------------------------------------------------------------
// Texto como cadena JSON (con comillas y escapes).
std::string jsonTexto(const std::string &s)
{
    std::string r = "\"";
    for (char ch : s) {
        if (ch == '"' || ch == '\\') r += '\\';
        if ((unsigned char)ch >= 0x20) r += ch;
    }
    return r + "\"";
}
// -------------------------------------------------------------
// JSON completo de GET /sistema (configuracion, estado de la ESP32 y limites del MPC).
std::string jsonSistema(const Config &c, bool abierto, const Torreta &t)
{
    char num[256];
    std::string j = "{\"perfil\":" + jsonTexto(c.perfil) + ",\"perfil_ekf\":\"singer\",\"fuente\":\"picam\"";
    std::snprintf(num, sizeof num, ",\"nivel\":%d,\"fps\":%.1f,\"puerto\":", c.nivel, c.fps);
    j += num + jsonTexto(c.puerto) + ",\"ajustes\":{";
    for (size_t i = 0; i < c.ajustables.size(); ++i)
        j += (i ? "," : "") + jsonTexto(c.ajustables[i].first) + ":" + jsonTexto(c.ajustables[i].second);
    int banderas = 0;
    double q[2] = {NAN, NAN};
    if (t.hist_n > 0) {
        const Estado &e = t.hist[(t.hist_pos + TORRETA_HISTORIA - 1) % TORRETA_HISTORIA];
        banderas = e.flags;
        q[0] = e.q_enc[0];
        q[1] = e.q_enc[1];
    }
    std::snprintf(num, sizeof num, "},\"esp32\":{\"abierto\":%s,\"telemetrias\":%d,\"banderas\":%d,\"q\":[",
                  abierto ? "true" : "false", t.hist_n, banderas);
    j += num;
    for (int k = 0; k < 2; ++k) {
        if (std::isfinite(q[k])) std::snprintf(num, sizeof num, "%s%.4f", k ? "," : "", q[k]);
        else std::snprintf(num, sizeof num, "%snull", k ? "," : "");
        j += num;
    }
    // Recorrido del MPC (limites - margen), rad: pan_min, pan_max, tilt_min, tilt_max.
    std::snprintf(num, sizeof num, "]},\"limites\":[%.4f,%.4f,%.4f,%.4f]}", c.mpc.q_min[0], c.mpc.q_max[0],
                  c.mpc.q_min[1], c.mpc.q_max[1]);
    return j + num;
}
// -------------------------------------------------------------
// Por que no se puede pasar al nivel 4 (nullptr si se puede): la misma regla que la pagina.
const char *motivoNoNivel4(int fd, const Torreta &t, double ahora)
{
    if (fd < 0) return "la UART no esta abierta";
    if (t.hist_n == 0 || ahora - t.t_llegada > REGISTRAR_ESP_VIGENTE) return "sin telemetria reciente de la ESP32";
    const Estado &e = t.hist[(t.hist_pos + TORRETA_HISTORIA - 1) % TORRETA_HISTORIA];
    if (e.flags & (ESTADO_SIN_ENC_PAN | ESTADO_SIN_ENC_TILT)) return "un encoder no responde";
    if (e.flags & (ESTADO_FALLA_DRV_PAN | ESTADO_FALLA_DRV_TILT)) return "un driver esta en falla";
    return nullptr;
}

} // namespace
// ==========================================================================================
// Main:
// Arranque (pasos 1 a 4) y lazo principal, un cuadro por vuelta (paso 5).
int main(int argc, char **argv)
{
    // 1. Configuracion: parametros.ini + ajustes.ini + linea de comandos.
    const char *ruta = "config/parametros.ini";
    std::vector<std::string> asignaciones;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--config") && i + 1 < argc)
            ruta = argv[++i];
        else if (std::strchr(argv[i], '='))
            asignaciones.push_back(argv[i]);
        else {
            std::fprintf(stderr, "uso: torreta [--config config/parametros.ini] [seccion.clave=valor ...]\n");
            return 1;
        }
    }
    if (std::ifstream(MARCA_NIVEL4).good()) {
        std::remove(MARCA_NIVEL4);
        asignaciones.push_back("vivo.nivel=4");
        std::printf("torreta: arranque en nivel 4 pedido desde el dashboard\n");
    }
    std::vector<std::string> todas = leerAjustes(RUTA_AJUSTES);
    const bool hay_ajustes = !todas.empty();
    todas.insert(todas.end(), asignaciones.begin(), asignaciones.end());
    static Config cfg;
    if (!cargar(ruta, todas, cfg)) {
        if (!hay_ajustes) return 1;
        std::fprintf(stderr, "torreta: %s no carga; se aparta y se arranca sin ajustes\n", RUTA_AJUSTES);
        std::rename(RUTA_AJUSTES, (std::string(RUTA_AJUSTES) + ".rechazado").c_str());
        if (!cargar(ruta, asignaciones, cfg)) return 1;
    }

    // 2. Torreta (EKF + MPC) y UART.
    static Torreta tor;
    if (!torreta_iniciar(&tor, &cfg.mpc, &cfg.ekf, &cfg.seg)) {
        std::fprintf(stderr, "torreta: no se pudo iniciar el MPC (mpc.latencia en ms enteros, solver generado)\n");
        return 1;
    }
    const int fd = uart_abrir(cfg.puerto);
    LectorUart lector(fd);
    std::this_thread::sleep_for(std::chrono::milliseconds((int)(SONDEO_S * 1e3)));
    lector.vaciar(tor);
    std::printf("torreta: ESP32 en %s: %s, %d reportes al arrancar\n", cfg.puerto, fd >= 0 ? "abierto" : "no abre",
                tor.hist_n);
    int nivel = cfg.nivel;
    const bool bloqueado = nivel == 4;
    if (bloqueado && fd < 0) {
        std::fprintf(stderr, "torreta: el nivel 4 necesita la UART %s\n", cfg.puerto);
        return 1;
    }

    // 3. Dashboard.
    std::unique_ptr<Publicador> pub;
    if (cfg.dash.habilitado) {
        pub.reset(new Publicador(cfg.dash, std::string(reinterpret_cast<const char *>(pagina_html), pagina_html_n)));
        pub->fijarNivel(nivel, bloqueado);
        pub->fijarSistema(jsonSistema(cfg, fd >= 0, tor));
        if (!pub->iniciar()) {
            std::fprintf(stderr, "dashboard: no se pudo escuchar en %s:%d\n", cfg.dash.escucha, cfg.dash.puerto);
            return 1;
        }
    }

    // 4. Camara y detector.
    Exposicion exposicion;
    exposicion.shutter = cfg.shutter;
    exposicion.ganancia = cfg.ganancia;
    Deteccion det(cfg, exposicion);
    Camara cam;
    if (!cam.abrir(cfg.ancho, cfg.alto, cfg.fps, cfg.camara, exposicion)) {
        std::fprintf(stderr, "torreta: no se pudo lanzar rpicam-vid\n");
        return 1;
    }
    std::printf("torreta: nivel %d%s, %dx%d a %g fps, dashboard %s\n", nivel, bloqueado ? " (bloqueado)" : "",
                cfg.ancho, cfg.alto, cfg.fps, pub ? "encendido" : "apagado");

    // 5. Lazo principal: un cuadro por vuelta, hasta Ctrl+C, una falla de la camara o un reinicio
    //    pedido desde la pagina.
    std::signal(SIGINT, al_interrumpir);
    std::signal(SIGTERM, al_interrumpir);
    bool parado = false; // parada en el nivel 4: no se envian mas planes
    long long k = 0, planes = 0;
    double us_publicar = NAN;
    int codigo = 0;
    while (!interrumpido) {
        cv::Mat bgr;
        if (!cam.siguiente(bgr)) {
            std::fprintf(stderr, "torreta: la camara dejo de entregar cuadros%s\n",
                         k == 0 ? " (falta la camara o rpicam-vid)" : "");
            codigo = 1;
            break;
        }
        const double t_llegada = ahora_s(), t_llegada_ms = reloj_pc_ms();
        const double t_captura = t_llegada - cfg.latencia_camara;

        // 5.1 Pedidos de la pagina (nivel, parada, reinicios).
        int pedido;
        if (pub && pub->nivelPedido(pedido) && !bloqueado && pedido >= 0 && pedido <= 3 && pedido != nivel) {
            nivel = pedido;
            pub->fijarNivel(nivel, false);
        }
        const int comando = pub ? pub->comandoPedido() : COMANDO_NINGUNO; // se consume al leerlo
        if (comando == COMANDO_CERO) {
            // Cero de vueltas: la torreta esta a mano cerca de (0, 0). Solo fuera del nivel 4 (la
            // ESP32 ademas lo ignora con los motores encendidos).
            if (nivel == 4 && !parado) {
                std::printf("torreta: cero rechazado: en nivel 4 (primero Detener)\n");
            } else {
                uint8_t trama[PROTOCOLO_LARGO_MAX];
                const int largo = protocolo_codificar_cero(CERO_PAN | CERO_TILT, trama);
                std::printf("torreta: cero de vueltas enviado a la ESP32: %s\n",
                            uart_escribir(fd, trama, largo) ? "ok" : "fallo la UART");
            }
        }
        if (comando == COMANDO_PARAR) {
            // La UART solo lleva planes: parar es dejar de enviarlos (la ESP32 frena sola al agotarse
            // el vigente) y volver al nivel de los ajustes.
            if (nivel == 4) {
                parado = true;
                pub->pedirAccion(ACCION_REINICIAR_PROGRAMA);
            }
            std::printf("torreta: parada pedida desde el dashboard\n");
        }
        int accion = pub ? pub->accionPedida() : ACCION_NINGUNA;
        if (accion == ACCION_NIVEL4) {
            const char *motivo = motivoNoNivel4(fd, tor, ahora_s());
            if (motivo) {
                std::printf("torreta: nivel 4 rechazado: %s\n", motivo);
                accion = ACCION_NINGUNA;
            } else {
                std::FILE *f = std::fopen(MARCA_NIVEL4, "w");
                if (f) std::fclose(f);
                accion = ACCION_REINICIAR_PROGRAMA;
            }
        }
        if (accion != ACCION_NINGUNA) {
            std::this_thread::sleep_for(std::chrono::milliseconds(ESPERA_ACCION_MS));
            std::printf("torreta: reinicio pedido desde el dashboard (codigo %d)\n", accion);
            codigo = accion;
            break;
        }

        // 5.2 Datos generales del cuadro.
        DatosCuadro d;
        datos_cuadro_vaciar(&d);
        d.k = k++;
        d.t_captura_ms = t_llegada_ms - cfg.latencia_camara * 1e3;
        d.nivel = nivel;
        d.bloqueado = bloqueado;
        std::snprintf(d.fuente, sizeof d.fuente, "picam");
        std::snprintf(d.perfil, sizeof d.perfil, "%s", cfg.perfil);
        d.us_publicar = us_publicar;

        // 5.3 Reportes de la ESP32 llegados hasta ahora: la pose mas fresca para la puerta y el EKF.
        lector.vaciar(tor);

        // 5.4 Nivel 1: deteccion. Desde el nivel 2 el detector busca primero donde el EKF espera el
        // laser (torreta_puerta), con la pose del instante de captura.
        double z[2] = {NAN, NAN};
        bool hay_z = false;
        // Recuadro del dashboard (perfil general): se consume siempre; bajo el nivel 1 se descarta,
        // para no iniciar el KCF despues con un cuadro viejo.
        int sel[4];
        const bool hay_sel = pub && pub->seleccionPedida(sel);
        if (nivel >= 1) {
            const double t0 = reloj_pc_ms();
            double s[2], S[4];
            if (nivel >= 2 && !parado && torreta_puerta(&tor, t_captura, cfg.sigma_px, s, S))
                det.fijarPuerta(s, S, EKF_CHI2_2);
            if (hay_sel) det.seleccionar(sel, bgr);
            double confianza = NAN, caja[4];
            hay_z = det.procesar(bgr, z, confianza, caja);
            d.ms_percepcion = reloj_pc_ms() - t0;
            Exposicion e;
            if (det.exposicionPedida(e)) {
                std::printf("camara: shutter %d us, ganancia %.1f%s (%s)\n", e.shutter, e.ganancia,
                            e.denoiseColor ? "" : ", sin denoise de color", e.motivo);
                if (!cam.reabrir(e)) std::fprintf(stderr, "torreta: no se pudo reiniciar rpicam-vid\n");
            }
            std::snprintf(d.estado_perfil, sizeof d.estado_perfil, "%s", det.estado());
            if (hay_z) {
                d.z[0] = z[0];
                d.z[1] = z[1];
                d.sigma = cfg.sigma_px;
                d.confianza = confianza;
                for (int i = 0; i < 4; ++i) d.ventana[i] = caja[i];
            }
        }

        // 5.5 Niveles 2 a 4: EKF y MPC (torreta_cuadro); el plan sale por la UART solo en el 4. Antes,
        // los reportes llegados durante la deteccion: el MPC parte del estado mas reciente.
        lector.vaciar(tor);
        int estado = 0, largo = 0;
        if (nivel >= 2 && !parado) {
            uint8_t trama[PROTOCOLO_LARGO_MAX];
            const double t0 = reloj_pc_ms();
            estado = torreta_cuadro(&tor, t_captura, hay_z ? z : NULL, cfg.sigma_px, trama, &largo);
            d.ms_ctl = reloj_pc_ms() - t0;
            // Latencia del plan, en el reloj de la ESP32: listo ahora, mas la trama por la UART y
            // hasta 1 ms del tick de la ESP32. En sombra (nivel 3) mide lo mismo sin enviarlo.
            if (nivel >= 3 && largo > 0)
                d.ms_plan = (reloj_a_esp32(&tor.reloj, ahora_s()) - tor.t_estado_plan * 1e-6 +
                             largo * 10.0 / TORRETA_BAUDIOS + 1e-3) * 1e3;
            if (nivel == 4 && largo > 0) {
                if (uart_escribir(fd, trama, largo)) planes++;
            } else {
                // En sombra el plan no se envia: el MPC no debe suponer que la ESP32 lo ejecuta al
                // adelantar x0 en el cuadro siguiente.
                tor.mpc.hist_n = tor.mpc.hist_pos = 0;
            }
        }
        registrar_torreta(&tor, nivel, estado, largo, ahora_s(), &d);

        // 5.6 Dashboard: dibuja sobre el video y publica el cuadro.
        if (pub) {
            if (nivel >= 1) det.dibujar(bgr); // candidatos y mascara, sobre el video
            const double t0 = reloj_pc_ms();
            pub->publicar(bgr, d);
            us_publicar = (reloj_pc_ms() - t0) * 1e3;
        }
    }
    std::printf("torreta: %lld cuadros, %lld planes enviados\n", k, planes);
    return codigo;
}
