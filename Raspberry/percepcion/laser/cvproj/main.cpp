#include "detector.h"
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <string>
#include <chrono>
#include <filesystem>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cctype>

using namespace std;
using namespace cv;

Parametros gParametros; // valores por defecto
int FUENTE_FRAME = 0; // 0 cam, 1 video, 2 img fija
char* NOMBRE_ARCHIVO = nullptr;

const char* ARCHIVO_PARAMETROS = "parametros_interior.txt";

//----------------------------------------------------------------------------------
// Función que crea la ventana "Ajustes" con una barra por cada parámetro importante. Cada barra
// apunta directo a la variable de gParametros, así que moverla cambia el detector en el siguiente frame.
void crearBarras()
{
    namedWindow("Ajustes", WINDOW_NORMAL);
    // nombre de la barra, variable que controla, valor máximo, valor mínimo (para no dividir por 0)
    struct Barra { const char* nombre; int* valor; int maximo; int minimo; };
    Barra barras[] = {
        {"0 autoajuste",         &gParametros.autoAjuste,                    1,   0},
        {"1 umbral brillo",      &gParametros.umbralGrisMin,                 255, 0},
        {"2 dilatacion px",      &gParametros.dilatacionPix,                 5,   0},
        {"2 dilatacion veces",   &gParametros.dilatacionIteraciones,         5,   0},
        {"3 max manchas",        &gParametros.candMaxObjetos,                50,  1},
        {"3 area min",           &gParametros.candAreaMin,                   50,  1},
        {"3 area max",           &gParametros.candAreaMax,                   500, 1},
        {"4 radio halo",         &gParametros.colorTamanoCuadrado,           20,  1},
        {"4 saturacion min",     &gParametros.colorSMin,                     255, 0},
        {"4 rojo min pixeles",   &gParametros.coloresLaser[0].minPixeles,    50,  1},
        {"5 area esperada",      &gParametros.areaEsperada,                  100, 1},
        {"5 area dif max",       &gParametros.areaDifMax,                    100, 1},
        {"6 min solitario",      &gParametros.ganadorMinSolitario,           105, 0},
    };
    for (Barra &b : barras)
    {
        createTrackbar(b.nombre, "Ajustes", nullptr, b.maximo);
        setTrackbarMin(b.nombre, "Ajustes", b.minimo);
        setTrackbarPos(b.nombre, "Ajustes", *b.valor);   // parte en el valor actual
    }
}
//----------------------------------------------------------------------------------
// Función que copia la posición de cada barra a su parámetro (se llama en cada frame)
void leerBarras()
{
    // Con el autoajuste activo el umbral lo decide el detector (la barra solo lo muestra)
    gParametros.autoAjuste                  = getTrackbarPos("0 autoajuste",       "Ajustes");
    if (!gParametros.autoAjuste)
        gParametros.umbralGrisMin           = getTrackbarPos("1 umbral brillo",    "Ajustes");
    gParametros.dilatacionPix               = getTrackbarPos("2 dilatacion px",    "Ajustes");
    gParametros.dilatacionIteraciones       = getTrackbarPos("2 dilatacion veces", "Ajustes");
    gParametros.candMaxObjetos              = getTrackbarPos("3 max manchas",      "Ajustes");
    gParametros.candAreaMin                 = getTrackbarPos("3 area min",         "Ajustes");
    gParametros.candAreaMax                 = getTrackbarPos("3 area max",         "Ajustes");
    gParametros.colorTamanoCuadrado         = getTrackbarPos("4 radio halo",       "Ajustes");
    gParametros.colorSMin                   = getTrackbarPos("4 saturacion min",   "Ajustes");
    gParametros.coloresLaser[0].minPixeles  = getTrackbarPos("4 rojo min pixeles", "Ajustes");
    gParametros.areaEsperada                = getTrackbarPos("5 area esperada",    "Ajustes");
    gParametros.areaDifMax                  = getTrackbarPos("5 area dif max",     "Ajustes");
    gParametros.ganadorMinSolitario         = getTrackbarPos("6 min solitario",    "Ajustes");
}

//==================================================================================
// Modo con ventanas: video anotado, máscara y barras (necesita pantalla)
//----------------------------------------------------------------------------------
void modoVentana(DetectorLaser &detector)
{
    crearBarras();
    cout << "ESC = salir, s = guardar parametros en " << ARCHIVO_PARAMETROS << endl;

    while (true)
    {
        leerBarras();
        Candidato laser = detector.procesarFrame();
        if (gParametros.autoAjuste) // la barra sigue al umbral que eligió el autoajuste
            setTrackbarPos("1 umbral brillo", "Ajustes", gParametros.umbralGrisMin);

        if (laser.esLaser)
            cout << "Laser en (" << laser.x << ", " << laser.y << ")" << endl;

        imshow("Detector", detector.obtenerCuadroAnotado()); // candidatos con puntaje y color
        imshow("Mascara", detector.obtenerCuadroUmbral());   // lo que pasa el umbral de brillo

        int tecla = waitKey(1);
        if (tecla == 27) break; // esc para salir
        if (tecla == 's')       // guarda lo ajustado
        {
            gParametros.escribirArchivo(ARCHIVO_PARAMETROS);
            cout << "Guardado en " << ARCHIVO_PARAMETROS << endl;
        }
    }
}

//==================================================================================
// Modo sin ventanas (por SSH, sin monitor):
//   - cada segundo imprime una línea con fps, % de cuadros con láser y el estado del autoajuste
//   - cada medio segundo guarda debug/anotado.jpg y debug/mascara.png, con debug/index.html para
//     verlas desde el navegador del PC (python3 -m http.server 8000 -d debug)
//   - cada vez que se pierde el láser después de seguirlo, guarda las dos imágenes en debug/eventos/
//   - si cambia el archivo de parámetros, lo vuelve a leer (lo de la cámara, cam*, solo al partir)
//   - Ctrl+C (o --segundos N) termina y guarda lo ajustado en parametros_final.txt
//----------------------------------------------------------------------------------
const char* CARPETA_DEBUG = "debug";
const char* ARCHIVO_FINAL = "parametros_final.txt";
const int MAX_EVENTOS = 50;               // imágenes de pérdidas que se guardan como máximo
const int CUADROS_PARA_SEGUIR = 10;       // con láser seguidos para que perderlo cuente como evento

volatile sig_atomic_t gSalir = 0;
void alCtrlC(int) { gSalir = 1; }

// Escribe la imagen con otro nombre y la renombra: el navegador nunca lee una imagen a medias
static void guardarImagen(const string &ruta, const Mat &img)
{
    if (img.empty()) return;
    size_t punto = ruta.rfind('.');
    string tmp = ruta.substr(0, punto) + "_tmp" + ruta.substr(punto);
    if (imwrite(tmp, img))
    {
        std::remove(ruta.c_str()); // en Windows rename no reemplaza
        std::rename(tmp.c_str(), ruta.c_str());
    }
}

static void escribirTexto(const string &ruta, const string &texto)
{
    string tmp = ruta + "_tmp";
    { ofstream f(tmp); f << texto; }
    std::remove(ruta.c_str());
    std::rename(tmp.c_str(), ruta.c_str());
}

static void escribirPagina()
{
    escribirTexto(string(CARPETA_DEBUG) + "/index.html",
        "<!DOCTYPE html><html><head><meta charset='utf-8'><title>Detector laser</title>\n"
        "<style>body{background:#111;color:#ddd;font-family:monospace;margin:10px}"
        "img{max-width:49%;border:1px solid #444;image-rendering:pixelated}</style></head><body>\n"
        "<pre id='estado'>-</pre><img id='a'> <img id='m'>\n"
        "<p>Izquierda: cuadro anotado (candidatos, puntaje, circulo verde = ganador). "
        "Derecha: mascara de brillo. Perdidas en <a href='eventos/'>eventos/</a></p>\n"
        "<script>setInterval(function(){var t=Date.now();"
        "document.getElementById('a').src='anotado.jpg?'+t;"
        "document.getElementById('m').src='mascara.png?'+t;"
        "fetch('estado.txt?'+t).then(r=>r.text()).then(x=>document.getElementById('estado').textContent=x)"
        ".catch(()=>{});},500);</script></body></html>\n");
}

static filesystem::file_time_type fechaArchivo(const char *ruta)
{
    error_code ec;
    auto t = filesystem::last_write_time(ruta, ec);
    return ec ? filesystem::file_time_type::min() : t;
}

void modoSinVentana(DetectorLaser &detector, double segundosMax)
{
    signal(SIGINT, alCtrlC);
    signal(SIGTERM, alCtrlC);
    filesystem::create_directories(string(CARPETA_DEBUG) + "/eventos");
    escribirPagina();
    auto fechaParametros = fechaArchivo(ARCHIVO_PARAMETROS);

    cout << "Sin ventanas. Ctrl+C = salir y guardar en " << ARCHIVO_FINAL << endl;
    cout << "Imagenes en " << CARPETA_DEBUG << "/ (ver con: python3 -m http.server 8000 -d "
         << CARPETA_DEBUG << ")" << endl;
    cout << "   t |  fps | laser | umbral | shutter  gan | fondo  pico contr  sat% | manchas cand | ultimo laser" << endl;

    using reloj = chrono::steady_clock;
    const auto inicio = reloj::now();
    auto ultimoReporte = inicio, ultimaImagen = inicio;
    int cuadros = 0, conLaser = 0, seguidosConLaser = 0, eventos = 0;
    int totalCuadros = 0, totalConLaser = 0;
    Candidato ultimo;

    while (!gSalir)
    {
        Candidato laser = detector.procesarFrame();
        cuadros++; totalCuadros++;
        if (laser.esLaser)
        {
            conLaser++; totalConLaser++;
            seguidosConLaser++;
            ultimo = laser;
        }
        else
        {
            // Se perdió el láser después de seguirlo: se guarda el cuadro para ver por qué
            if (seguidosConLaser >= CUADROS_PARA_SEGUIR && eventos < MAX_EVENTOS)
            {
                eventos++;
                ostringstream base;
                base << CARPETA_DEBUG << "/eventos/perdida_" << setw(3) << setfill('0') << eventos;
                imwrite(base.str() + "_anotado.jpg", detector.obtenerCuadroAnotado());
                imwrite(base.str() + "_mascara.png", detector.obtenerCuadroUmbral());
                cout << "  -> laser perdido tras " << seguidosConLaser << " cuadros: " << base.str() << "_*.{jpg,png}" << endl;
            }
            seguidosConLaser = 0;
        }

        const auto ahora = reloj::now();
        if (ahora - ultimaImagen >= chrono::milliseconds(500))
        {
            ultimaImagen = ahora;
            guardarImagen(string(CARPETA_DEBUG) + "/anotado.jpg", detector.obtenerCuadroAnotado());
            guardarImagen(string(CARPETA_DEBUG) + "/mascara.png", detector.obtenerCuadroUmbral());
        }

        const double dt = chrono::duration<double>(ahora - ultimoReporte).count();
        if (dt >= 1.0)
        {
            const double t = chrono::duration<double>(ahora - inicio).count();
            ostringstream l;
            l << fixed << setprecision(1)
              << setw(4) << (int)t << " | " << setw(4) << cuadros / dt << " | "
              << setw(4) << (100 * conLaser / max(1, cuadros)) << "% | "
              << setw(6) << gParametros.umbralGrisMin << " | ";
            if (detector.controlaCamara())
                l << setw(7) << detector.shutterActual() << " " << setw(4) << detector.gananciaActual();
            else
                l << "    (sin control)";
            l << " | " << setw(5) << (int)detector.fondoActual() << " " << setw(5) << (int)detector.picoLaserActual()
              << " " << setw(5) << (int)detector.picoCanalActual()
              << " " << setw(5) << setprecision(2) << detector.saturadaActual() * 100 << setprecision(1)
              << " | " << setw(7) << detector.manchasActuales() << " " << setw(4) << detector.ultimosCandidatos().size()
              << " | ";
            if (conLaser > 0)
                l << "(" << (int)ultimo.x << "," << (int)ultimo.y << ") " << (int)ultimo.puntaje
                  << " pts area " << (int)ultimo.area;
            else
                l << "-";
            cout << l.str() << endl;
            escribirTexto(string(CARPETA_DEBUG) + "/estado.txt",
                          "   t |  fps | laser | umbral | shutter  gan | fondo  pico contr  sat% | manchas cand | ultimo laser\n" + l.str());

            ultimoReporte = ahora;
            cuadros = conLaser = 0;

            // ¿Cambió el archivo de parámetros? (editado por SSH): se recarga
            auto fecha = fechaArchivo(ARCHIVO_PARAMETROS);
            if (fecha != fechaParametros)
            {
                fechaParametros = fecha;
                gParametros.leerArchivo(ARCHIVO_PARAMETROS);
                cout << "  -> parametros recargados de " << ARCHIVO_PARAMETROS
                     << " (autoAjuste " << gParametros.autoAjuste << ")" << endl;
            }
            if (segundosMax > 0 && t >= segundosMax) break;
        }
    }

    gParametros.escribirArchivo(ARCHIVO_FINAL);
    cout << "Fin: " << totalCuadros << " cuadros, laser en " << (100.0 * totalConLaser / max(1, totalCuadros))
         << " %, " << eventos << " perdidas guardadas. Parametros en " << ARCHIVO_FINAL << endl;
}

//==================================================================================
//   ./detector                      con ventanas si hay pantalla (DISPLAY), si no, sin ventanas
//   ./detector --sin-ventana [N]    sin ventanas; con N, termina a los N segundos
//   ./detector --parametros <archivo> ...
//----------------------------------------------------------------------------------
int main(int argc, char **argv){
    bool sinVentana = false;
    double segundos = 0;
    for (int i = 1; i < argc; i++)
    {
        string a = argv[i];
        if (a == "--sin-ventana")
        {
            sinVentana = true;
            if (i + 1 < argc && isdigit((unsigned char)argv[i + 1][0])) segundos = atof(argv[++i]);
        }
        else if (a == "--parametros" && i + 1 < argc)
            ARCHIVO_PARAMETROS = argv[++i];
        else
        {
            cout << "uso: detector [--sin-ventana [segundos]] [--parametros archivo]" << endl;
            return 2;
        }
    }
#ifdef __linux__
    if (!getenv("DISPLAY") && !getenv("WAYLAND_DISPLAY")) sinVentana = true; // por SSH sin pantalla
#endif

    gParametros.leerArchivo(ARCHIVO_PARAMETROS); // opcional: si no existe, quedan los por defecto

    DetectorLaser detector;
    try
    {
        detector.abrirFuente(0); // uso cámara
        if (sinVentana) modoSinVentana(detector, segundos);
        else modoVentana(detector);
    }
    catch (int codigo) // 1 = no se abrió la fuente; 4 = no llegó un frame
    {
        // Ctrl+C también llega a rpicam-vid, que se cierra: el siguiente cuadro falla (4) y es la salida normal
        if (sinVentana && gSalir)
        {
            gParametros.escribirArchivo(ARCHIVO_FINAL);
            cout << "Fin (Ctrl+C). Parametros en " << ARCHIVO_FINAL << endl;
            return 0;
        }
        cout << "Error " << codigo << endl;
        if (sinVentana) gParametros.escribirArchivo(ARCHIVO_FINAL);
        return 1;
    }
    return 0;
}
