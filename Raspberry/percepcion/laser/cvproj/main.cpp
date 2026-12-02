#include "detector.h"
#include <opencv2/highgui.hpp>
#include <iostream>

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

int main(){
    gParametros.leerArchivo(ARCHIVO_PARAMETROS); // opcional: si no existe, quedan los por defecto

    DetectorLaser detector;
    try
    {
        detector.abrirFuente(0); // uso cámara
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
    catch (int codigo) // 1 = no se abrió la fuente; 4 = no llegó un frame
    {
        cout << "Error " << codigo << endl;
        return 1;
    }
    return 0;
}
