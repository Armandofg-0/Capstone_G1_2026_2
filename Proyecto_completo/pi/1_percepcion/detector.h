// Basado en CVproj de James Mare (https://github.com/JMare/CVproj), traducido y adaptado.
// detector.h - clase DetectorLaser y sus parámetros. Se lee junto a detector_laser.tex; las
// funciones van en las mismas partes y en el mismo orden que detector.cpp:
//   Partes 1 a 6: el detector (DetectorLaser)
//   Parte 7:      los parámetros ajustables (Parametros, gParametros)

#ifndef DETECTOR_H
#define DETECTOR_H

#include <opencv2/core/core.hpp>
#include <opencv2/videoio.hpp>   // cv::VideoCapture (OpenCV 4)
#include <vector>
#include <string>
#include <map>

//===================================================================================
// Candidato: la "ficha" de una mancha brillante que podría ser el láser
//----------------------------------------------------------------------------------
struct Candidato
{
    bool esLaser;           // true si ganó la elección (parte 4)
    float x;                // centroide (px)
    float y;
    float area;             // píxeles brillantes reales (sin morfología)
    float areaCirculoMin;   // área del círculo mínimo que la encierra (para la redondez)
    int conteoColor;        // píxeles del halo del color ganador (parte 3)
    float nivelColor;       // conteoColor / minPixeles de ese color: >= 1 significa "tiene halo"
    int idColor;            // índice del color ganador en gParametros.coloresLaser, o -1
    float puntaje;          // float: los puntajes no se truncan
    int idPareja;           // índice del candidato con que forma pareja, o -1

    // Constructor: valores iniciales de un candidato recién creado
    Candidato(){
        esLaser = false;
        conteoColor = 0;
        nivelColor = 0.0f;
        idColor = -1;
        puntaje = 0.0f;
        idPareja = -1;
    }
};

//===================================================================================
// DetectorLaser: recibe frames, los procesa y elige el láser
//----------------------------------------------------------------------------------
class DetectorLaser
{
//===================================================================================
// PARTE 1: Set-up (paso 0)
//----------------------------------------------------------------------------------
public:
    // El constructor que se ejecuta automáticamente cuando se crea un objeto de esta clase
    DetectorLaser();
    // Abre la fuente: 0 = cámara (id_cam), 1 = archivo de video (NOMBRE_ARCHIVO)
    void abrirFuente(int id_cam);
    // Procesa un frame completo (pasos 0 a 7) y devuelve el candidato ganador
    Candidato procesarFrame();
    // Procesa una imagen BGR que ya capturó otro programa (pasos 1 a 6, sin dibujar). La usa el
    // perfil cvproj de la torreta, que recibe los cuadros de su propia cámara. La imagen no se
    // modifica.
    Candidato procesarImagen(const cv::Mat &bgr);
    // Candidatos del último cuadro procesado (para mostrarlos en el dashboard)
    const std::vector<Candidato> &ultimosCandidatos() const { return candidatos_; }

private:
    // Lee el siguiente frame de la cámara, del video o de la imagen fija
    void leerFrame(cv::Mat *frame);

//===================================================================================
// Parte 2: ¿Qué zonas brillan? (pasos 1 a 3)
//----------------------------------------------------------------------------------
private:
    // Paso 1: escala de grises + binarización por umbralGrisMin
    void umbralizar(cv::Mat *frame);
    // Paso 2: erosión (quita ruido) y dilatación (une pedazos de un mismo punto)
    void aplicarMorfologia(cv::Mat *frame);
    // Paso 3: una ficha por mancha (centroide, área, círculo mínimo), medida sobre frame_bin
    std::vector<Candidato>* buscarCandidatos(cv::Mat *frame, cv::Mat *frame_bin, std::vector<Candidato>* candidatos);

//===================================================================================
// PARTE 3: ¿Es un láser? (pasos 4 y 5)
//----------------------------------------------------------------------------------
private:
    // Llama a contarColor y calcularPuntajes con los parámetros de gParametros
    void evaluarCandidatos(std::vector<Candidato>* candidatos);
    // Paso 4: halo de cada color de gParametros.coloresLaser; se queda con el de mayor nivel
    void contarColor(int TAMANO_CUADRADO, int S_MIN, int S_MAX, std::vector<Candidato>* candidatos);
    // Paso 5: puntaje por color, tamaño y redondez; también arma las parejas
    void calcularPuntajes(std::vector<Candidato>* candidatos);

//===================================================================================
// PARTE 4: ELEGIR GANADOR (paso 6)
//----------------------------------------------------------------------------------
private:
    // El mejor solitario contra el mejor miembro de la mejor pareja
    Candidato elegirGanador(std::vector<Candidato>* candidatos);

//===================================================================================
// PARTE 5: DIBUJAR (paso 7)
//----------------------------------------------------------------------------------
public:
    // Frame a color con los dibujos de dibujarResultado (para mostrarlo en pantalla)
    cv::Mat obtenerCuadroAnotado();
    // Máscara de brillo con morfología (para ver qué está segmentando el detector)
    cv::Mat obtenerCuadroUmbral();
    // Dibuja sobre img (del mismo tamaño que el cuadro procesado) los candidatos del último cuadro
    // y, en la esquina superior derecha, una miniatura de la máscara de brillo
    void dibujar(cv::Mat &img) const;

private:
    // Puntos, puntajes y colores de los candidatos, líneas entre parejas y círculo en el ganador
    void dibujarResultado(cv::Mat *frame, const std::vector<Candidato>* candidatos, const Candidato &ganador) const;

//===================================================================================
// PARTE 6: AUTOCALIBRACION (en construcción: la implementación está comentada en detector.cpp)
//----------------------------------------------------------------------------------
public:
    // Fase 1 sube el umbral hasta que el fondo quede vacío; fase 2 lo baja hasta ver el láser.
    // Usa leerFrame, umbralizar, aplicarMorfologia, buscarCandidatos, evaluarCandidatos y elegirGanador.
    // Ojo: mientras no esté implementada, llamarla da error al enlazar (undefined reference).
    void calibrar();

//===================================================================================
// VARIABLES Y OBJETOS
//----------------------------------------------------------------------------------
private:
    cv::Mat frame_color;       // frame original en color (BGR); sobre él se dibuja
    cv::Mat frame_procesado;   // máscara de brillo con morfología
    cv::Mat frame_bin;         // máscara de brillo SIN morfología: mide el tamaño real del punto

    cv::VideoCapture camara;   // cámara o archivo de video abierto en abrirFuente

    std::vector<Candidato> candidatos_; // candidatos del último cuadro (con puntaje)
    Candidato ganador_;                 // ganador del último cuadro (esLaser = false si no hubo)
};

//===================================================================================
// PARTE 7: PARÁMETROS (sección 7 del .tex)
// Todos los umbrales y pesos ajustables del detector. Se pueden cambiar sin recompilar con un
// archivo de texto (leerArchivo) y guardar lo ajustado (escribirArchivo).
//----------------------------------------------------------------------------------
// Un color de puntero láser: uno o dos rangos de tono H (0..180 en OpenCV). El rojo necesita dos
// porque su tono "da la vuelta" en 0/180. minPixeles es cuántos píxeles de halo hacen falta para
// "tener color": mientras más alto, más exigente es ese color (así se prefiere el rojo).
struct ColorLaser
{
    const char *nombre;
    int hMin1, hMax1;   // primer rango de tono
    int hMin2, hMax2;   // segundo rango de tono; hMin2 = -1 si no hay
    int minPixeles;     // píxeles de halo para "tener color"
};
//----------------------------------------------------------------------------------
class Parametros
{
public:
    // Constructor: carga los valores por defecto (ya escalados a 640x480)
    Parametros();
    void leerArchivo(std::string nombreArchivo);          // carga valores desde un .txt
    void escribirArchivo(std::string nombreArchivo);      // guarda todos los valores actuales
    void escribirCalibracion(std::string nombreArchivo);  // guarda solo lo que ajusta calibrar()

    // Paso 1-2: brillo y limpieza
    int umbralGrisMin;
    int valorBinario;
    int erosionPix;
    int dilatacionPix;
    int erosionIteraciones;
    int dilatacionIteraciones;

    // Paso 3: candidatos
    int candMaxObjetos;
    int candAreaMin;
    int candAreaMax;

    // Paso 4: color
    int colorTamanoCuadrado;
    int colorSMin;      // saturación mínima del halo (común a todos los colores)
    int colorSMax;
    // Colores de láser aceptados. El rojo va primero y es el menos exigente; los demás
    // necesitan más halo para competir (valores en el constructor, detector.cpp)
    std::vector<ColorLaser> coloresLaser;

    // Paso 5: puntaje
    int puntajeColor;
    int puntajeColorExtra;
    int puntajeTamano;
    int puntajeRedondez;
    int areaEsperada;
    int areaDifMax;
    int parejaDistMin;
    int parejaDistMax;

    // Paso 6: elección del ganador
    int ganadorMinSolitario;
    int ganadorMinPareja;
    int ganadorBonoPareja;

private:
    std::map<std::string,int> mapa;   // nombre -> valor leído del archivo
};

//===================================================================================
// VARIABLES GLOBALES
// Se declaran (extern) pero no se definen: quien arme el main las define.
//----------------------------------------------------------------------------------
extern Parametros gParametros;  // parámetros del detector (parte 7)
extern int FUENTE_FRAME;        // 0 = cámara, 1 = archivo de video, 2 = imagen fija
extern char* NOMBRE_ARCHIVO;    // archivo para FUENTE_FRAME 1 o 2

#endif
