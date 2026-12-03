// Basado en CVproj de James Mare (https://github.com/JMare/CVproj), traducido y adaptado.
// detector.h - clase DetectorLaser y sus parámetros. Se lee junto a detector_laser.tex; las
// funciones van en las mismas partes y en el mismo orden que detector.cpp:
//   Partes 1 a 6: el detector (DetectorLaser)
//   Parte 7:      los parámetros ajustables (Parametros, gParametros)

#ifndef DETECTOR_H
#define DETECTOR_H

#include <opencv2/core/core.hpp>
#include <opencv2/videoio.hpp>   // cv::VideoCapture (OpenCV 4)
#include <cstdio>                // FILE: salida de rpicam-vid (cámara de la Pi)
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
    // Cierra la cámara de la Pi si quedó abierta
    ~DetectorLaser();
    // Abre la fuente: 0 = cámara (en la Pi, rpicam-vid; si no está, id_cam con VideoCapture),
    // 1 = archivo de video (NOMBRE_ARCHIVO)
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
    // Cámara de la Pi con rpicam-vid (cuadros YUV420 por un pipe), con el shutter y la ganancia
    // actuales (shutter_, ganancia_). Para cambiarlos hay que cerrarla y volver a abrirla.
    void abrirCamaraPi();
    void cerrarCamaraPi();
    bool leerCamaraPi(cv::Mat *frame);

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
// PARTE 6: AUTOAJUSTE (cada cuadro, después de elegir el ganador)
//----------------------------------------------------------------------------------
public:
    // Valores con que está funcionando la cámara de la Pi (los cambia el autoajuste)
    int shutterActual() const { return shutter_; }
    float gananciaActual() const { return ganancia_; }
    // true si el detector maneja la cámara (rpicam-vid) y por lo tanto puede ajustarla
    bool controlaCamara() const { return pipe_ != nullptr; }
    // Lo que mide el autoajuste (para el modo sin ventanas de main.cpp): fondo (percentil 99,
    // promedio móvil; -1 justo después de cambiar la cámara), brillo del láser (-1 si no se sigue),
    // fracción saturada y manchas del último cuadro
    float fondoActual() const { return fondoMedioF_; }
    float picoLaserActual() const { return picoLaserF_; }
    float picoCanalActual() const { return picoCanalF_; }
    float saturadaActual() const { return saturadaF_; }
    int manchasActuales() const { return numObjetos_; }

    // Autocalibración antigua en dos fases (comentada en detector.cpp, reemplazada por el autoajuste).
    // Ojo: llamarla da error al enlazar (undefined reference).
    void calibrar();

private:
    // Lo que se mide de la escena en cada cuadro (sobre brillo_ = máx de B, G, R)
    struct MedidaEscena
    {
        float fondoMedio;        // percentil 99 de los píxeles no saturados
        float fondoAlto;         // percentil 99.9 de los píxeles no saturados
        float fraccionSaturada;  // fracción de píxeles con brillo >= 250
        float picoLaser;         // brillo máximo en el punto ganador, o -1 si no hubo ganador
        float fondoCanal;        // percentil 99.9 del canal que se umbraliza (brillo o contraste local)
        float picoCanal;         // máximo de ese canal en el punto ganador, o -1
    };
    MedidaEscena medirEscena() const;
    // Llama a ajustarUmbral y, si el detector maneja la cámara, a ajustarCamara
    void autoajustar();
    // Software, cada cuadro: umbralGrisMin entre el fondo y el láser
    void ajustarUmbral(bool siguiendo);
    // Cámara: shutter y ganancia, solo si la escena se sale de rango (reinicia rpicam-vid)
    void ajustarCamara(bool siguiendo);
    // Reparte una exposición total (shutter x ganancia) y reinicia la cámara con ella
    void aplicarExposicion(double exposicion, const char *motivo);
    // Shutter más largo posible a camFps (µs)
    int shutterMaximo() const;

//===================================================================================
// VARIABLES Y OBJETOS
//----------------------------------------------------------------------------------
private:
    cv::Mat frame_color;       // frame original en color (BGR); sobre él se dibuja
    cv::Mat frame_procesado;   // máscara de brillo con morfología
    cv::Mat frame_bin;         // máscara de brillo SIN morfología: mide el tamaño real del punto

    cv::Mat brillo_;           // brillo del último cuadro (máx de B, G, R), lo mide el autoajuste
    cv::Mat contraste_;        // contraste local del brillo (top-hat), solo con contrasteLocal
    cv::Mat apertura_;         // brillo - contraste_: solo lo grande (paredes, lámparas)
    cv::Mat cercaLampara_;     // 255 cerca de lo claro (brillo_ > autoFondoMax): fuera del fondo del umbral
    cv::Mat canal_;          // el que se umbraliza: contraste_ o brillo_ (sin copia)

    cv::VideoCapture camara;   // cámara o archivo de video abierto en abrirFuente

    std::vector<Candidato> candidatos_; // candidatos del último cuadro (con puntaje)
    Candidato ganador_;                 // ganador del último cuadro (esLaser = false si no hubo)
    int numObjetos_;                    // manchas del último cuadro (antes de filtrar por área)

    // Cámara de la Pi (parte 1)
    std::FILE *pipe_;                       // salida estándar de rpicam-vid, o nullptr
    std::vector<unsigned char> bufYuv_;     // un cuadro YUV420 crudo
    int shutter_;                           // µs
    float ganancia_;                        // ganancia analógica

    // Estado del autoajuste (parte 6): promedios móviles y contadores
    float fondoMedioF_, fondoAltoF_, saturadaF_, picoLaserF_, umbralF_;
    float picoCanalF_;             // pico del láser en el canal umbralizado (= picoLaserF_ sin contrasteLocal)
    int cuadrosSinLaser_;          // cuadros seguidos sin ganador
    int cuadrosPidiendoCambio_;    // cuadros seguidos en que la cámara quedó fuera de rango
    int cuadrosDesdeCambio_;       // cuadros desde el último cambio de cámara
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

    // Parte 6: cámara de la Pi (rpicam-vid) y autoajuste. Los valores con decimales van en
    // décimas o centésimas porque el archivo de parámetros solo guarda enteros.
    int camFps;                   // cuadros por segundo pedidos a la cámara
    int camShutter;               // shutter con que parte la cámara (µs); el autoajuste lo actualiza
    int camGananciaDecimas;       // ganancia con que parte (80 = 8.0); el autoajuste la actualiza
    int camAwbRojoCent;           // balance de blancos fijo, rojo (160 = 1.60)
    int camAwbAzulCent;           // balance de blancos fijo, azul (140 = 1.40)
    int camSaturacionCent;        // saturación (150 = 1.50)
    int autoAjuste;               // 1 = autoajuste activo, 0 = todo fijo (para ajustar a mano)
    int autoFondoObjetivo;        // brillo del fondo (percentil 99) que se busca mientras no se ve el láser
    int autoFondoMax;             // fondo sobre el que se baja la exposición aunque se esté siguiendo
    int autoPicoMin;              // láser más tenue que esto: se sube la exposición (si el fondo lo permite)
    int autoPicoMax;              // láser más brillante que esto: se baja (saturado pierde el halo)
    int autoMargenUmbral;         // buscando: umbral = fondo alto + este margen
    int autoUmbralMin;            // el umbral nunca baja de esto
    int autoSaturadosMilesimas;   // fracción de píxeles saturados (en milésimas) desde la que se baja
    int autoGananciaMax;          // ganancia máxima
    int autoShutterBase;          // shutter preferido (µs): 10000 no deja franjas con luz de 50 Hz
    int autoShutterMin;           // shutter mínimo (µs), para escenas con mucha luz
    int autoShutterMax;           // shutter máximo (µs); además se limita a lo que permite camFps
    int autoCuadrosConfirmar;     // cuadros seguidos fuera de rango antes de cambiar la cámara

    // Contraste local: se umbraliza cuánto más brilla cada píxel que su entorno (top-hat), no su
    // brillo absoluto. Una lámpara o una pared clara son grandes y quedan en ~0 por dentro; el láser
    // es un punto pequeño y queda completo, sea del color que sea.
    int contrasteLocal;           // 1 = umbral sobre el contraste local; 0 = sobre el brillo (como antes)
    int contrasteFondoMaxPct;     // descarta manchas con algo grande más brillante que este % de su pico cerca (bordes de lámparas)
    int contrasteVentana;        // lado (px) del entorno: más grande que el láser, más chico que una lámpara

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
