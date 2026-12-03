// Basado en CVproj de James Mare (https://github.com/JMare/CVproj), traducido y adaptado.
//
// El proyecto va en 7 partes:
//   Parte 1  Set-up              (paso 0)    abrirFuente, leerFrame, procesarFrame
//   Parte 2  Que zonas brillan?  (pasos 1-3) umbralizar, aplicarMorfologia, buscarCandidatos
//   Parte 3  Es un laser?        (pasos 4-5) evaluarCandidatos, contarColor, calcularPuntajes
//   Parte 4  Elegir ganador      (paso 6)    elegirGanador
//   Parte 5  Dibujar             (paso 7)    dibujarResultado, obtenerCuadroAnotado/Umbral
//   Parte 6  Autoajuste          (cada cuadro) medirEscena, ajustarUmbral, ajustarCamara
//   Parte 7  Parametros                      Parametros: valores por defecto y archivos
#include "detector.h"
#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>   // imread (OpenCV 4)
#include <opencv2/videoio.hpp>     // VideoCapture (OpenCV 4)
#include <iostream>
#include <iomanip>
#include <sstream>
#include <fstream> // leer y escribir los archivos de parametros (parte 7)
#include <string>
#include <vector>
#include <algorithm>
#include <cmath>
#include <cstdio>  // popen/fread: cámara de la Pi con rpicam-vid (parte 1)
#include <cstdlib> // system

using namespace std;
using namespace cv;


//===================================================================================
// PARTE 1: Set-up (paso 0)
//----------------------------------------------------------------------------------
// Ancho de trabajo: los parámetros (áreas y distancias) están escalados a 640 px de ancho, como la
// Pi Camera a 640x480. Si la fuente entrega otro tamaño, leerFrame reescala cada frame a este ancho.
const int ANCHO_TRABAJO = 640;
const int ALTO_TRABAJO = 480;
// Cuadros que se botan al abrir (o reabrir) la cámara de la Pi, mientras se aplican los controles
const int CUADROS_DESCARTE = 2;
//----------------------------------------------------------------------------------
// El constructor que se ejecuta automáticamente cuando se crea un objeto de esta clase
DetectorLaser::DetectorLaser(){
    numObjetos_ = 0;
    pipe_ = nullptr;
    shutter_ = 0;
    ganancia_ = 0.0f;
    // -1 = "todavía sin medir": el autoajuste parte de la primera medida
    fondoMedioF_ = -1.0f;
    fondoAltoF_ = -1.0f;
    saturadaF_ = 0.0f;
    picoLaserF_ = -1.0f;
    picoCanalF_ = -1.0f;
    umbralF_ = -1.0f;
    cuadrosSinLaser_ = 1000000; // parte "buscando"
    cuadrosPidiendoCambio_ = 0;
    cuadrosDesdeCambio_ = 0;
}
//----------------------------------------------------------------------------------
// Destructor: cierra rpicam-vid si quedó abierto
DetectorLaser::~DetectorLaser(){
    cerrarCamaraPi();
}
//----------------------------------------------------------------------------------
// Función que determina si la fuente va a venir de la cámara o de un video.
void DetectorLaser::abrirFuente(int id_cam)
{
#ifdef __linux__
    // En la Pi se usa rpicam-vid: deja fijar shutter, ganancia y balance de blancos (VideoCapture
    // no puede con libcamera), que es lo que necesita el autoajuste (parte 6)
    if (FUENTE_FRAME == 0 && system("command -v rpicam-vid > /dev/null 2>&1") == 0){
        shutter_ = gParametros.camShutter;
        ganancia_ = gParametros.camGananciaDecimas / 10.0f;
        abrirCamaraPi();
        cout << "Detector laser listo" << endl;
        cout << "La fuente entrega " << ANCHO_TRABAJO << "x" << ALTO_TRABAJO << " (camara de la Pi, rpicam-vid)" << endl;
        return;
    }
#endif
    // Abre la cámara del pc (debug) o, si no está rpicam-vid, la cámara por VideoCapture. En ese
    // caso el autoajuste solo mueve el umbral: no puede tocar la cámara.
    if (FUENTE_FRAME == 0){
        camara = VideoCapture(id_cam); // Abre la cámara
        camara.set(CAP_PROP_FRAME_WIDTH, ANCHO_TRABAJO); // ancho (es solo una petición: la cámara puede no respetarla)
        camara.set(CAP_PROP_FRAME_HEIGHT, 480); // alto
        if(!camara.isOpened()){
            throw 1; // tira una excepción si no se abrió
        }
    }
    // Usa un video:
    else if(FUENTE_FRAME == 1){
        camara = VideoCapture(NOMBRE_ARCHIVO);
        if(!camara.isOpened())
        {
            throw 1;
        }
    }
    // Print para saber si todo ok, con el tamaño que entrega realmente la fuente
    cout << "Detector laser listo" << endl;
    if (FUENTE_FRAME == 0 || FUENTE_FRAME == 1){
        int ancho = (int)camara.get(CAP_PROP_FRAME_WIDTH);
        int alto  = (int)camara.get(CAP_PROP_FRAME_HEIGHT);
        cout << "La fuente entrega " << ancho << "x" << alto;
        if (ancho != ANCHO_TRABAJO) cout << " -> se reescala a " << ANCHO_TRABAJO << " px de ancho";
        cout << endl;
    }
}
//----------------------------------------------------------------------------------
// Función que lanza rpicam-vid con el shutter y la ganancia actuales. Entrega cuadros YUV420 crudos
// de ANCHO_TRABAJO x ALTO_TRABAJO por su salida estándar, que se lee como un archivo (pipe).
void DetectorLaser::abrirCamaraPi()
{
#ifdef __linux__
    ostringstream cmd;
    cmd << fixed << setprecision(2)
        << "rpicam-vid -n -t 0 --codec yuv420 --flush"
        << " --width " << ANCHO_TRABAJO << " --height " << ALTO_TRABAJO
        << " --framerate " << gParametros.camFps
        << " --shutter " << shutter_
        << " --gain " << ganancia_
        << " --awbgains " << gParametros.camAwbRojoCent / 100.0 << "," << gParametros.camAwbAzulCent / 100.0
        << " --saturation " << gParametros.camSaturacionCent / 100.0
        << " --denoise auto -o - 2>/dev/null";
    pipe_ = popen(cmd.str().c_str(), "r");
    if (!pipe_) throw 1;
    bufYuv_.resize((size_t)ANCHO_TRABAJO * ALTO_TRABAJO * 3 / 2);

    // Si rpicam-vid no arrancó (por ejemplo, la cámara la tiene otro programa) no llega ningún cuadro
    Mat descarte;
    for (int i = 0; i < CUADROS_DESCARTE; i++)
    {
        if (!leerCamaraPi(&descarte))
        {
            cerrarCamaraPi();
            cout << "rpicam-vid no entrego cuadros (la camara esta ocupada?)" << endl;
            throw 1;
        }
    }
    ostringstream msg;
    msg << fixed << setprecision(1) << "Camara Pi: shutter " << shutter_ << " us, ganancia " << ganancia_
        << ", " << gParametros.camFps << " fps";
    cout << msg.str() << endl;
#else
    throw 1; // rpicam-vid solo existe en la Pi
#endif
}
//----------------------------------------------------------------------------------
// Función que cierra rpicam-vid. Al cerrar el pipe, rpicam-vid termina en su siguiente escritura y
// pclose espera a que suelte la cámara (así se puede volver a abrir enseguida).
void DetectorLaser::cerrarCamaraPi()
{
#ifdef __linux__
    if (pipe_)
    {
        pclose(pipe_);
        pipe_ = nullptr;
    }
#endif
}
//----------------------------------------------------------------------------------
// Función que lee un cuadro YUV420 completo de rpicam-vid y lo pasa a BGR. false si no llegó.
bool DetectorLaser::leerCamaraPi(Mat *frame)
{
    if (!pipe_) return false;
    size_t total = bufYuv_.size(), leidos = 0;
    while (leidos < total) // fread puede entregar el cuadro en pedazos
    {
        size_t n = fread(bufYuv_.data() + leidos, 1, total - leidos, pipe_);
        if (n == 0) return false;
        leidos += n;
    }
    // YUV420 (I420): el plano Y (alto filas) y luego U y V (alto/2 filas en total), un byte por pixel
    Mat yuv(ALTO_TRABAJO * 3 / 2, ANCHO_TRABAJO, CV_8UC1, bufYuv_.data());
    cvtColor(yuv, *frame, COLOR_YUV2BGR_I420);
    return true;
}
//----------------------------------------------------------------------------------
// Función que permite la lectura constantes de frames provenientes de:
// 0 = cámara (de la Pi o webcam), 1 = archivo mp4, 2 = imagen fija
void DetectorLaser::leerFrame(Mat *frame)
{
    // >> es básicamente "sacar el siguiente frame de camara y ponerlo en frame"
    switch(FUENTE_FRAME){
        case 0: // cámara en vivo
            if (pipe_)
            {
                if (!leerCamaraPi(frame)) throw 4;
            }
            else
                camara >> *frame;
            break;
        case 1: // archivo de video
            camara >> *frame;
            break;
        case 2: // imagen fija
            *frame = imread(NOMBRE_ARCHIVO, IMREAD_COLOR);
            break;
    }
    if(! frame->data ) // si no hay imagen, se acaba (código de error 4)
    {
        throw 4;
    }
    // Si la fuente no viene a ANCHO_TRABAJO, se reescala. Ancho y alto con la MISMA escala para no
    // deformar la imagen (un punto redondo estirado se vería ovalado y perdería puntos de redondez).
    // INTER_AREA es el mejor método para achicar.
    if (frame->cols != ANCHO_TRABAJO)
    {
        double escala = (double)ANCHO_TRABAJO / frame->cols;
        resize(*frame, *frame, Size(), escala, escala, INTER_AREA);
    }
}
//----------------------------------------------------------------------------------
// Función que hace el procesamiento del cuadro completo para la detección del láser.
Candidato DetectorLaser::procesarFrame()
{
    Mat frame;
    leerFrame(&frame); // 0. Leer el frame en BGR (ya reescalado a ANCHO_TRABAJO)
    Candidato ganador = procesarImagen(frame); // pasos 1 a 6
    dibujarResultado(&frame_color, &candidatos_, ganador_); // 7: dibujar (solo para debug)
    return ganador;
}
//----------------------------------------------------------------------------------
// Función que hace los pasos 1 a 6 sobre una imagen BGR que ya se tiene (de leerFrame o de la
// cámara de la torreta). No modifica bgr: si ya viene a ANCHO_TRABAJO solo se lee.
Candidato DetectorLaser::procesarImagen(const Mat &bgr)
{
    if (bgr.cols != ANCHO_TRABAJO) // mismo reescalado que leerFrame
    {
        double escala = (double)ANCHO_TRABAJO / bgr.cols;
        resize(bgr, frame_color, Size(), escala, escala, INTER_AREA);
    }
    else
        frame_color = bgr.clone(); // copia: procesarFrame dibuja encima y bgr no se toca

    // Creamos una lista vacía de objetos "Candidato"
    candidatos_.clear();
    // para segmentar, generamos una copia (el frame a color lo usamos luego)
    frame_procesado = frame_color.clone();

    umbralizar(&frame_procesado); // 1. Hallar los puntos brillantes (en base a un umbral)
    // Creamos una copia de la máscara porque luego la necesitamos para medir área, centro y redondez reales del punto
    frame_bin = frame_procesado.clone();
    aplicarMorfologia(&frame_procesado); // 2. Limpiar las manchas (ruido)
    buscarCandidatos(&frame_procesado, &frame_bin, &candidatos_); // 3: Armar candidatos
    evaluarCandidatos(&candidatos_); // 4 y 5: color y puntaje
    ganador_ = elegirGanador(&candidatos_); // 6: ganador (de tipo "Candidato")
    autoajustar(); // parte 6: umbral y cámara para el próximo cuadro
    return ganador_;
}
//===================================================================================
// Parte 2: ¿Qué zonas brillan? (pasos 1 a 3)
//----------------------------------------------------------------------------------
// Función para "binarizar" la imagen BGR:
void DetectorLaser::umbralizar(Mat *frame)
{
    vector<Mat> canales;
    split(*frame, canales);
    // Brillo = el canal más alto de cada píxel. Se guarda en brillo_ para el autoajuste (parte 6)
    brillo_ = max(max(canales[0], canales[1]), canales[2]);
    if (gParametros.contrasteLocal)
    {
        // Top-hat = brillo - apertura (el brillo sin los detalles más chicos que la ventana): queda
        // solo lo pequeño que brilla más que su entorno
        int lado = std::max(3, gParametros.contrasteVentana | 1);
        morphologyEx(brillo_, contraste_, MORPH_TOPHAT, getStructuringElement(MORPH_RECT, Size(lado, lado)));
        subtract(brillo_, contraste_, apertura_); // lo grande (paredes, lámparas), sin el láser
        // Entorno de lo claro (lámparas, también las lejanas, más chicas que la ventana): sus bordes y
        // esquinas tienen contraste alto y no deben fijar el umbral (ver medirEscena). El láser también
        // queda dentro, pero el umbral mide el fondo, no el láser.
        threshold(brillo_, cercaLampara_, gParametros.autoFondoMax, 255, THRESH_BINARY);
        dilate(cercaLampara_, cercaLampara_, getStructuringElement(MORPH_RECT, Size(lado, lado)));
        canal_ = contraste_;
    }
    else
        canal_ = brillo_;
    threshold(canal_, *frame, gParametros.umbralGrisMin, gParametros.valorBinario, THRESH_BINARY);
    /*cvtColor(*frame, *frame, COLOR_BGR2GRAY); // Pasamos de BGR (3 canales) a escala de grises (un puro canal)
    // Binarizamos la imagen según un umbralGrisMin, aplicando valorBinario (255) a los valores mayores a dicho umbral
    threshold(*frame, *frame, gParametros.umbralGrisMin, gParametros.valorBinario, THRESH_BINARY);*/
}
//----------------------------------------------------------------------------------
// Función para "limpiar" la imagen de puntos. Dilatar: expandir un punto para destacar el punto encontrado
// erosionar: reducir un punto para eliminar ruido (tienen menor tamaño)
void DetectorLaser::aplicarMorfologia(Mat *frame)
{
    // OpenCV tira error si se erosiona o dilata con un tamano de 0 pixeles, los if lo evitan.

    if(gParametros.erosionPix != 0){ // si hay erosión:
        // Un pixel es blanco solo si todos los píxeles bajo el kernel son blancos. Sirve para eliminar bordes y manchas
        // La siguiente función crea un kernel rectangular (MORPH_RECT) de tamaño erosionPix x erosionPix
        Mat elementoErosion = getStructuringElement( MORPH_RECT,Size(gParametros.erosionPix,gParametros.erosionPix));

        // erosiona tantas veces como diga erosionIteraciones
        for(int i = gParametros.erosionIteraciones; i>0; i--){
            erode(*frame,*frame,elementoErosion);
        }
    }
    // misma idea que la erosión, pero aquí un pixel se vuelve blanco si en el kernel hay al menos un pixel blanco. 
    if(gParametros.dilatacionPix != 0){ // si hay dilatación:
        Mat elementoDilatacion = getStructuringElement( MORPH_RECT,Size(gParametros.dilatacionPix,gParametros.dilatacionPix));

        // dilata tantas veces como diga dilatacionIteraciones
        for(int i = gParametros.dilatacionIteraciones; i>0; i--){
            dilate(*frame,*frame,elementoDilatacion);
        }
    }
}
//----------------------------------------------------------------------------------
// Función que junta a todos los candidatos y calcula sus estadísticas (centroide, área, cuadro)
vector<Candidato>* DetectorLaser::buscarCandidatos(Mat *frame, Mat *frame_bin, vector<Candidato>* candidatos)
{
    Mat etiquetas, estadisticas, centroides; // matrices vacías para almacenar los datos a continuación:
    // etiquetas: imagen donde cada píxel tiene el número de su mancha
    // estadísticas: tiene una fila por mancha con su caja (left, top, width, height) y su área
    // centroides: es el centroide de cada mancha, pero acá no lo usamos (lo calculamos luego)
    // conectividad 8 (píxeles juntos si se tocan por un lado o diagonal), etiquetas de 32 bits y -1 para eliminar fondo
    int numObjetos = connectedComponentsWithStats(*frame, etiquetas, estadisticas, centroides, 8, CV_32S) - 1;
    numObjetos_ = numObjetos; // el autoajuste sube el umbral si hay demasiadas manchas

    const int   MAX_OBJETOS = gParametros.candMaxObjetos; // cantidad máxima de candidatos
    const float AREA_MIN = gParametros.candAreaMin; // 4 px: el laser mide 2x2 como minimo
    const float AREA_MAX = gParametros.candAreaMax;

    if (numObjetos > 0 && numObjetos < MAX_OBJETOS) // recorrido por los candidatos
    {
        for (int k = 1; k <= numObjetos; k++) // la etiqueta 0 es el fondo
        {
            // para cada mancha se extrae su esquina superior izquierda, ancho y alto: 
            Rect caja(estadisticas.at<int>(k, CC_STAT_LEFT),  estadisticas.at<int>(k, CC_STAT_TOP),
                      estadisticas.at<int>(k, CC_STAT_WIDTH), estadisticas.at<int>(k, CC_STAT_HEIGHT));

            // Es parte de la máscara si es parte de la mancha "k" y era brillante antes de dilatar:
            Mat mascara = (etiquetas(caja) == k) & (*frame_bin)(caja);

            Moments momento = moments(mascara, true); // momentos para cálculo de área y centro
            float area = (float)momento.m00;

            // >= para que un punto de exactamente 2x2 (area 4) pase
            if(area >= AREA_MIN && area < AREA_MAX)
            {
                // circulo minimo que encierra la mancha
                vector<Point> puntos; // lista de coordeandas (x,y)
                findNonZero(mascara, puntos); // se rellenan las coordenadas solo en puntos no vacíos
                // Esto es para almacenar las salidas de minEnclosingCircle:
                Point2f centro; // realmente el centro no lo usamos
                float radio;
                minEnclosingCircle(puntos, centro, radio);
                // minEnclosingCircle recibe centros de pixel, entonces el círculo solo abarca estos centros, se
                // debe agrandar y para ello se suma medio píxel para corregir esto
                radio += 0.5f;

                float cx = caja.x + (float)(momento.m10 / momento.m00);
                float cy = caja.y + (float)(momento.m01 / momento.m00);

                // Contraste local: descarta lo que está pegado a un objeto grande y brillante (esquinas y
                // bordes de lámparas). Cerca del láser lo grande es la pared, mucho más oscura que el punto.
                if (gParametros.contrasteLocal && gParametros.contrasteFondoMaxPct > 0 && !apertura_.empty())
                {
                    int r = std::max(3, gParametros.contrasteVentana | 1);
                    Rect zona = Rect((int)cx - r, (int)cy - r, 2 * r + 1, 2 * r + 1) & Rect(0, 0, brillo_.cols, brillo_.rows);
                    double fondoCerca, pico;
                    minMaxLoc(apertura_(zona), nullptr, &fondoCerca);
                    minMaxLoc(brillo_(caja), nullptr, &pico);
                    if (fondoCerca * 100.0 > pico * gParametros.contrasteFondoMaxPct) continue;
                }

                // Se llena la ficha del candidato (centroide en coordenadas de la imagen)
                Candidato nuevo;
                nuevo.x = cx;
                nuevo.y = cy;
                nuevo.area = area;
                nuevo.areaCirculoMin = (float)CV_PI * radio * radio;

                // la agrega a la lista (al final)
                candidatos->push_back(nuevo);
            }
        }
    } else if (numObjetos >= MAX_OBJETOS){
    }
    return candidatos;
}
//===================================================================================
// PARTE 3: ¿Es un láser? (pasos 4 y 5)
// Halo de color alrededor de cada candidato y su puntaje
//----------------------------------------------------------------------------------
// Función que asigna un puntaje a cada candidate en base al color del láser, a su tamaño y forma. 
void DetectorLaser::evaluarCandidatos(vector<Candidato>* candidatos)
{
    int TAMANO_CUADRADO    = gParametros.colorTamanoCuadrado;
    int S_MIN              = gParametros.colorSMin;
    int S_MAX              = gParametros.colorSMax;
    // los rangos de tono y el minimo de pixeles ahora vienen de cada color en gParametros.coloresLaser

    // busca el halo de cada color de laser alrededor de cada candidato y se queda con el mejor
    contarColor(TAMANO_CUADRADO, S_MIN, S_MAX, candidatos);

    // combina color, tamano y redondez en un puntaje
    calcularPuntajes(candidatos);
}
//----------------------------------------------------------------------------------
// Función que busca el contorno de color alrededor de cada candidato. Prueba cada color de láser de
// gParametros.coloresLaser (hoy solo rojo) y se queda con el más convincente. Cada conteo se
// divide por el mínimo de píxeles de su color (nivel), así el rojo (mínimo más bajo) se prefiere y
// los demás colores solo ganan si su contorno es claramente mejor.
void DetectorLaser::contarColor(int TAMANO_CUADRADO, int S_MIN, int S_MAX, vector<Candidato>* candidatos)
{
    for (int i = 0; i < (int)candidatos->size(); i++) // recorrido por los candidatos
    {
        Candidato* cand = &candidatos->at(i); // puntero al candidato i del vector. 

        // Si el cuadrado se sale de la imagen, se salta SOLO este candidato (continue, no return)
        if(cand->x >= frame_color.cols - TAMANO_CUADRADO) continue;
        if(cand->x <= TAMANO_CUADRADO) continue;
        if(cand->y >= frame_color.rows - TAMANO_CUADRADO) continue;
        if(cand->y <= TAMANO_CUADRADO) continue;

        // Cuadrado alrededor del candidato donde se busca el contorno (esquina superior izquierda, ancho, alto)
        Rect cuadrado(cand->x - TAMANO_CUADRADO, cand->y - TAMANO_CUADRADO,
                      2 * TAMANO_CUADRADO, 2 * TAMANO_CUADRADO);

        // Recortamos esa zona del frame a color y la pasamos a HSV una sola vez (sirve para todos los colores)
        Mat zona = frame_color(cuadrado).clone();
        cvtColor(zona, zona, COLOR_BGR2HSV);

        // Probamos cada color de láser y nos quedamos con el de mayor nivel
        for (int c = 0; c < (int)gParametros.coloresLaser.size(); c++)
        {
            const ColorLaser &color = gParametros.coloresLaser[c];

            // Píxeles con el tono del primer rango y saturación suficiente (blanco = sí, negro = no)
            Mat enRango;
            inRange(zona, Scalar(color.hMin1, S_MIN, 0), Scalar(color.hMax1, S_MAX, 255), enRango);
            // El rojo tiene un segundo rango (su tono da la vuelta en 0/180): se suma con un "o" (|)
            if (color.hMin2 >= 0)
            {
                Mat enRango2;
                inRange(zona, Scalar(color.hMin2, S_MIN, 0), Scalar(color.hMax2, S_MAX, 255), enRango2);
                enRango |= enRango2;
            }

            // Nivel = píxeles de contorno / mínimo de ese color. >= 1 significa "tiene contorno de este color"
            int conteo = countNonZero(enRango);
            float nivel = conteo / (float)color.minPixeles;

            // Nos quedamos con el color más convincente para este candidato
            if (nivel > cand->nivelColor)
            {
                cand->nivelColor = nivel;
                cand->idColor = c;
                cand->conteoColor = conteo;
            }
        }
    }
}
//----------------------------------------------------------------------------------
// Función que define la forma de evaluar los candidatos: nivel del color, tamaño esperado y redondez (forma)
// además construye parejas en caso de haberlas. 
void DetectorLaser::calcularPuntajes(vector<Candidato>* candidatos)
{

    // pesos del puntaje (float para que no se trunquen los cálculos)
    const float pesoColor = gParametros.puntajeColor;
    const float pesoColorExtra = gParametros.puntajeColorExtra;
    const float pesoTamano = gParametros.puntajeTamano;
    const float pesoRedondez = gParametros.puntajeRedondez;

    const float AREA_ESPERADA = gParametros.areaEsperada;
    const float AREA_DIF_MAX = gParametros.areaDifMax;

    const float PAREJA_DIST_MIN = gParametros.parejaDistMin;
    const float PAREJA_DIST_MAX = gParametros.parejaDistMax;

    // con cuanto color se obtienen todos los puntos extra: 3 veces el minimo del color
    const float NIVEL_COLOR_EXTRA = 3.0f;

    float fraccionColorExtra; // esto determina qué fracción de los puntos extra de colo recibe cada candidato.

    // recorre todos los candidatos
    for (int i = 0; i < (int)candidatos->size(); i++)
    {
        Candidato *cand = &candidatos->at(i);

        // Color: si supera el minimo de su color (nivel > 1), suma puntos. El nivel ya viene
        // dividido por el minimo de ese color, asi un verde necesita mas halo que un rojo.
        if(cand->nivelColor > 1.0f){
            // puntos fijos por tener halo de color
            cand->puntaje = cand->puntaje + pesoColor;

            // puntos extra segun cuanto color hay, hasta nivel 3
            fraccionColorExtra = std::min(cand->nivelColor / NIVEL_COLOR_EXTRA, 1.0f);
            float colorExtra = fraccionColorExtra * pesoColorExtra;
            cand->puntaje = cand->puntaje + colorExtra;
        }

        // Tamaño: que tan cerca esta del area esperada. diferencia de area
        float difArea = std::fabs(cand->area - AREA_ESPERADA);
        float fraccionDif;
        // diferencia como fraccion, con tope en 1
        if(difArea < AREA_DIF_MAX) fraccionDif = difArea / AREA_DIF_MAX;
        else fraccionDif = 1.0f;

        // 1 menos la fraccion: mientras menor la diferencia, mayor el multiplicador
        float cercaniaArea = std::fabs(1.0f - fraccionDif);

        // suma puntos segun que tan cerca esta el area de la esperada
        cand->puntaje = cand->puntaje + pesoTamano * cercaniaArea;


        // Redondez: area de la mancha / area del circulo minimo
        // tope en 1: la redondez nunca aporta mas que pesoRedondez
        float redondez = std::min(cand->area / cand->areaCirculoMin, 1.0f);
        cand->puntaje = cand->puntaje + pesoRedondez * redondez;

        // Parejas: busca candidatos cercanos y anota idPareja
        if(cand->idPareja == -1)
        {
            // si todavia no tiene pareja, revisa los demas
            for(int n = 0; n < (int)candidatos->size(); n++)
            {
                if(n != i) // no se empareja consigo mismo
                {
                    float difx = std::fabs(cand->x - (candidatos->at(n)).x);
                    float dify = std::fabs(cand->y - (candidatos->at(n)).y);
                    float distancia = sqrt(difx*difx + dify*dify);

                    if(distancia < PAREJA_DIST_MAX && distancia > PAREJA_DIST_MIN)
                    {
                        // encontro pareja: anota el id en ambos
                        cand->idPareja = n;
                        (candidatos->at(n)).idPareja = i;
                    }
                }
            }
        }

    }
}
//===================================================================================
// PARTE 4: ELEGIR GANADOR (paso 6)
//--------------------
// Función que evalúa todos los escenarios posibles de victoria para puntos solitarios o en pareja.
Candidato DetectorLaser::elegirGanador(vector<Candidato>* candidatos)
{
    const float MIN_SOLITARIO = gParametros.ganadorMinSolitario;
    const float MIN_PAREJA = gParametros.ganadorMinPareja;
    const float BONO_PAREJA = gParametros.ganadorBonoPareja;

    int idMejorPareja = -1; // indice del MEJOR miembro de la mejor pareja
    int idMejorSolitario = -1;
    float puntajeMejorSolitario = 0.0f;
    float puntajeMejorPareja = 0.0f;

    for(int i = 0; i < (int)candidatos->size(); i++)
    {
        Candidato *cand = &candidatos->at(i);

        if(cand->idPareja == -1){ // solitario
            if(cand->puntaje > MIN_SOLITARIO){
                if(cand->puntaje > puntajeMejorSolitario){
                    idMejorSolitario = i;
                    puntajeMejorSolitario = cand->puntaje;
                }
            }
        } else { // en pareja
            const Candidato &companero = candidatos->at(cand->idPareja);
            float puntajePareja = (cand->puntaje + companero.puntaje) / 2.0f + BONO_PAREJA;
            if(puntajePareja > MIN_PAREJA){
                if(puntajePareja > puntajeMejorPareja)
                {
                    // de la pareja se queda el miembro con mejor puntaje propio (el punto, no su reflejo)
                    idMejorPareja = (cand->puntaje >= companero.puntaje) ? i : cand->idPareja;
                    puntajeMejorPareja = puntajePareja;
                }
            }
        }
    }

    if(idMejorPareja == -1 && idMejorSolitario == -1){
        Candidato ninguno; // esLaser = false: en este cuadro no se vio el laser
        return ninguno;
    }
    else if(idMejorPareja == -1 && idMejorSolitario != -1){
        (candidatos->at(idMejorSolitario)).esLaser = true;
        return candidatos->at(idMejorSolitario);
    } else if(idMejorPareja != -1 && idMejorSolitario == -1){
        (candidatos->at(idMejorPareja)).esLaser = true;
        return candidatos->at(idMejorPareja);
    } else {
        if(puntajeMejorSolitario > puntajeMejorPareja){   // antes comparaba con el ultimo puntaje de pareja calculado
            (candidatos->at(idMejorSolitario)).esLaser = true;
            return candidatos->at(idMejorSolitario);
        } else {
            (candidatos->at(idMejorPareja)).esLaser = true;
            return candidatos->at(idMejorPareja);
        }
    }

} // elegirGanador
//===================================================================================
// PARTE 5: DIBUJAR (paso 7)
//----------------------------------------------------------------------------------
// Función que dibuja sobre el frame lo que pensó el detector (solo para debug y ajuste de parámetros):
// un punto con su puntaje y color en cada candidato, una línea entre parejas y un círculo verde en el ganador.
// Recordar que OpenCV usa colores en orden B, G, R.
void DetectorLaser::dibujarResultado(Mat *frame, const vector<Candidato>* candidatos, const Candidato &ganador) const
{
    for(int i = 0; i < (int)candidatos->size(); i++) // recorrido por los candidatos
    {
        const Candidato* cand = &candidatos->at(i);

        // Punto rojo en cada candidato (radio 2, grosor 3)
        circle(*frame, Point(cand->x, cand->y), 2, Scalar(0,0,255), 3);

        // Texto al lado: su puntaje con un decimal y, si tiene halo, el color de láser que ganó
        ostringstream texto;
        texto << fixed << setprecision(1) << cand->puntaje;
        if(cand->idColor >= 0) texto << " " << gParametros.coloresLaser[cand->idColor].nombre;
        putText(*frame, texto.str(), Point(cand->x + 7, cand->y + 7), FONT_HERSHEY_PLAIN, 1, Scalar(0,0,250));

        // Si está en pareja, una línea roja hasta su compañero
        if(cand->idPareja != -1)
        {
            float xPareja = (candidatos->at(cand->idPareja)).x;
            float yPareja = (candidatos->at(cand->idPareja)).y;
            line(*frame, Point(cand->x, cand->y), Point(xPareja, yPareja), Scalar(0,0,255), 1, LINE_AA, 0);
        }
    }

    // Si hubo ganador, un círculo verde a su alrededor (radio 5, grosor 3)
    if(ganador.esLaser == true)
    {
        circle(*frame, Point(ganador.x, ganador.y), 5, Scalar(0,255,0), 3);
    }

    // Estado del autoajuste en la esquina superior izquierda (umbral y, si la maneja, la cámara)
    ostringstream estado;
    estado << (gParametros.contrasteLocal ? "umbral contraste " : "umbral brillo ") << gParametros.umbralGrisMin;
    if (pipe_) estado << " | shutter " << shutter_ << " us | ganancia " << fixed << setprecision(1) << ganancia_;
    estado << " | auto " << (gParametros.autoAjuste ? "on" : "off");
    putText(*frame, estado.str(), Point(5, 15), FONT_HERSHEY_PLAIN, 1, Scalar(0,255,255));
}
//----------------------------------------------------------------------------------
// Función que entrega el frame a color con los dibujos de dibujarResultado (para mostrarlo en pantalla)
Mat DetectorLaser::obtenerCuadroAnotado()
{
    return frame_color;
}
//----------------------------------------------------------------------------------
// Función que entrega la máscara de brillo con morfología (para ver qué está segmentando el detector)
Mat DetectorLaser::obtenerCuadroUmbral()
{
    return frame_procesado;
}
//----------------------------------------------------------------------------------
// Función que dibuja sobre img lo del último cuadro: los candidatos (como dibujarResultado) y una
// miniatura de la máscara de brillo (1/4 del tamaño) en la esquina superior derecha, con borde
// amarillo. img debe tener el tamaño del cuadro procesado (ANCHO_TRABAJO de ancho).
void DetectorLaser::dibujar(Mat &img) const
{
    dibujarResultado(&img, &candidatos_, ganador_);
    if (frame_procesado.empty() || img.cols < 8 || img.rows < 8)
        return;
    Mat mini, mini_bgr;
    resize(frame_procesado, mini, Size(img.cols / 4, img.rows / 4), 0, 0, INTER_AREA);
    if (img.channels() == 3) cvtColor(mini, mini_bgr, COLOR_GRAY2BGR);
    else mini_bgr = mini;
    Rect zona(img.cols - mini_bgr.cols, 0, mini_bgr.cols, mini_bgr.rows);
    mini_bgr.copyTo(img(zona));
    rectangle(img, zona, Scalar(0, 255, 255), 1);
}

//===================================================================================
// PARTE 6: AUTOAJUSTE
// Se ejecuta en cada cuadro, después de elegir el ganador, y prepara el siguiente:
//   1. Mide la escena: el fondo (percentiles altos del brillo), cuánto está saturado y, si hubo
//      ganador, el brillo del láser.
//   2. Umbral (software, cada cuadro): si se está siguiendo el láser, a mitad de camino entre el
//      fondo y el láser; si no, justo sobre el fondo para que cualquier punto que destaque pase a
//      ser candidato (el color, el tamaño y la redondez deciden después).
//   3. Cámara (shutter y ganancia, solo con rpicam-vid): buscando, lleva el fondo a un nivel fijo
//      (escena oscura -> más ganancia; mucha luz -> menos ganancia y luego menos shutter).
//      Siguiendo, solo corrige si el láser se satura o queda muy tenue, o si el fondo sube demasiado.
//      rpicam-vid no acepta cambios en marcha: se reinicia (se pierden unos cuadros), por eso solo
//      se cambia cuando la escena lleva un rato fuera de rango y no más de una vez por segundo.
//----------------------------------------------------------------------------------
// Para llevar un brillo b a un objetivo o, la exposición se multiplica por (o/b)^EXPONENTE. Medido en
// la Pi (2026-11-30): el percentil 99 del fondo respondió casi lineal a la exposición (x0.44 -> x0.40,
// x3.2 -> x3.2), así que 1.0. Con un exponente mayor (la gamma del ISP sería 2.2) cada cambio se pasaba
// de largo y la cámara oscilaba. Si la respuesta real es más curva, 1.0 corrige de menos y converge en
// más pasos, pero no oscila.
const double GAMMA_APROX = 1.0;
// Un cambio nunca multiplica ni divide la exposición por más de esto
const double FACTOR_MAX_PASO = 4.0;
// Zona muerta: si la exposición pedida difiere menos que este factor, no se reinicia la cámara
// (1.5 en exposición es ~20 % en brillo)
const double BANDA_CAMARA = 1.5;
// Brillo desde el que un píxel se cuenta como saturado
const int BRILLO_SATURADO = 250;
//----------------------------------------------------------------------------------
// Percentil p (0 a 1) de un histograma de 256 niveles, contando solo los niveles 0..hasta-1
static float percentilHist(const Mat &hist, int hasta, double p)
{
    double total = 0;
    for (int i = 0; i < hasta; i++) total += hist.at<float>(i);
    if (total <= 0) return 0.0f;
    double objetivo = p * total, acumulado = 0;
    for (int i = 0; i < hasta; i++)
    {
        acumulado += hist.at<float>(i);
        if (acumulado >= objetivo) return (float)i;
    }
    return (float)(hasta - 1);
}
//----------------------------------------------------------------------------------
// Función que mide la escena sobre el brillo del último cuadro. El láser son unos pocos píxeles,
// así que no mueve los percentiles 99 y 99.9: esos miden el fondo. Los saturados se cuentan aparte
// para que una lámpara no se lleve el umbral a 255.
DetectorLaser::MedidaEscena DetectorLaser::medirEscena() const
{
    MedidaEscena m;
    int tamano = 256;
    float rango[] = {0, 256};
    const float *rangos[] = {rango};
    Mat hist;
    calcHist(&brillo_, 1, 0, Mat(), hist, 1, &tamano, rangos);

    double saturados = 0;
    for (int i = BRILLO_SATURADO; i < 256; i++) saturados += hist.at<float>(i);
    m.fraccionSaturada = (float)(saturados / brillo_.total());
    // Con contraste local las lámparas no estorban al umbral, pero sí a la cámara si cuentan como
    // fondo: ahí se usa el percentil 90 (lámparas de menos del 10 % de la imagen no lo mueven)
    m.fondoMedio = percentilHist(hist, BRILLO_SATURADO, gParametros.contrasteLocal ? 0.90 : 0.99);
    m.fondoAlto  = percentilHist(hist, BRILLO_SATURADO, 0.999);

    // Canal umbralizado: sin contrasteLocal es el mismo brillo
    if (canal_.data == brillo_.data)
        m.fondoCanal = m.fondoAlto;
    else
    {
        // Sin el entorno de las lámparas; si casi toda la imagen es lámpara, con todo
        Mat histCanal, lejos;
        if (!cercaLampara_.empty()) lejos = (cercaLampara_ == 0);
        if (!lejos.empty() && countNonZero(lejos) < (int)(canal_.total() / 10)) lejos.release();
        calcHist(&canal_, 1, 0, lejos, histCanal, 1, &tamano, rangos);
        m.fondoCanal = percentilHist(histCanal, 256, 0.999);
    }

    // Brillo y canal del láser: el máximo en un cuadrado de 9x9 alrededor del ganador
    m.picoLaser = -1.0f;
    m.picoCanal = -1.0f;
    if (ganador_.esLaser)
    {
        Rect zona = Rect((int)ganador_.x - 4, (int)ganador_.y - 4, 9, 9) & Rect(0, 0, brillo_.cols, brillo_.rows);
        if (zona.area() > 0)
        {
            double maximo;
            minMaxLoc(brillo_(zona), nullptr, &maximo);
            m.picoLaser = (float)maximo;
            minMaxLoc(canal_(zona), nullptr, &maximo);
            m.picoCanal = (float)maximo;
        }
    }
    return m;
}
//----------------------------------------------------------------------------------
// Función que mide la escena, actualiza los promedios y ajusta umbral y cámara
void DetectorLaser::autoajustar()
{
    if (!gParametros.autoAjuste || brillo_.empty()) return;
    MedidaEscena m = medirEscena();

    // ¿Se está siguiendo el láser? Se tolera perderlo medio segundo (un parpadeo no cuenta)
    if (ganador_.esLaser) cuadrosSinLaser_ = 0;
    else if (cuadrosSinLaser_ < 1000000) cuadrosSinLaser_++;
    bool siguiendo = cuadrosSinLaser_ < max(1, gParametros.camFps / 2);

    // Promedios móviles: suavizan el ruido de un cuadro a otro. Sin medida previa (al partir o
    // después de cambiar la cámara) se parte de la medida actual.
    const float A = 0.1f;
    if (fondoMedioF_ < 0)
    {
        fondoMedioF_ = m.fondoMedio;
        fondoAltoF_ = m.fondoCanal;
        saturadaF_ = m.fraccionSaturada;
    }
    else
    {
        fondoMedioF_ += A * (m.fondoMedio - fondoMedioF_);
        fondoAltoF_  += A * (m.fondoCanal - fondoAltoF_);
        saturadaF_   += A * (m.fraccionSaturada - saturadaF_);
    }
    if (m.picoLaser >= 0)
        picoLaserF_ = (picoLaserF_ < 0) ? m.picoLaser : picoLaserF_ + 0.3f * (m.picoLaser - picoLaserF_);
    if (m.picoCanal >= 0)
        picoCanalF_ = (picoCanalF_ < 0) ? m.picoCanal : picoCanalF_ + 0.3f * (m.picoCanal - picoCanalF_);
    if (!siguiendo) picoLaserF_ = picoCanalF_ = -1.0f;

    ajustarUmbral(siguiendo);
    if (pipe_) ajustarCamara(siguiendo);
}
//----------------------------------------------------------------------------------
// Función que mueve umbralGrisMin hacia su objetivo (de a poco, para no saltar con el ruido)
void DetectorLaser::ajustarUmbral(bool siguiendo)
{
    float objetivo;
    if (siguiendo && picoCanalF_ > 0)
        objetivo = (fondoAltoF_ + picoCanalF_) / 2.0f;          // a mitad entre fondo y láser
    else
        objetivo = fondoAltoF_ + gParametros.autoMargenUmbral;   // buscando: justo sobre el fondo
    objetivo = std::min(std::max(objetivo, (float)gParametros.autoUmbralMin), (float)(BRILLO_SATURADO - 1));

    if (umbralF_ < 0) umbralF_ = (float)gParametros.umbralGrisMin;
    umbralF_ += 0.2f * (objetivo - umbralF_);

    // Demasiadas manchas: buscarCandidatos descarta el cuadro entero, así que se sube rápido
    if (numObjetos_ >= gParametros.candMaxObjetos)
        umbralF_ = std::min(umbralF_ + 10.0f, (float)(BRILLO_SATURADO - 1));

    gParametros.umbralGrisMin = cvRound(umbralF_);
}
//----------------------------------------------------------------------------------
// Función que decide si hay que cambiar la exposición de la cámara y cuánto
void DetectorLaser::ajustarCamara(bool siguiendo)
{
    cuadrosDesdeCambio_++;
    const double fondo = std::max(1.0f, fondoMedioF_);
    const char *motivo = "";
    double factor = 1.0;

    if (!siguiendo)
    {
        // Buscando: el fondo al nivel objetivo
        factor = pow(gParametros.autoFondoObjetivo / fondo, GAMMA_APROX);
        motivo = factor > 1 ? "buscando, escena oscura" : "buscando, escena clara";
    }
    else if (picoLaserF_ >= gParametros.autoPicoMax)
    {
        // El láser se satura: se vuelve blanco y pierde el halo de color
        factor = pow(0.8 * gParametros.autoPicoMax / picoLaserF_, GAMMA_APROX);
        motivo = "laser saturado";
    }
    else if (fondo > gParametros.autoFondoMax)
    {
        // El fondo se acerca al láser: menos margen para el umbral
        factor = pow(gParametros.autoFondoObjetivo / fondo, GAMMA_APROX);
        motivo = "fondo muy claro";
    }
    else if (picoLaserF_ > 0 && picoLaserF_ < gParametros.autoPicoMin && fondo < gParametros.autoFondoObjetivo)
    {
        // Láser tenue (sin color) y el fondo deja subir: hasta el fondo objetivo, sin saturar el láser
        factor = std::min(pow(gParametros.autoFondoObjetivo / fondo, GAMMA_APROX),
                          pow(0.8 * gParametros.autoPicoMax / picoLaserF_, GAMMA_APROX));
        motivo = "laser tenue";
    }

    // Mucha luz: con muchos píxeles saturados se baja sí o sí, y con la mitad de eso no se sube
    // (la histéresis evita que suba y baje una y otra vez)
    // Con contraste local unas lámparas saturadas no molestan: solo cuenta si es mucho más (luz de día)
    const double limiteSat = gParametros.autoSaturadosMilesimas / 1000.0 * (gParametros.contrasteLocal ? 10 : 1);
    if (saturadaF_ > limiteSat)
    {
        factor = std::min(factor, 0.5);
        motivo = "mucha luz (saturados)";
    }
    else if (saturadaF_ > limiteSat / 2)
        factor = std::min(factor, 1.0);

    factor = std::min(std::max(factor, 1.0 / FACTOR_MAX_PASO), FACTOR_MAX_PASO);

    // Lo que la cámara puede dar: de shutter mínimo con ganancia 1 a shutter máximo con ganancia máxima
    const double exposicion = shutter_ * (double)ganancia_;
    const double expMin = gParametros.autoShutterMin * 1.0;
    const double expMax = shutterMaximo() * (double)gParametros.autoGananciaMax;
    const double nueva = std::min(std::max(exposicion * factor, expMin), expMax);
    factor = nueva / exposicion;

    // Solo si lleva varios cuadros seguidos fuera de la zona muerta y pasó al menos un segundo
    if (factor > BANDA_CAMARA || factor < 1.0 / BANDA_CAMARA) cuadrosPidiendoCambio_++;
    else cuadrosPidiendoCambio_ = 0;
    if (cuadrosPidiendoCambio_ >= gParametros.autoCuadrosConfirmar && cuadrosDesdeCambio_ >= gParametros.camFps)
        aplicarExposicion(nueva, motivo);
}
//----------------------------------------------------------------------------------
// Función que reparte la exposición entre shutter y ganancia y reinicia la cámara. Se prefiere el
// shutter base (10 ms, sin franjas con luz de 50 Hz) y la ganancia hace el resto; el shutter solo
// se acorta si ni con ganancia 1 alcanza (mucha luz) y solo se alarga si la ganancia ya está al máximo.
void DetectorLaser::aplicarExposicion(double exposicion, const char *motivo)
{
    int shutter = gParametros.autoShutterBase;
    double ganancia = exposicion / shutter;
    if (ganancia < 1.0)
    {
        ganancia = 1.0;
        shutter = std::max(gParametros.autoShutterMin, (int)exposicion); // con luz artificial puede haber franjas
    }
    else if (ganancia > gParametros.autoGananciaMax)
    {
        ganancia = gParametros.autoGananciaMax;
        shutter = std::min(shutterMaximo(), (int)(exposicion / ganancia));
        // Sobre el shutter base, múltiplos de él (20 ms, 30 ms...): siguen sin franjas
        if (shutter >= 2 * gParametros.autoShutterBase)
            shutter = (shutter / gParametros.autoShutterBase) * gParametros.autoShutterBase;
    }
    ganancia = std::round(ganancia * 10.0) / 10.0; // rpicam-vid con un decimal
    if (shutter == shutter_ && std::fabs(ganancia - ganancia_) < 0.05)
        return;

    // Cuánto cambia el brillo: se escalan umbral y láser para no perder el punto mientras se re-miden
    const double escalaBrillo = pow((shutter * ganancia) / (shutter_ * (double)ganancia_), 1.0 / GAMMA_APROX);

    ostringstream msg;
    msg << fixed << setprecision(1) << "Autoajuste (" << motivo << "): shutter " << shutter_ << " -> " << shutter
        << " us, ganancia " << ganancia_ << " -> " << ganancia
        << " (fondo " << (int)fondoMedioF_ << ", saturados " << setprecision(2) << saturadaF_ * 100 << " %)";
    cout << msg.str() << endl;

    cerrarCamaraPi();
    shutter_ = shutter;
    ganancia_ = (float)ganancia;
    abrirCamaraPi();

    // Para que al guardar los parámetros (escribirArchivo) quede lo último que funcionó
    gParametros.camShutter = shutter_;
    gParametros.camGananciaDecimas = cvRound(ganancia_ * 10);

    // El fondo se vuelve a medir desde cero; umbral y láser se escalan con el brillo
    fondoMedioF_ = -1.0f;
    if (umbralF_ > 0) umbralF_ = std::min((float)(umbralF_ * escalaBrillo), (float)(BRILLO_SATURADO - 1));
    if (picoLaserF_ > 0) picoLaserF_ = (float)std::min(picoLaserF_ * escalaBrillo, 255.0);
    if (picoCanalF_ > 0) picoCanalF_ = (float)std::min(picoCanalF_ * escalaBrillo, 255.0);
    cuadrosPidiendoCambio_ = 0;
    cuadrosDesdeCambio_ = 0;
}
//----------------------------------------------------------------------------------
// Shutter más largo que cabe en un cuadro a camFps (con un 5 % de margen) y en autoShutterMax
int DetectorLaser::shutterMaximo() const
{
    int porCuadro = (int)(0.95 * 1e6 / std::max(1, gParametros.camFps));
    return std::min(gParametros.autoShutterMax, porCuadro);
}
//===================================================================================
// PARTE 7: PARÁMETROS
// Valores por defecto y lectura/escritura de archivos de parámetros para ajustar en la Pi
//----------------------------------------------------------------------------------
// Constructor que carga los valores por defecto, reescalados de 1280x720 (CVproj) a 640x480 (Pi Camera).
// La imagen tiene 921600 / 307200 = 3 veces menos píxeles, así que:
//   - lo que se mide en ÁREA (píxeles contados) se divide por 3
//   - lo que se mide en LONGITUD (lados, distancias) se divide por sqrt(3) = 1.732
// Los pesos de puntaje y los umbrales de brillo/color no dependen de la resolución.
// Entre corchetes, el valor original a 1280x720.
Parametros::Parametros()
{
    // Paso 1-2: brillo y limpieza
    umbralGrisMin = 230;        // brillo mínimo para ser "brillante"
    valorBinario = 256;         // valor de los píxeles que pasan el umbral (se recorta a 255)
    erosionPix = 1;             // longitud [2]
    dilatacionPix = 2;          // longitud [4]
    erosionIteraciones = 0;     // 0 = no se erosiona (un kernel >= 2 borraría un láser de 2x2)
    dilatacionIteraciones = 2;

    // Paso 3: candidatos
    candMaxObjetos = 40;        // más manchas que esto = imagen ruidosa, no se arma ningún candidato
                                // (40: con contraste local cada lámpara lejana es una mancha)
    candAreaMin = 4;            // láser de 2x2 px como mínimo (no se escala) [50]
    candAreaMax = 100;          // área [700] (contraste local: el punto entra con su anillo)

    // Paso 4: color
    colorTamanoCuadrado = 6;    // longitud [10]: medio lado del cuadrado donde se busca el halo
    colorSMin = 20;             // saturación mínima del halo (descarta grises)
    colorSMax = 255;

    // Colores de láser. minPixeles es un área (píxeles contados), ya escalada a 640x480 [30].
    // El rojo es el preferido: los demás necesitan el doble de halo para empatar con un rojo,
    // así que solo ganan si son muy buenos candidatos. Desde 2026-12-02 solo rojo: en las capturas de
    // la Pi el láser se ve con núcleo blanco y anillo rojo, nunca verde, y el azul y el verde solo daban
    // falsos positivos (LED azul, bordes de paneles del techo, equipos del mesón). Para otro color,
    // agregar aquí su rango, ej. {"verde", 40, 75, -1, -1, 20} (520-532 nm).
    coloresLaser = {
        // nombre     rango H 1    rango H 2    minPixeles
        {"rojo",      0,  10,      170, 180,    10},
    };

    // Paso 5: puntaje
    puntajeColor = 10;          // puntos fijos por tener halo de color
    puntajeColorExtra = 30;     // puntos extra según cuánto halo hay
    puntajeTamano = 30;         // puntos por parecerse al área esperada
    puntajeRedondez = 30;       // puntos por ser redondo
    areaEsperada = 25;          // área [120] (la ajusta calibrar())
    areaDifMax = 40;            // área [200]: diferencia con la que se pierden todos los puntos de tamaño
    parejaDistMin = 12;         // longitud [20]: distancia mínima para formar pareja
    parejaDistMax = 40;         // longitud [70]: distancia máxima para formar pareja

    // Paso 6: elección del ganador
    ganadorMinSolitario = 50;   // puntaje mínimo de un solitario
    ganadorMinPareja = 65;      // puntaje mínimo de una pareja (con 50 ganaban dos manchas débiles de 30-36)
    ganadorBonoPareja = 20;     // bonificación de pareja

    // Parte 6: cámara de la Pi y autoajuste. Valores de partida de la calibración del 2026-11-30
    // (láser rojo, escena oscura): shutter 10000, ganancia 8, AWB 1.6/1.4, saturación 1.5.
    camFps = 50;
    camShutter = 10000;
    camGananciaDecimas = 80;
    camAwbRojoCent = 160;
    camAwbAzulCent = 140;
    camSaturacionCent = 150;
    autoAjuste = 1;
    autoFondoObjetivo = 50;     // en la escena calibrada el fondo quedó en ~50-80 con el láser en ~150
    autoFondoMax = 80;          // sobre esto la cámara baja la exposición aunque esté siguiendo el láser
    autoPicoMin = 80;
    autoPicoMax = 240;
    autoMargenUmbral = 25;
    autoUmbralMin = 30;
    autoSaturadosMilesimas = 20; // 2 % de la imagen saturada
    autoGananciaMax = 16;
    autoShutterBase = 10000;
    autoShutterMin = 100;
    autoShutterMax = 20000;
    autoCuadrosConfirmar = 10;

    // Contraste local (ver detector.h). Encendido por defecto desde 2026-12-02: con lámparas en la
    // escena el modo brillo perdía el láser (umbral y cámara seguían a las lámparas). Probado en vivo
    // en la Pi con ventana 25, candAreaMax 100, areaEsperada 25, areaDifMax 40, candMaxObjetos 40:
    // cámara estable en ~8 ms, láser en 74 % de los cuadros moviéndolo, sin falsos positivos vistos.
    // Con contrasteLocal 0 vuelve el modo brillo (usar áreas más chicas, ej. 40/12/30).
    contrasteLocal = 1;
    contrasteVentana = 25;
    contrasteFondoMaxPct = 50;
}
//----------------------------------------------------------------------------------
// Función que carga los parámetros desde un archivo de texto (para ajustar en la Pi sin recompilar).
// Formato: líneas pares = nombre del parámetro, líneas impares = su valor entero.
// Los parámetros que no aparecen en el archivo conservan su valor actual.
// Los colores de láser no se leen del archivo: se cambian en el constructor.
void Parametros::leerArchivo(string nombreArchivo)
{
    string linea, nombre;
    ifstream archivo(nombreArchivo);
    int indiceLinea = 0;

    // Leemos el archivo completo y guardamos cada par nombre -> valor en el mapa
    if (archivo.is_open())
    {
        while (getline(archivo, linea))
        {
            if (!linea.empty() && linea.back() == '\r') linea.pop_back(); // archivos hechos en Windows
            if(indiceLinea % 2 == 0){
                nombre = linea;               // línea par: nombre
            } else {
                // línea impar: valor. Un valor que no es número se ignora (stoi tiraría excepción)
                try { mapa[nombre] = stoi(linea); } catch (...) {}
            }
            indiceLinea++;
        }
        archivo.close();
    }

    // Copiamos al parámetro solo los nombres que aparecieron en el archivo
    // Paso 1-2: brillo y limpieza
    if(mapa.find("umbralGrisMin") != mapa.end()) umbralGrisMin = mapa["umbralGrisMin"];
    if(mapa.find("valorBinario") != mapa.end()) valorBinario = mapa["valorBinario"];
    if(mapa.find("erosionPix") != mapa.end()) erosionPix = mapa["erosionPix"];
    if(mapa.find("dilatacionPix") != mapa.end()) dilatacionPix = mapa["dilatacionPix"];
    if(mapa.find("erosionIteraciones") != mapa.end()) erosionIteraciones = mapa["erosionIteraciones"];
    if(mapa.find("dilatacionIteraciones") != mapa.end()) dilatacionIteraciones = mapa["dilatacionIteraciones"];
    // Paso 3: candidatos
    if(mapa.find("candMaxObjetos") != mapa.end()) candMaxObjetos = mapa["candMaxObjetos"];
    if(mapa.find("candAreaMin") != mapa.end()) candAreaMin = mapa["candAreaMin"];
    if(mapa.find("candAreaMax") != mapa.end()) candAreaMax = mapa["candAreaMax"];
    // Paso 4: color
    if(mapa.find("colorTamanoCuadrado") != mapa.end()) colorTamanoCuadrado = mapa["colorTamanoCuadrado"];
    if(mapa.find("colorSMin") != mapa.end()) colorSMin = mapa["colorSMin"];
    if(mapa.find("colorSMax") != mapa.end()) colorSMax = mapa["colorSMax"];
    if(mapa.find("rojoMinPixeles") != mapa.end()) coloresLaser[0].minPixeles = mapa["rojoMinPixeles"];
    // Paso 5: puntaje
    if(mapa.find("puntajeColor") != mapa.end()) puntajeColor = mapa["puntajeColor"];
    if(mapa.find("puntajeColorExtra") != mapa.end()) puntajeColorExtra = mapa["puntajeColorExtra"];
    if(mapa.find("puntajeTamano") != mapa.end()) puntajeTamano = mapa["puntajeTamano"];
    if(mapa.find("puntajeRedondez") != mapa.end()) puntajeRedondez = mapa["puntajeRedondez"];
    if(mapa.find("areaEsperada") != mapa.end()) areaEsperada = mapa["areaEsperada"];
    if(mapa.find("areaDifMax") != mapa.end()) areaDifMax = mapa["areaDifMax"];
    if(mapa.find("parejaDistMin") != mapa.end()) parejaDistMin = mapa["parejaDistMin"];
    if(mapa.find("parejaDistMax") != mapa.end()) parejaDistMax = mapa["parejaDistMax"];
    // Paso 6: elección del ganador
    if(mapa.find("ganadorMinSolitario") != mapa.end()) ganadorMinSolitario = mapa["ganadorMinSolitario"];
    if(mapa.find("ganadorMinPareja") != mapa.end()) ganadorMinPareja = mapa["ganadorMinPareja"];
    if(mapa.find("ganadorBonoPareja") != mapa.end()) ganadorBonoPareja = mapa["ganadorBonoPareja"];
    // Parte 6: cámara de la Pi y autoajuste
    if(mapa.find("camFps") != mapa.end()) camFps = mapa["camFps"];
    if(mapa.find("camShutter") != mapa.end()) camShutter = mapa["camShutter"];
    if(mapa.find("camGananciaDecimas") != mapa.end()) camGananciaDecimas = mapa["camGananciaDecimas"];
    if(mapa.find("camAwbRojoCent") != mapa.end()) camAwbRojoCent = mapa["camAwbRojoCent"];
    if(mapa.find("camAwbAzulCent") != mapa.end()) camAwbAzulCent = mapa["camAwbAzulCent"];
    if(mapa.find("camSaturacionCent") != mapa.end()) camSaturacionCent = mapa["camSaturacionCent"];
    if(mapa.find("autoAjuste") != mapa.end()) autoAjuste = mapa["autoAjuste"];
    if(mapa.find("autoFondoObjetivo") != mapa.end()) autoFondoObjetivo = mapa["autoFondoObjetivo"];
    if(mapa.find("autoFondoMax") != mapa.end()) autoFondoMax = mapa["autoFondoMax"];
    if(mapa.find("autoPicoMin") != mapa.end()) autoPicoMin = mapa["autoPicoMin"];
    if(mapa.find("autoPicoMax") != mapa.end()) autoPicoMax = mapa["autoPicoMax"];
    if(mapa.find("autoMargenUmbral") != mapa.end()) autoMargenUmbral = mapa["autoMargenUmbral"];
    if(mapa.find("autoUmbralMin") != mapa.end()) autoUmbralMin = mapa["autoUmbralMin"];
    if(mapa.find("autoSaturadosMilesimas") != mapa.end()) autoSaturadosMilesimas = mapa["autoSaturadosMilesimas"];
    if(mapa.find("autoGananciaMax") != mapa.end()) autoGananciaMax = mapa["autoGananciaMax"];
    if(mapa.find("autoShutterBase") != mapa.end()) autoShutterBase = mapa["autoShutterBase"];
    if(mapa.find("autoShutterMin") != mapa.end()) autoShutterMin = mapa["autoShutterMin"];
    if(mapa.find("autoShutterMax") != mapa.end()) autoShutterMax = mapa["autoShutterMax"];
    if(mapa.find("autoCuadrosConfirmar") != mapa.end()) autoCuadrosConfirmar = mapa["autoCuadrosConfirmar"];
    if(mapa.find("contrasteLocal") != mapa.end()) contrasteLocal = mapa["contrasteLocal"];
    if(mapa.find("contrasteVentana") != mapa.end()) contrasteVentana = mapa["contrasteVentana"];
    if(mapa.find("contrasteFondoMaxPct") != mapa.end()) contrasteFondoMaxPct = mapa["contrasteFondoMaxPct"];
}
//----------------------------------------------------------------------------------
// Función que guarda todos los parámetros actuales en un archivo de texto, con el mismo formato que
// lee leerArchivo (sirve para guardar una configuración que funciona, por ejemplo interior y exterior).
void Parametros::escribirArchivo(string nombreArchivo)
{
    ofstream archivo(nombreArchivo);

    // Cada parámetro en dos líneas: nombre y valor
    // Paso 1-2: brillo y limpieza
    archivo << "umbralGrisMin" << endl << umbralGrisMin << endl;
    archivo << "valorBinario" << endl << valorBinario << endl;
    archivo << "erosionPix" << endl << erosionPix << endl;
    archivo << "dilatacionPix" << endl << dilatacionPix << endl;
    archivo << "erosionIteraciones" << endl << erosionIteraciones << endl;
    archivo << "dilatacionIteraciones" << endl << dilatacionIteraciones << endl;
    // Paso 3: candidatos
    archivo << "candMaxObjetos" << endl << candMaxObjetos << endl;
    archivo << "candAreaMin" << endl << candAreaMin << endl;
    archivo << "candAreaMax" << endl << candAreaMax << endl;
    // Paso 4: color
    archivo << "colorTamanoCuadrado" << endl << colorTamanoCuadrado << endl;
    archivo << "colorSMin" << endl << colorSMin << endl;
    archivo << "colorSMax" << endl << colorSMax << endl;
    archivo << "rojoMinPixeles" << endl << coloresLaser[0].minPixeles << endl;
    // Paso 5: puntaje
    archivo << "puntajeColor" << endl << puntajeColor << endl;
    archivo << "puntajeColorExtra" << endl << puntajeColorExtra << endl;
    archivo << "puntajeTamano" << endl << puntajeTamano << endl;
    archivo << "puntajeRedondez" << endl << puntajeRedondez << endl;
    archivo << "areaEsperada" << endl << areaEsperada << endl;
    archivo << "areaDifMax" << endl << areaDifMax << endl;
    archivo << "parejaDistMin" << endl << parejaDistMin << endl;
    archivo << "parejaDistMax" << endl << parejaDistMax << endl;
    // Paso 6: elección del ganador
    archivo << "ganadorMinSolitario" << endl << ganadorMinSolitario << endl;
    archivo << "ganadorMinPareja" << endl << ganadorMinPareja << endl;
    archivo << "ganadorBonoPareja" << endl << ganadorBonoPareja << endl;
    // Parte 6: cámara de la Pi y autoajuste (camShutter y camGananciaDecimas = los actuales)
    archivo << "camFps" << endl << camFps << endl;
    archivo << "camShutter" << endl << camShutter << endl;
    archivo << "camGananciaDecimas" << endl << camGananciaDecimas << endl;
    archivo << "camAwbRojoCent" << endl << camAwbRojoCent << endl;
    archivo << "camAwbAzulCent" << endl << camAwbAzulCent << endl;
    archivo << "camSaturacionCent" << endl << camSaturacionCent << endl;
    archivo << "autoAjuste" << endl << autoAjuste << endl;
    archivo << "autoFondoObjetivo" << endl << autoFondoObjetivo << endl;
    archivo << "autoFondoMax" << endl << autoFondoMax << endl;
    archivo << "autoPicoMin" << endl << autoPicoMin << endl;
    archivo << "autoPicoMax" << endl << autoPicoMax << endl;
    archivo << "autoMargenUmbral" << endl << autoMargenUmbral << endl;
    archivo << "autoUmbralMin" << endl << autoUmbralMin << endl;
    archivo << "autoSaturadosMilesimas" << endl << autoSaturadosMilesimas << endl;
    archivo << "autoGananciaMax" << endl << autoGananciaMax << endl;
    archivo << "autoShutterBase" << endl << autoShutterBase << endl;
    archivo << "autoShutterMin" << endl << autoShutterMin << endl;
    archivo << "autoShutterMax" << endl << autoShutterMax << endl;
    archivo << "autoCuadrosConfirmar" << endl << autoCuadrosConfirmar << endl;
    archivo << "contrasteLocal" << endl << contrasteLocal << endl;
    archivo << "contrasteVentana" << endl << contrasteVentana << endl;
    archivo << "contrasteFondoMaxPct" << endl << contrasteFondoMaxPct << endl;

    archivo.close();
}
//----------------------------------------------------------------------------------
// Función que guarda solo lo que ajusta calibrar(): el umbral de brillo y el área esperada.
void Parametros::escribirCalibracion(string nombreArchivo)
{
    ofstream archivo(nombreArchivo);

    archivo << "umbralGrisMin" << endl << umbralGrisMin << endl;
    archivo << "areaEsperada" << endl << areaEsperada << endl;

    archivo.close();
}
