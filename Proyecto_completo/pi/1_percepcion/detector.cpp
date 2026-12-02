// Basado en CVproj de James Mare (https://github.com/JMare/CVproj), traducido y adaptado.
//
// El proyecto va en 7 partes:
//   Parte 1  Set-up              (paso 0)    abrirFuente, leerFrame, procesarFrame
//   Parte 2  Que zonas brillan?  (pasos 1-3) umbralizar, aplicarMorfologia, buscarCandidatos
//   Parte 3  Es un laser?        (pasos 4-5) evaluarCandidatos, contarColor, calcularPuntajes
//   Parte 4  Elegir ganador      (paso 6)    elegirGanador
//   Parte 5  Dibujar             (paso 7)    dibujarResultado, obtenerCuadroAnotado/Umbral
//   Parte 6  Autocalibracion                 calibrar (en construccion)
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

using namespace std;
using namespace cv;


//===================================================================================
// PARTE 1: Set-up (paso 0)
//----------------------------------------------------------------------------------
// Ancho de trabajo: los parámetros (áreas y distancias) están escalados a 640 px de ancho, como la
// Pi Camera a 640x480. Si la fuente entrega otro tamaño, leerFrame reescala cada frame a este ancho.
const int ANCHO_TRABAJO = 640;
//----------------------------------------------------------------------------------
// El constructor que se ejecuta automáticamente cuando se crea un objeto de esta clase
DetectorLaser::DetectorLaser(){
}
//----------------------------------------------------------------------------------
// Función que determina si la fuente va a venir de la cámara o de un video. 
void DetectorLaser::abrirFuente(int id_cam)
{
    // Abre la cámara de la raspberry (o del pc para debug)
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
// Función que permite la lectura constantes de frames provenientes de:
// 0 = webcam, 1 = archivo mp4, 2 = imagen fija
void DetectorLaser::leerFrame(Mat *frame)
{
    // >> es básicamente "sacar el siguiente frame de camara y ponerlo en frame"
    switch(FUENTE_FRAME){
        case 0: // cámara en vivo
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
    Mat brillo = max(max(canales[0], canales[1]), canales[2]);
    threshold(brillo, *frame, gParametros.umbralGrisMin, gParametros.valorBinario, THRESH_BINARY);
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

                // Se llena la ficha del candidato (centroide en coordenadas de la imagen)
                Candidato nuevo;
                nuevo.x = caja.x + (float)(momento.m10 / momento.m00);
                nuevo.y = caja.y + (float)(momento.m01 / momento.m00);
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
// gParametros.coloresLaser (rojo, verde, azul) y se queda con el más convincente. Cada conteo se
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

/*
//--------------------
// PARTE 6: AUTOCALIBRACION
// Fase 1 sube el umbral hasta que el fondo quede vacio; fase 2 lo baja hasta ver el laser
//--------------------

const int PASO_SUBIDA = 5;
const int PASO_BAJADA = 2;
const int PASO_FINAL = 4;

void DetectorLaser::calibrar()
{
    cout << "Asegurate de que el laser NO este en la imagen." << endl;

    cout << "Presiona Enter para continuar." << endl;
    system("read");

    // descarta los primeros cuadros para que la exposicion de la camara se estabilice
    for( int i = 0; i <= 30; i++)
    {
        leerCuadro(&cuadroColor);
    }

    vector<Candidato> candidatos;
    bool cuadroVacio = false;

    while (!cuadroVacio)
    {
        leerCuadro(&cuadroColor);
        Mat cuadroProc = cuadroColor.clone();

        umbralizar(&cuadroProc);
        Mat cuadroBin = cuadroProc.clone();
        aplicarMorfologia(&cuadroProc);

        candidatos.clear();   // solo los candidatos de ESTE cuadro
        buscarCandidatos(&cuadroProc, &cuadroBin, &candidatos);

        double areaEncontrada = 0;

        for(int  i = 0; i < candidatos.size(); i++){
            // el original sumaba en otra variable y esta quedaba siempre en 0
            areaEncontrada = areaEncontrada + (candidatos.at(i)).area;
        }

        if(areaEncontrada == 0) cuadroVacio = true;

        gParametros.umbralGrisMin = gParametros.umbralGrisMin + PASO_SUBIDA;

    }

    cout << "Calibracion del fondo terminada." << endl;
    cout << "Enciende el laser y asegurate de que este en la imagen." << endl;
    cout << "Presiona Enter para continuar." << endl;

    system("read");

    // ahora hay que comprobar que se encuentra el laser

    // descarta 30 cuadros
    for( int i = 0; i <= 30; i++)
    {
        leerCuadro(&cuadroColor);
    }

    bool laserEncontrado = false;

    // baja el umbral de a poco mientras busca el laser

    while(!laserEncontrado && gParametros.umbralGrisMin > 0)
    {

        leerCuadro(&cuadroColor);

        // clone es necesario: la asignacion no copia la imagen
        cuadroProc = cuadroColor.clone();

        umbralizar(&cuadroProc);
        cuadroBin = cuadroProc.clone();
        aplicarMorfologia(&cuadroProc);

        candidatos.clear();   // solo los candidatos de ESTE cuadro
        buscarCandidatos(&cuadroProc, &cuadroBin, &candidatos);

        evaluarCandidatos(&candidatos);

        Candidato ganador = elegirGanador(&candidatos);

        if(ganador.esLaser == true)
        {
            laserEncontrado = true;
            gParametros.areaEsperada = ganador.area;
        }
        else
        {
            gParametros.umbralGrisMin = gParametros.umbralGrisMin - PASO_BAJADA;
            cout << "umbral reducido" << endl;
        }
    }

    // al final baja un poco mas, como margen
    gParametros.umbralGrisMin = gParametros.umbralGrisMin - PASO_FINAL;

}
*/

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
    candMaxObjetos = 10;        // más manchas que esto = imagen ruidosa, no se arma ningún candidato
    candAreaMin = 4;            // láser de 2x2 px como mínimo (no se escala) [50]
    candAreaMax = 150;          // área [700]

    // Paso 4: color
    colorTamanoCuadrado = 6;    // longitud [10]: medio lado del cuadrado donde se busca el halo
    colorSMin = 20;             // saturación mínima del halo (descarta grises)
    colorSMax = 255;

    // Colores de láser. minPixeles es un área (píxeles contados), ya escalada a 640x480 [30].
    // El rojo es el preferido: los demás necesitan el doble de halo para empatar con un rojo,
    // así que solo ganan si son muy buenos candidatos. Los rangos de verde y azul son de
    // referencia: hay que ajustarlos con la Pi Camera y la exposición fija.
    coloresLaser = {
        // nombre     rango H 1    rango H 2    minPixeles
        {"rojo",      0,  10,      170, 180,    10},
        {"verde",    40,  75,       -1,  -1,    20},   // 520-532 nm
        {"azul",    100, 130,       -1,  -1,    20},   // azul / violeta, 405-450 nm
    };

    // Paso 5: puntaje
    puntajeColor = 10;          // puntos fijos por tener halo de color
    puntajeColorExtra = 30;     // puntos extra según cuánto halo hay
    puntajeTamano = 30;         // puntos por parecerse al área esperada
    puntajeRedondez = 30;       // puntos por ser redondo
    areaEsperada = 40;          // área [120] (la ajusta calibrar())
    areaDifMax = 67;            // área [200]: diferencia con la que se pierden todos los puntos de tamaño
    parejaDistMin = 12;         // longitud [20]: distancia mínima para formar pareja
    parejaDistMax = 40;         // longitud [70]: distancia máxima para formar pareja

    // Paso 6: elección del ganador
    ganadorMinSolitario = 50;   // puntaje mínimo de un solitario
    ganadorMinPareja = 50;      // puntaje mínimo de una pareja
    ganadorBonoPareja = 20;     // bonificación de pareja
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
