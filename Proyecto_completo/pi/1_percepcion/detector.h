// detector.h: detector del puntero láser. Basado en CVproj de James Mare (https://github.com/JMare/CVproj),
// traducido y adaptado a la Pi Camera a 640x480.

// Ideas clave: cada cuadro (procesar):
//   1. Contraste local: cuánto más brilla cada píxel que su entorno. Las lámparas y paredes son
//      grandes y quedan en ~0; el láser es un punto chico y queda completo.
//   2. Manchas: umbral sobre el contraste, se unen los pedazos y se mide cada mancha.
//   3. Puntaje: halo rojo, tamaño y redondez. Dos manchas cercanas forman pareja (punto y reflejo).
//   4. Ganador: el mejor solitario o la mejor pareja, si pasan su puntaje mínimo. Con la puerta
//      del EKF (fijarPuerta) se prefieren los candidatos que caen donde el filtro espera el láser,
//      con un mínimo más bajo.
//   5. Autoajuste: mueve el umbral entre el fondo y el láser y, si la escena se sale de rango,
//      pide otra exposición a la cámara (exposicionPedida). Con autoajuste = 0 el umbral queda en
//      umbralInicial y la cámara en la exposición inicial (los valores medidos a mano).
//
// Los parámetros (gParametros) se leen de un archivo de texto: nombre en una línea, valor entero
// en la siguiente.

#ifndef DETECTOR_H
#define DETECTOR_H

#include <opencv2/core.hpp>
#include <string>
#include <vector>

// ==========================================================================================
// Tipos:
// -------------------------------------------------------------
// Una mancha que podría ser el láser:
struct Candidato
{
    bool esLaser = false;       // ganó en este cuadro
    float x = 0, y = 0;         // centroide (px)
    float area = 0;             // píxeles sobre el umbral
    float areaCirculoMin = 0;   // área del círculo mínimo que la encierra (redondez)
    float nivelRojo = 0;        // píxeles de halo rojo / rojoMinPixeles: >= 1 es "tiene halo"
    float puntaje = 0;
    int idPareja = -1;          // índice del candidato con que forma pareja, o -1
    bool enPuerta = false;      // cae dentro de la puerta del EKF (si hay una activa)
};
// -------------------------------------------------------------
// Exposición de la cámara (rpicam-vid --shutter y --gain):
struct Exposicion
{
    int shutter = 0;            // µs
    double ganancia = 1.0;      // ganancia analógica
    bool denoiseColor = true;   // false: --denoise cdn_off (ver cdnOffGananciaMax)
    const char *motivo = "";    // por qué la pide el autoajuste (para el registro)
};
// ==========================================================================================
// Detector:
// -------------------------------------------------------------
// Clase que hace todo el procesamiento de un cuadro (pasos 1 a 5 de arriba):
class DetectorLaser
{
public:
    // -------------------------------------------------------------
    // Interfaz (la usa main.cpp):
    // Datos de la cámara que maneja quien llama. Sin esto el autoajuste solo mueve el umbral.
    // inicial es la exposición base: con la que se parte y a la que se vuelve sin autoajuste.
    void iniciarCamara(double fps, Exposicion inicial);
    // Puerta del EKF para el próximo cuadro: píxel predicho s, covarianza S (2x2 por filas, con
    // el ruido de la detección) y límite chi^2 de la distancia de Mahalanobis. Vale para un solo
    // cuadro: sin llamarla, el cuadro se procesa sin puerta.
    void fijarPuerta(const double s[2], const double S[4], double chi2);
    // Busca el láser en un cuadro BGR de 640 px de ancho (no se modifica)
    Candidato procesar(const cv::Mat &bgr);
    // true si el autoajuste quiere otra exposición: quien llama reinicia la cámara con e
    bool exposicionPedida(Exposicion &e);

    const std::vector<Candidato> &candidatos() const { return candidatos_; }
    // Candidatos (punto rojo y puntaje), parejas (línea) y ganador (círculo verde) sobre img
    void dibujar(cv::Mat &img) const;

private:
    // -------------------------------------------------------------
    // Funciones de cada paso (detector.cpp, en el mismo orden):
    // Pasos 1 y 2
    void segmentar(const cv::Mat &bgr);
    void buscarCandidatos();
    bool pegadoALampara(const cv::Rect &caja, float x, float y) const;
    // Pasos 3 y 4
    void puntuar(const cv::Mat &bgr);
    void armarParejas();
    void marcarPuerta();
    void elegirGanador();
    int mejorCandidato(bool soloPuerta, float rebaja) const;
    // Paso 5
    void autoajustar();
    void fijarValoresBase();
    void ajustarUmbral(bool siguiendo);
    void ajustarCamara(bool siguiendo);
    void pedirExposicion(double exposicion, const char *motivo);
    int shutterMaximo() const;

    // -------------------------------------------------------------
    // Variables:
    // Imágenes del último cuadro
    cv::Mat brillo_;          // máximo de B, G, R
    cv::Mat contraste_;       // top-hat del brillo: lo chico que brilla más que su entorno
    cv::Mat apertura_;        // brillo - contraste: solo lo grande (paredes, lámparas)
    cv::Mat cercaLampara_;    // 255 cerca de lo claro: no cuenta para medir el fondo del umbral
    cv::Mat mascara_;         // contraste >= umbral (tamaño real de cada mancha)
    cv::Mat unida_;           // mascara_ dilatada (une los pedazos de un mismo punto)

    std::vector<Candidato> candidatos_;
    // Puerta del EKF (solo el cuadro siguiente a fijarPuerta)
    bool hayPuerta_ = false;
    double puertaS_[2] = {0, 0};
    double puertaInv_[4] = {0, 0, 0, 0}; // S^-1
    double puertaChi2_ = 0;
    Candidato ganador_;
    int manchas_ = 0;         // manchas del último cuadro, antes de filtrar

    // Autoajuste: umbral del contraste y promedios móviles (-1 = sin medir todavía). El umbral
    // parte en umbralInicial y, con autoajuste, converge en unos 20 cuadros.
    float umbral_ = -1;
    bool autoajusteActivo_ = false;  // autoajuste del cuadro anterior (para ver si cambió)
    float fondo_ = -1;           // percentil 90 del brillo (para la cámara)
    float fondoContraste_ = -1;  // percentil 99.9 del contraste lejos de lámparas (para el umbral)
    float saturada_ = 0;         // fracción de píxeles saturados
    float picoBrillo_ = -1;      // brillo del láser mientras se sigue
    float picoContraste_ = -1;   // contraste del láser mientras se sigue
    int cuadrosSinLaser_ = 1000000;

    // Cámara
    bool hayCamara_ = false;
    double fps_ = 50;
    Exposicion exposicion_;
    Exposicion exposicionBase_;
    bool cambioPendiente_ = false;
    int cuadrosPidiendoCambio_ = 0;
    int cuadrosDesdeCambio_ = 0;
};
// ==========================================================================================
// Parámetros:
// -------------------------------------------------------------
// Parámetros ajustables, a 640x480. Los valores por defecto son los probados en la Pi
// (2026-12-02, sala con lámparas en el techo).
struct Parametros
{
    // Paso 1: contraste local
    int contrasteVentana = 25;       // lado (px) del entorno: mayor que el láser, menor que una lámpara
    int contrasteFondoMaxPct = 50;   // descarta manchas con algo grande más claro que este % de su pico cerca

    // Paso 2: manchas
    int dilatacionPix = 2;           // la dilatación une pedazos de un mismo punto
    int dilatacionIteraciones = 2;
    int candMaxObjetos = 40;         // con más manchas el cuadro se descarta (ruido)
    int candAreaMin = 4;             // láser de 2x2 px como mínimo
    int candAreaMax = 100;

    // Paso 3: puntaje
    int colorTamanoCuadrado = 6;     // medio lado del cuadrado donde se busca el halo
    int colorSMin = 20;              // saturación mínima del halo (descarta grises)
    int rojoMinPixeles = 10;         // píxeles de halo rojo para "tener color"
    int puntajeColor = 15;           // por tener halo
    int puntajeColorExtra = 30;      // según cuánto halo (todo con 3 veces el mínimo)
    int puntajeTamano = 30;          // por parecerse a areaEsperada
    int puntajeRedondez = 30;        // por ser redondo
    int areaEsperada = 25;
    int areaDifMax = 40;             // con esta diferencia de área no hay puntos de tamaño
    int parejaDistMin = 12;          // distancia (px) entre punto y reflejo
    int parejaDistMax = 40;

    // Paso 4: ganador
    int ganadorMinSolitario = 63;
    int ganadorMinPareja = 65;
    int ganadorBonoPareja = 20;
    int puertaRebajaMin = 10;        // dentro de la puerta del EKF los mínimos bajan en esto
    int puertaRadioMax = 60;         // px: con una puerta más grande (EKF inseguro) no se usa

    // Paso 5: autoajuste. Con 0 se usan los valores base, medidos a mano: umbralInicial y la
    // exposición inicial de la cámara (vivo.shutter, vivo.ganancia). Se puede cambiar en marcha.
    int autoajuste = 1;
    int umbralInicial = 105;         // umbral del contraste con que se parte (y fijo sin autoajuste)
    int autoFondoObjetivo = 50;      // brillo del fondo que se busca mientras no se ve el láser
    int autoFondoMax = 80;           // sobre esto se baja la exposición aunque se siga el láser
    int autoPicoMin = 80;            // láser más tenue: se sube la exposición si el fondo deja
    int autoPicoMax = 240;           // láser más brillante: se baja (saturado pierde el halo)
    int autoMargenUmbral = 25;       // buscando: umbral = fondo del contraste + este margen
    int autoUmbralMin = 30;
    int autoSaturadosMilesimas = 200; // con más píxeles saturados se baja sí o sí (luz de día)
    int autoGananciaMax = 16;
    int autoShutterBase = 10000;     // µs: sin franjas con luz de 50 Hz
    int autoShutterMin = 100;
    int autoShutterMax = 20000;
    int autoCuadrosConfirmar = 25;   // cuadros seguidos fuera de rango antes de cambiar la cámara
    int autoSegundosEntreCambios = 5; // separación mínima entre dos cambios de la cámara (s)
    // Con ganancia hasta esta, el autoajuste pide la cámara sin denoise de color (0: nunca).
    // Recordemos: con la sala iluminada la ganancia baja a 1 y el láser lejano queda en 2x2 px;
    // el denoise de color le borra el halo rojo y sin halo no alcanza el puntaje. Con ganancia
    // alta (escena oscura) se deja: ahí el ruido de color podría inventar halos.
    int cdnOffGananciaMax = 2;

    void leerArchivo(const std::string &ruta);      // los que no aparecen quedan como están
    void escribirArchivo(const std::string &ruta) const;
};
// -------------------------------------------------------------
extern Parametros gParametros;  // la define quien arma el main

#endif
