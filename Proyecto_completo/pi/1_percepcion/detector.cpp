// detector.cpp: detector del puntero láser.

// Ideas clave: el resumen de los pasos 1 a 5 está en detector.h. Este archivo sigue ese orden:
// interfaz (procesar llama a cada paso), pasos 1 y 2, pasos 3 y 4, paso 5 y lectura de parámetros.
#include "detector.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <utility>

using namespace cv;
using std::max;
using std::min;

namespace {
// ==========================================================================================
// Constantes:
// -------------------------------------------------------------
const int BRILLO_SATURADO = 250;   // desde aquí un píxel cuenta como saturado
const float NIVEL_ROJO_EXTRA = 3;  // con 3 veces el halo mínimo se llevan todos los puntos extra
// -------------------------------------------------------------
// Autoajuste de la cámara:
const double FACTOR_MAX_PASO = 4;  // un cambio nunca multiplica ni divide la exposición por más
const double BANDA_CAMARA = 1.5;   // zona muerta: cambios menores no reinician la cámara
// ==========================================================================================
// Funciones auxiliares:
// -------------------------------------------------------------
// Percentil p (0 a 1) de un histograma de 256 niveles, contando solo los niveles 0..hasta-1
float percentil(const Mat &hist, int hasta, double p)
{
    double total = 0;
    for (int i = 0; i < hasta; i++) total += hist.at<float>(i);
    if (total <= 0) return 0;
    double acumulado = 0;
    for (int i = 0; i < hasta; i++) {
        acumulado += hist.at<float>(i);
        if (acumulado >= p * total) return (float)i;
    }
    return (float)(hasta - 1);
}
// -------------------------------------------------------------
// Histograma de 256 niveles de img (solo donde la máscara no es 0, si se da)
Mat histograma(const Mat &img, const Mat &mascara = Mat())
{
    const int niveles = 256;
    const float rango[] = {0, 256};
    const float *rangos[] = {rango};
    Mat hist;
    calcHist(&img, 1, 0, mascara, hist, 1, &niveles, rangos);
    return hist;
}
// -------------------------------------------------------------
// Máximo de img en un cuadrado de lado 2*r+1 centrado en (x, y), recortado a la imagen
double maximoCerca(const Mat &img, float x, float y, int r)
{
    Rect zona = Rect((int)x - r, (int)y - r, 2 * r + 1, 2 * r + 1) & Rect(0, 0, img.cols, img.rows);
    double maximo = 0;
    if (zona.area() > 0) minMaxLoc(img(zona), nullptr, &maximo);
    return maximo;
}
// -------------------------------------------------------------
// Lado (impar) del entorno del contraste local
int ladoVentana()
{
    return max(3, gParametros.contrasteVentana | 1);
}

} // namespace

// ==========================================================================================
// Interfaz:
// -------------------------------------------------------------
// Guarda los datos de la cámara (fps y exposición inicial) para el autoajuste
void DetectorLaser::iniciarCamara(double fps, Exposicion inicial)
{
    hayCamara_ = true;
    fps_ = fps;
    exposicion_ = inicial;
    exposicionBase_ = inicial;
}
// -------------------------------------------------------------
// Guarda la puerta del EKF (centro e inversa de S) para el próximo cuadro, si no es demasiado grande
void DetectorLaser::fijarPuerta(const double s[2], const double S[4], double chi2)
{
    hayPuerta_ = false;
    const double det = S[0] * S[3] - S[1] * S[2];
    if (!(det > 0) || !(S[0] > 0) || !std::isfinite(s[0]) || !std::isfinite(s[1])) return;
    // Radio mayor de la elipse: raíz de chi2 por el autovalor mayor de S
    const double media = (S[0] + S[3]) / 2, dif = (S[0] - S[3]) / 2;
    const double lambdaMax = media + std::sqrt(dif * dif + S[1] * S[2]);
    if (std::sqrt(chi2 * lambdaMax) > gParametros.puertaRadioMax) return;
    puertaS_[0] = s[0];
    puertaS_[1] = s[1];
    puertaInv_[0] = S[3] / det;
    puertaInv_[1] = -S[1] / det;
    puertaInv_[2] = -S[2] / det;
    puertaInv_[3] = S[0] / det;
    puertaChi2_ = chi2;
    hayPuerta_ = true;
}
// -------------------------------------------------------------
// Un cuadro completo: llama a los pasos 1 a 5 en orden y devuelve el ganador
Candidato DetectorLaser::procesar(const Mat &bgr)
{
    candidatos_.clear();
    ganador_ = Candidato();
    if (umbral_ < 0) umbral_ = (float)gParametros.umbralInicial;

    segmentar(bgr);
    buscarCandidatos();
    puntuar(bgr);
    armarParejas();
    marcarPuerta();
    elegirGanador();
    hayPuerta_ = false; // la puerta vale un cuadro
    if (gParametros.autoajuste) {
        if (!autoajusteActivo_) fondo_ = -1; // recién activado: se vuelve a medir la escena
        autoajustar();
    } else {
        fijarValoresBase();
    }
    autoajusteActivo_ = gParametros.autoajuste != 0;
    return ganador_;
}
// -------------------------------------------------------------
// Entrega el cambio de exposición pendiente, si hay uno
bool DetectorLaser::exposicionPedida(Exposicion &e)
{
    if (!cambioPendiente_) return false;
    cambioPendiente_ = false;
    e = exposicion_;
    return true;
}
// -------------------------------------------------------------
// Dibuja candidatos, parejas y ganador sobre img (para el dashboard)
void DetectorLaser::dibujar(Mat &img) const
{
    for (const Candidato &c : candidatos_) {
        circle(img, Point(c.x, c.y), 2, Scalar(0, 0, 255), 3);
        putText(img, format("%.1f", c.puntaje), Point(c.x + 7, c.y + 7), FONT_HERSHEY_PLAIN, 1, Scalar(0, 0, 250));
        if (c.idPareja >= 0) {
            const Candidato &p = candidatos_[c.idPareja];
            line(img, Point(c.x, c.y), Point(p.x, p.y), Scalar(0, 0, 255), 1, LINE_AA);
        }
    }
    if (ganador_.esLaser) circle(img, Point(ganador_.x, ganador_.y), 5, Scalar(0, 255, 0), 3);
    // El dashboard ya dibuja la elipse de la puerta del EKF: aquí no se repite.
}

// ==========================================================================================
// Pasos 1 y 2 (contraste local y manchas):
// -------------------------------------------------------------
// Paso 1: brillo, contraste local (top-hat), entorno de lámparas y máscara sobre el umbral
void DetectorLaser::segmentar(const Mat &bgr)
{
    std::vector<Mat> canales;
    split(bgr, canales);
    brillo_ = max(max(canales[0], canales[1]), canales[2]);

    // Top-hat = brillo - apertura. La apertura borra lo más chico que la ventana (el láser) y deja
    // lo grande (paredes, lámparas): el top-hat queda con lo chico que destaca sobre su entorno.
    const Mat ventana = getStructuringElement(MORPH_RECT, Size(ladoVentana(), ladoVentana()));
    morphologyEx(brillo_, contraste_, MORPH_TOPHAT, ventana);
    subtract(brillo_, contraste_, apertura_);

    // Entorno de lo claro (también lámparas lejanas, más chicas que la ventana): sus bordes tienen
    // contraste alto y no deben fijar el umbral (medido en autoajustar)
    threshold(brillo_, cercaLampara_, gParametros.autoFondoMax, 255, THRESH_BINARY);
    dilate(cercaLampara_, cercaLampara_, ventana);

    threshold(contraste_, mascara_, cvRound(umbral_), 255, THRESH_BINARY);
    unida_ = mascara_.clone();
    if (gParametros.dilatacionPix > 0) {
        const Mat k = getStructuringElement(MORPH_RECT, Size(gParametros.dilatacionPix, gParametros.dilatacionPix));
        for (int i = 0; i < gParametros.dilatacionIteraciones; i++) dilate(unida_, unida_, k);
    }
}
// -------------------------------------------------------------
// Una ficha por mancha de unida_, medida sobre mascara_ (sin la dilatación)
void DetectorLaser::buscarCandidatos()
{
    Mat etiquetas, stats, centroides;
    manchas_ = connectedComponentsWithStats(unida_, etiquetas, stats, centroides, 8, CV_32S) - 1;
    if (manchas_ <= 0 || manchas_ >= gParametros.candMaxObjetos) return; // nada, o demasiado ruido

    for (int k = 1; k <= manchas_; k++) { // la etiqueta 0 es el fondo
        const Rect caja(stats.at<int>(k, CC_STAT_LEFT), stats.at<int>(k, CC_STAT_TOP),
                        stats.at<int>(k, CC_STAT_WIDTH), stats.at<int>(k, CC_STAT_HEIGHT));
        const Mat mancha = (etiquetas(caja) == k) & mascara_(caja);
        const Moments m = moments(mancha, true);
        if (m.m00 < gParametros.candAreaMin || m.m00 >= gParametros.candAreaMax) continue;

        Candidato c;
        c.x = caja.x + (float)(m.m10 / m.m00);
        c.y = caja.y + (float)(m.m01 / m.m00);
        if (pegadoALampara(caja, c.x, c.y)) continue;

        std::vector<Point> puntos;
        findNonZero(mancha, puntos);
        Point2f centro;
        float radio;
        minEnclosingCircle(puntos, centro, radio);
        radio += 0.5f; // el círculo pasa por los centros de los píxeles: medio píxel más
        c.area = (float)m.m00;
        c.areaCirculoMin = (float)CV_PI * radio * radio;
        candidatos_.push_back(c);
    }
}
// -------------------------------------------------------------
// Esquinas y bordes de lámparas: cerca tienen algo grande casi tan claro como la mancha. Cerca del
// láser lo grande es la pared, mucho más oscura que el punto.
bool DetectorLaser::pegadoALampara(const Rect &caja, float x, float y) const
{
    if (gParametros.contrasteFondoMaxPct <= 0) return false;
    double pico;
    minMaxLoc(brillo_(caja), nullptr, &pico);
    const double fondoCerca = maximoCerca(apertura_, x, y, ladoVentana());
    return fondoCerca * 100 > pico * gParametros.contrasteFondoMaxPct;
}

// ==========================================================================================
// Pasos 3 y 4 (puntaje y ganador):
// -------------------------------------------------------------
// Paso 3: puntaje de cada candidato por halo rojo, tamaño y redondez
void DetectorLaser::puntuar(const Mat &bgr)
{
    const Parametros &p = gParametros;
    const int t = p.colorTamanoCuadrado;

    for (Candidato &c : candidatos_) {
        // Halo rojo: píxeles con tono rojo (0-10 o 170-180) y algo de saturación alrededor del punto
        const bool cabe = c.x > t && c.x < bgr.cols - t && c.y > t && c.y < bgr.rows - t;
        if (cabe) {
            Mat hsv, rojo1, rojo2;
            cvtColor(bgr(Rect(c.x - t, c.y - t, 2 * t, 2 * t)), hsv, COLOR_BGR2HSV);
            inRange(hsv, Scalar(0, p.colorSMin, 0), Scalar(10, 255, 255), rojo1);
            inRange(hsv, Scalar(170, p.colorSMin, 0), Scalar(180, 255, 255), rojo2);
            c.nivelRojo = countNonZero(rojo1 | rojo2) / (float)p.rojoMinPixeles;
        }
        if (c.nivelRojo > 1)
            c.puntaje += p.puntajeColor + p.puntajeColorExtra * min(c.nivelRojo / NIVEL_ROJO_EXTRA, 1.0f);

        // Tamaño: todos los puntos con el área esperada, ninguno con areaDifMax de diferencia
        const float difArea = std::fabs(c.area - p.areaEsperada);
        c.puntaje += p.puntajeTamano * (1 - min(difArea / p.areaDifMax, 1.0f));

        // Redondez: área de la mancha / área de su círculo mínimo
        c.puntaje += p.puntajeRedondez * min(c.area / c.areaCirculoMin, 1.0f);
    }
}
// -------------------------------------------------------------
// Dos candidatos a distancia de punto y reflejo forman pareja
void DetectorLaser::armarParejas()
{
    for (int i = 0; i < (int)candidatos_.size(); i++) {
        if (candidatos_[i].idPareja != -1) continue;
        for (int n = 0; n < (int)candidatos_.size(); n++) {
            if (n == i) continue;
            const float d = std::hypot(candidatos_[i].x - candidatos_[n].x, candidatos_[i].y - candidatos_[n].y);
            if (d > gParametros.parejaDistMin && d < gParametros.parejaDistMax) {
                candidatos_[i].idPareja = n;
                candidatos_[n].idPareja = i;
            }
        }
    }
}
// -------------------------------------------------------------
// Marca los candidatos cuya distancia de Mahalanobis a la predicción del EKF cabe en la puerta
void DetectorLaser::marcarPuerta()
{
    if (!hayPuerta_) return;
    for (Candidato &c : candidatos_) {
        const double dx = c.x - puertaS_[0], dy = c.y - puertaS_[1];
        const double d2 = dx * (puertaInv_[0] * dx + puertaInv_[1] * dy) + dy * (puertaInv_[2] * dx + puertaInv_[3] * dy);
        c.enPuerta = d2 <= puertaChi2_;
    }
}
// -------------------------------------------------------------
// Con puerta, primero se busca dentro de ella con los mínimos rebajados: el EKF dice que el láser
// está ahí, así que alcanza con menos evidencia (por ejemplo, un punto corrido por el movimiento)
// y los distractores de fuera no compiten. Si dentro no hay nada, la regla normal en toda la
// imagen: el EKF decide qué hacer con una detección fuera de su puerta (la rechaza o, tras varios
// cuadros sin el blanco, se reinicia desde ella).
void DetectorLaser::elegirGanador()
{
    int elegido = hayPuerta_ ? mejorCandidato(true, (float)gParametros.puertaRebajaMin) : -1;
    if (elegido < 0) elegido = mejorCandidato(false, 0);
    if (elegido < 0) return;
    candidatos_[elegido].esLaser = true;
    ganador_ = candidatos_[elegido];
}
// -------------------------------------------------------------
// El mejor solitario contra la mejor pareja (de la pareja gana su miembro con más puntaje: el punto,
// no su reflejo). En empate gana la pareja. soloPuerta: solo candidatos dentro de la puerta (de
// una pareja cuenta el miembro que sería el ganador). rebaja: cuánto bajan los mínimos.
int DetectorLaser::mejorCandidato(bool soloPuerta, float rebaja) const
{
    int mejorSolitario = -1, mejorPareja = -1;
    float puntajeSolitario = 0, puntajePareja = 0;

    for (int i = 0; i < (int)candidatos_.size(); i++) {
        const Candidato &c = candidatos_[i];
        if (c.idPareja == -1) {
            if (soloPuerta && !c.enPuerta) continue;
            if (c.puntaje > gParametros.ganadorMinSolitario - rebaja && c.puntaje > puntajeSolitario) {
                mejorSolitario = i;
                puntajeSolitario = c.puntaje;
            }
        } else {
            const Candidato &companero = candidatos_[c.idPareja];
            const int miembro = (c.puntaje >= companero.puntaje) ? i : c.idPareja;
            if (soloPuerta && !candidatos_[miembro].enPuerta) continue;
            const float puntaje = (c.puntaje + companero.puntaje) / 2 + gParametros.ganadorBonoPareja;
            if (puntaje > gParametros.ganadorMinPareja - rebaja && puntaje > puntajePareja) {
                mejorPareja = miembro;
                puntajePareja = puntaje;
            }
        }
    }

    if (mejorSolitario >= 0 && (mejorPareja < 0 || puntajeSolitario > puntajePareja)) return mejorSolitario;
    return mejorPareja;
}

// ==========================================================================================
// Paso 5: autoajuste:
//   Umbral (cada cuadro): buscando, justo sobre el fondo del contraste; siguiendo, a mitad de camino
//   entre el fondo y el láser.
//   Cámara (solo si la escena se sale de rango): buscando, lleva el fondo a autoFondoObjetivo;
//   siguiendo, corrige si el láser se satura o queda tenue, o si el fondo sube de autoFondoMax.
//   rpicam-vid no acepta cambios en marcha y reiniciarlo cuesta cuadros: se pide un cambio solo
//   tras autoCuadrosConfirmar cuadros fuera de rango y no más de uno cada autoSegundosEntreCambios.
// -------------------------------------------------------------
// Paso 5: mide la escena, actualiza los promedios y ajusta umbral y cámara
void DetectorLaser::autoajustar()
{
    // Medida de la escena. Las lámparas no mueven el percentil 90 del brillo (cubren menos del 10 %)
    // y el fondo del contraste se mide lejos de ellas.
    const Mat hist = histograma(brillo_);
    double saturados = 0;
    for (int i = BRILLO_SATURADO; i < 256; i++) saturados += hist.at<float>(i);
    const float saturada = (float)(saturados / brillo_.total());
    const float fondo = percentil(hist, BRILLO_SATURADO, 0.90);

    Mat lejos = (cercaLampara_ == 0);
    if (countNonZero(lejos) < (int)(lejos.total() / 10)) lejos = Mat(); // casi todo es lámpara: todo
    const float fondoContraste = percentil(histograma(contraste_, lejos), 256, 0.999);

    // Promedios móviles: suavizan el ruido. Sin medida previa (al partir o tras cambiar la cámara)
    // parten de la medida actual.
    if (fondo_ < 0) {
        fondo_ = fondo;
        fondoContraste_ = fondoContraste;
        saturada_ = saturada;
    } else {
        fondo_ += 0.1f * (fondo - fondo_);
        fondoContraste_ += 0.1f * (fondoContraste - fondoContraste_);
        saturada_ += 0.1f * (saturada - saturada_);
    }

    // Siguiendo el láser: se tolera perderlo medio segundo
    if (ganador_.esLaser) {
        cuadrosSinLaser_ = 0;
        const float brillo = (float)maximoCerca(brillo_, ganador_.x, ganador_.y, 4);
        const float contraste = (float)maximoCerca(contraste_, ganador_.x, ganador_.y, 4);
        picoBrillo_ = (picoBrillo_ < 0) ? brillo : picoBrillo_ + 0.3f * (brillo - picoBrillo_);
        picoContraste_ = (picoContraste_ < 0) ? contraste : picoContraste_ + 0.3f * (contraste - picoContraste_);
    } else if (cuadrosSinLaser_ < 1000000) {
        cuadrosSinLaser_++;
    }
    const bool siguiendo = cuadrosSinLaser_ < max(1, (int)(fps_ / 2));
    if (!siguiendo) picoBrillo_ = picoContraste_ = -1;

    ajustarUmbral(siguiendo);
    if (hayCamara_ && !cambioPendiente_) ajustarCamara(siguiendo);
}
// -------------------------------------------------------------
// Mueve el umbral de a poco hacia el objetivo (buscando o siguiendo el láser)
void DetectorLaser::ajustarUmbral(bool siguiendo)
{
    float objetivo = (siguiendo && picoContraste_ > 0) ? (fondoContraste_ + picoContraste_) / 2
                                                       : fondoContraste_ + gParametros.autoMargenUmbral;
    objetivo = min(max(objetivo, (float)gParametros.autoUmbralMin), (float)(BRILLO_SATURADO - 1));

    umbral_ += 0.2f * (objetivo - umbral_); // de a poco: sin saltos por ruido

    // Demasiadas manchas descartan el cuadro entero: se sube rápido
    if (manchas_ >= gParametros.candMaxObjetos) umbral_ = min(umbral_ + 10, (float)(BRILLO_SATURADO - 1));
}
// -------------------------------------------------------------
// Decide si la escena se salió de rango y, tras confirmarlo, pide otra exposición
void DetectorLaser::ajustarCamara(bool siguiendo)
{
    const Parametros &p = gParametros;
    cuadrosDesdeCambio_++;
    const double fondo = max(1.0f, fondo_);
    double factor = 1;        // por cuánto multiplicar la exposición (el brillo responde casi lineal)
    const char *motivo = "";

    if (!siguiendo) {
        factor = p.autoFondoObjetivo / fondo;
        motivo = factor > 1 ? "buscando, escena oscura" : "buscando, escena clara";
    } else if (picoBrillo_ >= p.autoPicoMax) {
        factor = 0.8 * p.autoPicoMax / picoBrillo_;
        motivo = "laser saturado";
    } else if (fondo > p.autoFondoMax) {
        factor = p.autoFondoObjetivo / fondo;
        motivo = "fondo muy claro";
    } else if (picoBrillo_ > 0 && picoBrillo_ < p.autoPicoMin && fondo < p.autoFondoObjetivo) {
        factor = min(p.autoFondoObjetivo / fondo, 0.8 * p.autoPicoMax / picoBrillo_);
        motivo = "laser tenue";
    }

    // Mucha luz: sobre el límite se baja sí o sí; sobre la mitad no se sube (evita oscilar)
    const double limiteSat = p.autoSaturadosMilesimas / 1000.0;
    if (saturada_ > limiteSat) {
        factor = min(factor, 0.5);
        motivo = "mucha luz (saturados)";
    } else if (saturada_ > limiteSat / 2) {
        factor = min(factor, 1.0);
    }
    factor = min(max(factor, 1 / FACTOR_MAX_PASO), FACTOR_MAX_PASO);

    // Lo que la cámara puede dar: de shutter mínimo con ganancia 1 a shutter máximo con ganancia máxima
    const double actual = exposicion_.shutter * exposicion_.ganancia;
    const double nueva = min(max(actual * factor, (double)p.autoShutterMin), (double)shutterMaximo() * p.autoGananciaMax);
    factor = nueva / actual;

    if (factor > BANDA_CAMARA || factor < 1 / BANDA_CAMARA) cuadrosPidiendoCambio_++;
    else cuadrosPidiendoCambio_ = 0;
    if (cuadrosPidiendoCambio_ >= p.autoCuadrosConfirmar && cuadrosDesdeCambio_ >= fps_ * p.autoSegundosEntreCambios)
        pedirExposicion(nueva, motivo);
}
// -------------------------------------------------------------
// Reparte la exposición (shutter x ganancia): se prefiere el shutter base y la ganancia hace el
// resto; el shutter se acorta solo si ni con ganancia 1 alcanza y se alarga solo con la ganancia al
// máximo (en múltiplos del base, sin franjas).
void DetectorLaser::pedirExposicion(double exposicion, const char *motivo)
{
    const Parametros &p = gParametros;
    int shutter = p.autoShutterBase;
    double ganancia = exposicion / shutter;
    if (ganancia < 1) {
        ganancia = 1;
        shutter = max(p.autoShutterMin, (int)exposicion);
    } else if (ganancia > p.autoGananciaMax) {
        ganancia = p.autoGananciaMax;
        shutter = min(shutterMaximo(), (int)(exposicion / ganancia));
        if (shutter >= 2 * p.autoShutterBase) shutter = shutter / p.autoShutterBase * p.autoShutterBase;
    }
    ganancia = std::round(ganancia * 10) / 10; // rpicam-vid con un decimal
    if (shutter == exposicion_.shutter && std::fabs(ganancia - exposicion_.ganancia) < 0.05) return;

    // El brillo cambia en esta proporción: umbral y láser se escalan para no perder el punto
    // mientras se vuelve a medir el fondo
    const double escala = (shutter * ganancia) / (exposicion_.shutter * exposicion_.ganancia);
    if (umbral_ > 0) umbral_ = min((float)(umbral_ * escala), (float)(BRILLO_SATURADO - 1));
    if (picoBrillo_ > 0) picoBrillo_ = (float)min(picoBrillo_ * escala, 255.0);
    if (picoContraste_ > 0) picoContraste_ = (float)min(picoContraste_ * escala, 255.0);
    fondo_ = -1;

    exposicion_ = {shutter, ganancia, ganancia > p.cdnOffGananciaMax, motivo};
    cambioPendiente_ = true;
    cuadrosPidiendoCambio_ = 0;
    cuadrosDesdeCambio_ = 0;
}
// -------------------------------------------------------------
// Sin autoajuste: umbral fijo y, si el autoajuste había movido la cámara, se vuelve a la base
void DetectorLaser::fijarValoresBase()
{
    umbral_ = (float)gParametros.umbralInicial;
    picoBrillo_ = picoContraste_ = -1;
    cuadrosSinLaser_ = 1000000;
    cuadrosPidiendoCambio_ = 0;
    if (hayCamara_ && !cambioPendiente_ &&
        (exposicion_.shutter != exposicionBase_.shutter ||
         std::fabs(exposicion_.ganancia - exposicionBase_.ganancia) >= 0.05)) {
        exposicion_ = exposicionBase_;
        exposicion_.motivo = "autoajuste desactivado: exposicion base";
        cambioPendiente_ = true;
        cuadrosDesdeCambio_ = 0;
    }
}
// -------------------------------------------------------------
// Shutter más largo que cabe en un cuadro (con 5 % de margen) y en autoShutterMax
int DetectorLaser::shutterMaximo() const
{
    return min(gParametros.autoShutterMax, (int)(0.95e6 / max(1.0, fps_)));
}

// ==========================================================================================
// Parámetros (archivo de texto con el nombre en una línea y el valor entero en la siguiente):
// -------------------------------------------------------------
// Tabla nombre -> campo de todos los parámetros (la usan leer y escribir)
static std::vector<std::pair<const char *, int *>> tabla(Parametros &p)
{
    return {
        {"contrasteVentana", &p.contrasteVentana},
        {"contrasteFondoMaxPct", &p.contrasteFondoMaxPct},
        {"dilatacionPix", &p.dilatacionPix},
        {"dilatacionIteraciones", &p.dilatacionIteraciones},
        {"candMaxObjetos", &p.candMaxObjetos},
        {"candAreaMin", &p.candAreaMin},
        {"candAreaMax", &p.candAreaMax},
        {"colorTamanoCuadrado", &p.colorTamanoCuadrado},
        {"colorSMin", &p.colorSMin},
        {"rojoMinPixeles", &p.rojoMinPixeles},
        {"puntajeColor", &p.puntajeColor},
        {"puntajeColorExtra", &p.puntajeColorExtra},
        {"puntajeTamano", &p.puntajeTamano},
        {"puntajeRedondez", &p.puntajeRedondez},
        {"areaEsperada", &p.areaEsperada},
        {"areaDifMax", &p.areaDifMax},
        {"parejaDistMin", &p.parejaDistMin},
        {"parejaDistMax", &p.parejaDistMax},
        {"ganadorMinSolitario", &p.ganadorMinSolitario},
        {"ganadorMinPareja", &p.ganadorMinPareja},
        {"ganadorBonoPareja", &p.ganadorBonoPareja},
        {"puertaRebajaMin", &p.puertaRebajaMin},
        {"puertaRadioMax", &p.puertaRadioMax},
        {"autoajuste", &p.autoajuste},
        {"umbralInicial", &p.umbralInicial},
        {"autoFondoObjetivo", &p.autoFondoObjetivo},
        {"autoFondoMax", &p.autoFondoMax},
        {"autoPicoMin", &p.autoPicoMin},
        {"autoPicoMax", &p.autoPicoMax},
        {"autoMargenUmbral", &p.autoMargenUmbral},
        {"autoUmbralMin", &p.autoUmbralMin},
        {"autoSaturadosMilesimas", &p.autoSaturadosMilesimas},
        {"autoGananciaMax", &p.autoGananciaMax},
        {"autoShutterBase", &p.autoShutterBase},
        {"autoShutterMin", &p.autoShutterMin},
        {"autoShutterMax", &p.autoShutterMax},
        {"autoCuadrosConfirmar", &p.autoCuadrosConfirmar},
        {"autoSegundosEntreCambios", &p.autoSegundosEntreCambios},
        {"cdnOffGananciaMax", &p.cdnOffGananciaMax},
    };
}
// -------------------------------------------------------------
// Lee el archivo; los parámetros que no aparecen quedan como están
void Parametros::leerArchivo(const std::string &ruta)
{
    std::ifstream archivo(ruta);
    std::string nombre, valor;
    while (std::getline(archivo, nombre) && std::getline(archivo, valor)) {
        if (!nombre.empty() && nombre.back() == '\r') nombre.pop_back(); // archivos de Windows
        for (auto &[clave, destino] : tabla(*this)) {
            if (nombre != clave) continue;
            try { *destino = std::stoi(valor); } catch (...) {} // un valor que no es número se ignora
        }
    }
}
// -------------------------------------------------------------
// Escribe todos los parámetros con su valor actual
void Parametros::escribirArchivo(const std::string &ruta) const
{
    std::ofstream archivo(ruta);
    for (auto &[clave, valor] : tabla(const_cast<Parametros &>(*this)))
        archivo << clave << "\n" << *valor << "\n";
}
