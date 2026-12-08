// ============================================================
//  Barrido de los encoders AS5600: ruido, resolución efectiva, linealidad y saltos
// ============================================================
//  Se supone que no se pierden pasos: la posición dada por los pasos es la verdad, y cada
//  lectura del encoder se registra junto a ella. Todo sale por USB como CSV (921600 baud) para
//  analizarlo en el PC; capturar.py lo guarda en un archivo y analizar.py lo procesa.
//
//  Corrección del tilt (CORREGIR_TILT): a las cuentas del tilt se les resta error_tilt(raw)
//  (correccion_tilt.h, generado por generar_correccion.py) en la referencia y en los resúmenes P.
//  Las líneas M siguen llevando la lectura cruda, más la corrección aplicada.
//
//  Si el muestreo se traba (un timeout del I2C), mover() no dispara de golpe los pasos atrasados:
//  el motor no sigue la ráfaga y pierde pasos. Retoma el movimiento con una rampa nueva.
//
//  ANTES DE EMPEZAR: dejar la torreta cerca de (0, 0) con los motores apagados. La vuelta del
//  motor en que está cada eje se deduce del cero (CERO_ENC), así que el eje tiene que estar a
//  menos de media vuelta del motor del cero (pan: ±56°, tilt: ±45°).
//
//  Comandos (un carácter por la consola):
//    e  estático: 5 s con los drivers encendidos y 5 s apagados (los dos ejes a la vez)
//    p  barrido grado a grado del pan: lim. inferior -> superior -> inferior; en cada punto,
//       asentamiento y MUESTRAS_PUNTO lecturas a 1 kHz
//    t  lo mismo con el tilt
//    P  barridos continuos del pan, ida y vuelta, a cada velocidad de VEL_CONTINUO
//    T  lo mismo con el tilt
//    m  medir topes: drivers apagados, llevar cada eje a mano hasta sus topes; 'q' termina y da
//       TOPES,<pan_min>,<pan_max>,<tilt_min>,<tilt_max> (rad, según el encoder)
//    i  muestra el estado de los encoders (texto)
//    d  apaga los drivers (la próxima prueba vuelve a tomar la referencia)
//    q  aborta la prueba en curso (los ejes quedan donde estén, con los drivers encendidos)
//
//  Formato (una línea por registro, campos separados por comas):
//    INICIO,<cmd>,<millis>                    empieza una prueba
//    CFG,<eje>,<relacion>,<micropasos>,<pasos_vuelta>,<signo_dir>,<signo_enc>,<cero_enc>,
//        <q_min>,<q_max>,<rad_por_micropaso>
//    CFGP,<paso_grados>,<asentamiento_ms>,<muestras_punto>,<vel_punto>,<acel_punto>,<margen>
//    REF,<q_ini0>,<q_ini1>,<cuentas0>,<cuentas1>    referencia: pasos = 0 en q_ini (rad, del
//        encoder). Ángulo según los pasos: q = q_ini + pasos * rad_por_micropaso
//    B,<tipo>,<eje>,<idx>,<sentido>,<extra>   empieza un bloque: traslado, mov, asentamiento,
//        punto, continuo (extra = velocidad en grados/s), estatico_on, estatico_off, regreso
//    CORR,<eje>,<0|1>,<nodos>                 corrección del encoder activa en ese eje
//    M,<t_us>,<pasos0>,<raw0>,<err0>,<pasos1>,<raw1>,<err1>,<corr1>   una muestra de los dos ejes
//        (cada 1 ms). raw: 0-4095 en crudo (-1 si falló); err: código de I2C (0 = bien);
//        corr1: error_tilt(raw1) restado, en centésimas de cuenta (0 si no se corrige)
//    P,<eje>,<idx>,<sentido>,<pasos>,<n>,<n_ok>,<media>,<desv>,<min>,<max>,<status>,<agc>,<mag>
//        resumen de un punto del barrido; media, min y max en cuentas desenvueltas
//        (4096 * vueltas + raw, menos la corrección) durante el bloque
//    ABORT,<motivo>
//    FIN,<cmd>,<ok|abort>
//    # ...                                    texto para leer
//
//  IMPORTANTE: 0 = PAN, 1 = TILT.
// ============================================================
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "correccion_tilt.h"

// ------------------------------------------------------------
// Configuración de la torreta (= Proyecto_completo/esp32/src/config.h)
// ------------------------------------------------------------
const int PIN_SDA[2] = {21, 33};
const int PIN_SCL[2] = {22, 32};
const int PIN_STEP[2] = {17, 26};
const int PIN_DIR[2] = {16, 25};
const int PIN_EN[2] = {18, 13};
const int PIN_FAULT[2] = {23, 27}; // nFAULT: drenador abierto, activo en bajo

const int SIGNO_DIR[2] = {-1, -1};
const int SIGNO_ENC[2] = {-1, -1};
const int CERO_ENC[2] = {762, 2091};
const int MICROPASOS = 8; // fijo a 1/8 en la PCB
const double RELACION[2] = {3.2, 4.0};
const double PASOS_VUELTA = 200.0;

// rad. Topes mecánicos (Proyecto_completo/config/parametros.ini, 2026-12-04): pan -2.0272 y
// +2.0392, tilt -0.5274 y +0.8800. El pan barre ±2.0272, lo más amplio que es simétrico.
const double Q_MIN[2] = {-2.0272, -0.5274};
const double Q_MAX[2] = {2.0272, 0.8800};

// ------------------------------------------------------------
// Parámetros de las pruebas
// ------------------------------------------------------------
const uint32_t BAUDIOS = 921600;
const uint32_t FREC_I2C = 400000;
const uint32_t PERIODO_MUESTRA_US = 1000;   // 1 kHz, como el lazo final

const double MARGEN = 0.10;                 // rad: el barrido queda a esta distancia de los límites
const double PASO_GRADOS = 1.0;             // grados del eje entre puntos
const uint32_t ASENTAMIENTO_MS = 300;       // espera tras llegar a un punto
const uint32_t MUESTRAS_PUNTO = 200;        // lecturas por punto (a 1 kHz)
const double VEL_PUNTO = 10.0;              // grados/s del eje entre puntos
const double ACEL_PUNTO = 40.0;             // grados/s^2
const double VEL_CONTINUO[] = {5.0, 20.0, 60.0}; // grados/s de los barridos continuos
const double ACEL_CONTINUO = 100.0;
const double VEL_TRASLADO = 20.0;
const uint32_t ESTATICO_MS = 5000;
const bool CORREGIR_TILT = true;            // restar error_tilt(raw) a las cuentas del tilt
const uint32_t ATRASO_MAX_US = 5000;        // atraso de un paso que se considera muestreo trabado

// ------------------------------------------------------------
namespace {
const uint8_t AS5600 = 0x36;
const uint8_t REG_STATUS = 0x0B, REG_RAW = 0x0C, REG_AGC = 0x1A;
TwoWire *bus[2] = {&Wire, &Wire1};
const char *NOMBRE[2] = {"PAN", "TILT"};

double rad_paso[2];        // rad del eje por micropaso
long pasos[2] = {0, 0};    // posición en micropasos desde la referencia (positivo = q crece)
double q_ini[2] = {0, 0};  // ángulo en pasos = 0 (rad, medido por el encoder)
long c_ini[2] = {0, 0};    // cuentas desenvueltas del encoder en pasos = 0
bool drivers_on = false;
bool enc_ok[2] = {false, false}; // el encoder respondió al tomar la referencia

// Desenvolvimiento de las vueltas del motor (en cada muestra)
int raw_prev[2] = {0, 0};
long vueltas[2] = {0, 0};

// Abortar
bool abortado = false;
const char *motivo = "";

// Acumulador del punto en curso
struct {
    bool activo = false;
    int eje = 0;
    uint32_t n = 0, n_ok = 0;
    double s = 0, s2 = 0;
    double mn = 0, mx = 0;
} acum;

uint32_t t_muestra = 0; // próxima muestra (micros)
bool registrar = true;  // muestrear() envía las líneas M (no durante la medición de topes)

// ------------------------------------------------------------
// I2C
uint8_t leer(int i, uint8_t reg, uint8_t *buf, uint8_t n)
{
    bus[i]->beginTransmission(AS5600);
    bus[i]->write(reg);
    const uint8_t err = bus[i]->endTransmission(false);
    if (err) return err;
    if (bus[i]->requestFrom(AS5600, n) != n) return 10;
    for (int k = 0; k < n; ++k) buf[k] = bus[i]->read();
    return 0;
}

uint8_t leer_raw(int i, int &raw)
{
    uint8_t b[2];
    const uint8_t err = leer(i, REG_RAW, b, 2);
    raw = err ? -1 : ((b[0] & 0x0F) << 8) | b[1];
    return err;
}

// Cuentas desenvueltas con una nueva lectura.
long desenvolver(int i, int raw)
{
    const int d = raw - raw_prev[i];
    if (d > 2048) vueltas[i]--;
    else if (d < -2048) vueltas[i]++;
    raw_prev[i] = raw;
    return 4096L * vueltas[i] + raw;
}

// Error del encoder (cuentas) que se resta a la lectura cruda raw del eje i.
double correccion(int i, int raw) { return (i == 1 && CORREGIR_TILT) ? error_tilt(raw) : 0.0; }

double q_de_cuentas(int i, double cuentas)
{
    return SIGNO_ENC[i] * (cuentas - CERO_ENC[i]) * (2.0 * M_PI / 4096.0) / RELACION[i];
}

// ------------------------------------------------------------
// Muestreo y servicio (se llama todo el tiempo mientras se espera o se mueve)
void muestrear()
{
    int raw[2];
    uint8_t err[2];
    double corr[2] = {0.0, 0.0};
    const uint32_t t = micros();
    for (int i = 0; i < 2; ++i) {
        err[i] = leer_raw(i, raw[i]);
        if (!err[i]) {
            corr[i] = correccion(i, raw[i]);
            const double c = desenvolver(i, raw[i]) - corr[i];
            if (acum.activo && acum.eje == i) {
                if (acum.n_ok == 0) acum.mn = acum.mx = c;
                acum.n_ok++;
                acum.s += c;
                acum.s2 += c * c;
                acum.mn = min(acum.mn, c);
                acum.mx = max(acum.mx, c);
            }
        }
        if (acum.activo && acum.eje == i) acum.n++;
    }
    if (registrar)
        Serial.printf("M,%lu,%ld,%d,%u,%ld,%d,%u,%ld\n", (unsigned long)t, pasos[0], raw[0], err[0], pasos[1],
                      raw[1], err[1], lround(corr[1] * 100.0));
}

// Ángulo del eje i (rad) según el encoder, con la última lectura desenvuelta.
double q_encoder(int i) { return q_de_cuentas(i, 4096.0 * vueltas[i] + raw_prev[i] - correccion(i, raw_prev[i])); }

void servicio()
{
    const uint32_t ahora = micros();
    if ((int32_t)(ahora - t_muestra) >= 0) {
        // Si se atrasó más de un período, no se recupera en ráfaga.
        t_muestra = (int32_t)(ahora - t_muestra) > (int32_t)PERIODO_MUESTRA_US ? ahora + PERIODO_MUESTRA_US
                                                                                : t_muestra + PERIODO_MUESTRA_US;
        muestrear();
    }
    while (Serial.available())
        if (Serial.read() == 'q') { abortado = true; motivo = "pedido por la consola"; }
    if (drivers_on)
        for (int i = 0; i < 2; ++i)
            if (digitalRead(PIN_FAULT[i]) == LOW) { abortado = true; motivo = "nFAULT de un DRV8825"; }
}

// Espera ms milisegundos muestreando. false si se abortó.
bool esperar(uint32_t ms)
{
    const uint32_t t0 = millis();
    while (millis() - t0 < ms) {
        servicio();
        if (abortado) return false;
    }
    return true;
}

// Espera n muestras.
bool esperar_muestras(int eje, uint32_t n)
{
    while (acum.n < n) {
        servicio();
        if (abortado) return false;
    }
    (void)eje;
    return true;
}

// ------------------------------------------------------------
// Movimiento: perfil trapezoidal hasta objetivo (pasos), muestreando entre pasos.
bool mover(int i, long objetivo, double vel_grados, double acel_grados)
{
    const long N = labs(objetivo - pasos[i]);
    if (N == 0) return true;
    const int s = objetivo > pasos[i] ? 1 : -1;
    digitalWrite(PIN_DIR[i], s * SIGNO_DIR[i] > 0 ? HIGH : LOW);
    delayMicroseconds(5); // DIR estable antes del primer STEP (DRV8825: 650 ns)

    const double k = (M_PI / 180.0) / rad_paso[i]; // micropasos por grado
    const double vmax = vel_grados * k, a = acel_grados * k;
    uint32_t t_paso = micros();
    long n0 = 0; // paso en que empezó la rampa de aceleración
    for (long n = 0; n < N; ++n) {
        while ((int32_t)(micros() - t_paso) < 0) {
            servicio();
            if (abortado) return false;
        }
        // Muestreo trabado: sin ráfaga de pasos atrasados, se retoma desde aquí con una rampa nueva.
        const int32_t atraso = (int32_t)(micros() - t_paso);
        if (atraso > (int32_t)ATRASO_MAX_US) {
            Serial.printf("# %s: muestreo trabado %ld ms, se retoma con rampa nueva\n", NOMBRE[i],
                          (long)(atraso / 1000));
            n0 = n;
            t_paso = micros();
        }
        const double v = min(vmax, min(sqrt(2.0 * a * (n - n0 + 1)), sqrt(2.0 * a * (N - n))));
        digitalWrite(PIN_STEP[i], HIGH);
        delayMicroseconds(3);
        digitalWrite(PIN_STEP[i], LOW);
        pasos[i] += s;
        t_paso += (uint32_t)(1e6 / v);
    }
    servicio();
    return !abortado;
}

long pasos_de_q(int i, double q) { return lround((q - q_ini[i]) / rad_paso[i]); }
double q_de_pasos(int i) { return q_ini[i] + pasos[i] * rad_paso[i]; }

// ------------------------------------------------------------
// Referencia: con los drivers apagados, lee cada encoder y elige la vuelta del motor más cercana
// al cero. pasos = 0 queda en esa posición.
void imprimir_ref() { Serial.printf("REF,%.6f,%.6f,%ld,%ld\n", q_ini[0], q_ini[1], c_ini[0], c_ini[1]); }

void tomar_referencia()
{
    long *c = c_ini;
    for (int i = 0; i < 2; ++i) {
        c[i] = 0;
        int raw;
        enc_ok[i] = leer_raw(i, raw) == 0;
        if (enc_ok[i]) {
            raw_prev[i] = raw;
            vueltas[i] = lround(-((double)raw - CERO_ENC[i]) / 4096.0);
            c[i] = 4096L * vueltas[i] + raw;
            q_ini[i] = q_de_cuentas(i, c[i] - correccion(i, raw));
        } else {
            q_ini[i] = 0.0;
        }
        pasos[i] = 0;
    }
    imprimir_ref();
    for (int i = 0; i < 2; ++i)
        Serial.printf("# %s: %s, q_ini = %.2f grados\n", NOMBRE[i], enc_ok[i] ? "encoder OK" : "SIN ENCODER",
                      q_ini[i] * 180.0 / M_PI);
}

void encender()
{
    if (drivers_on) return;
    tomar_referencia();
    for (int i = 0; i < 2; ++i) digitalWrite(PIN_EN[i], LOW);
    drivers_on = true;
    delay(100);
}

void apagar()
{
    for (int i = 0; i < 2; ++i) digitalWrite(PIN_EN[i], HIGH);
    drivers_on = false;
}

void imprimir_cfg()
{
    for (int i = 0; i < 2; ++i)
        Serial.printf("CFG,%d,%.4f,%d,%.0f,%d,%d,%d,%.4f,%.4f,%.9f\n", i, RELACION[i], MICROPASOS, PASOS_VUELTA,
                      SIGNO_DIR[i], SIGNO_ENC[i], CERO_ENC[i], Q_MIN[i], Q_MAX[i], rad_paso[i]);
    Serial.printf("CFGP,%.3f,%lu,%lu,%.2f,%.2f,%.3f\n", PASO_GRADOS, (unsigned long)ASENTAMIENTO_MS,
                  (unsigned long)MUESTRAS_PUNTO, VEL_PUNTO, ACEL_PUNTO, MARGEN);
    Serial.printf("CORR,1,%d,%d\n", CORREGIR_TILT ? 1 : 0, ERROR_TILT_NODOS);
}

void bloque(const char *tipo, int eje, int idx, int sentido, double extra)
{
    Serial.printf("B,%s,%d,%d,%d,%.3f\n", tipo, eje, idx, sentido, extra);
}

// Comprueba que el eje tiene encoder y que está dentro de la zona del barrido.
bool preparar_eje(int i)
{
    encender();
    if (!enc_ok[i]) { abortado = true; motivo = "el eje no tiene encoder"; return false; }
    const double q = q_de_pasos(i);
    if (q < Q_MIN[i] + MARGEN || q > Q_MAX[i] - MARGEN) {
        abortado = true;
        motivo = "el eje está fuera de la zona del barrido (¿lejos de (0, 0) al tomar la referencia?)";
        return false;
    }
    return true;
}

// ------------------------------------------------------------
// Pruebas
void prueba_estatica()
{
    encender();
    bloque("estatico_on", -1, 0, 0, 0);
    if (!esperar(ESTATICO_MS)) return;
    apagar();
    delay(50);
    bloque("estatico_off", -1, 0, 0, 0);
    esperar(ESTATICO_MS);
    // Sin corriente el eje puede haberse movido (el tilt con la gravedad): la próxima prueba
    // toma una referencia nueva al encender.
}

void barrido_grados(int i)
{
    if (!preparar_eje(i)) return;
    const double lo = Q_MIN[i] + MARGEN, hi = Q_MAX[i] - MARGEN;
    const double paso = PASO_GRADOS * M_PI / 180.0;
    const int n_pts = (int)floor((hi - lo) / paso) + 1;
    Serial.printf("# barrido %s: %d puntos de %.2f a %.2f grados, ida y vuelta\n", NOMBRE[i], n_pts,
                  lo * 180.0 / M_PI, (lo + (n_pts - 1) * paso) * 180.0 / M_PI);

    bloque("traslado", i, 0, 0, 0);
    if (!mover(i, pasos_de_q(i, lo), VEL_TRASLADO, ACEL_PUNTO)) return;

    for (int sentido : {1, -1}) {
        for (int k = 0; k < n_pts; ++k) {
            const int idx = sentido > 0 ? k : n_pts - 1 - k;
            bloque("mov", i, idx, sentido, 0);
            if (!mover(i, pasos_de_q(i, lo + idx * paso), VEL_PUNTO, ACEL_PUNTO)) return;
            bloque("asentamiento", i, idx, sentido, 0);
            if (!esperar(ASENTAMIENTO_MS)) return;

            bloque("punto", i, idx, sentido, 0);
            acum = {};
            acum.eje = i;
            acum.activo = true;
            const bool ok = esperar_muestras(i, MUESTRAS_PUNTO);
            acum.activo = false;
            if (!ok) return;

            uint8_t st[1] = {0}, g[3] = {0, 0, 0};
            if (leer(i, REG_STATUS, st, 1)) st[0] = 0xFF;
            if (leer(i, REG_AGC, g, 3)) g[0] = g[1] = g[2] = 0xFF;
            const double media = acum.n_ok ? acum.s / acum.n_ok : 0.0;
            const double var = acum.n_ok > 1 ? (acum.s2 - acum.n_ok * media * media) / (acum.n_ok - 1) : 0.0;
            Serial.printf("P,%d,%d,%d,%ld,%lu,%lu,%.3f,%.4f,%.2f,%.2f,%u,%u,%u\n", i, idx, sentido, pasos[i],
                          (unsigned long)acum.n, (unsigned long)acum.n_ok, media, sqrt(max(var, 0.0)), acum.mn,
                          acum.mx, st[0], g[0], ((g[1] & 0x0F) << 8) | g[2]);
        }
    }
    bloque("regreso", i, 0, 0, 0);
    mover(i, 0, VEL_TRASLADO, ACEL_PUNTO);
}

void barrido_continuo(int i)
{
    if (!preparar_eje(i)) return;
    const double lo = Q_MIN[i] + MARGEN, hi = Q_MAX[i] - MARGEN;
    bloque("traslado", i, 0, 0, 0);
    if (!mover(i, pasos_de_q(i, lo), VEL_TRASLADO, ACEL_CONTINUO)) return;
    for (double v : VEL_CONTINUO) {
        bloque("continuo", i, 0, 1, v);
        if (!mover(i, pasos_de_q(i, hi), v, ACEL_CONTINUO)) return;
        if (!esperar(ASENTAMIENTO_MS)) return;
        bloque("continuo", i, 0, -1, v);
        if (!mover(i, pasos_de_q(i, lo), v, ACEL_CONTINUO)) return;
        if (!esperar(ASENTAMIENTO_MS)) return;
    }
    bloque("regreso", i, 0, 0, 0);
    mover(i, 0, VEL_TRASLADO, ACEL_CONTINUO);
}

void info()
{
    for (int i = 0; i < 2; ++i) {
        uint8_t a[5], g[3];
        const uint8_t e1 = leer(i, REG_STATUS, a, 5), e2 = e1 ? e1 : leer(i, REG_AGC, g, 3);
        if (e1 || e2) {
            Serial.printf("# %s: sin respuesta (err %u)\n", NOMBRE[i], e1 ? e1 : e2);
            continue;
        }
        const int raw = ((a[1] & 0x0F) << 8) | a[2];
        Serial.printf("# %s: raw=%d MD=%d ML=%d MH=%d AGC=%u MAG=%u | pasos=%ld q(pasos)=%.2f grados%s\n", NOMBRE[i],
                      raw, !!(a[0] & 0x20), !!(a[0] & 0x10), !!(a[0] & 0x08), g[0], ((g[1] & 0x0F) << 8) | g[2],
                      pasos[i], q_de_pasos(i) * 180.0 / M_PI, drivers_on ? "" : " (drivers apagados)");
    }
}

// Medición de topes: drivers apagados, se lleva cada eje a mano hasta sus dos topes y se registran
// el mínimo y el máximo del ángulo según el encoder (las vueltas del motor se siguen a 1 kHz). Hay
// que empezar en (0, 0): la vuelta del motor se deduce del cero. Termina con 'q'.
void medir_topes()
{
    apagar();
    tomar_referencia();
    registrar = false;
    double qmin[2], qmax[2];
    for (int i = 0; i < 2; ++i) qmin[i] = qmax[i] = q_encoder(i);
    Serial.println("# llevar cada eje a mano hasta sus dos topes; q para terminar");
    uint32_t t_imp = millis();
    while (!abortado) {
        servicio();
        for (int i = 0; i < 2; ++i) {
            const double q = q_encoder(i);
            qmin[i] = min(qmin[i], q);
            qmax[i] = max(qmax[i], q);
        }
        if (millis() - t_imp >= 250) {
            t_imp = millis();
            Serial.printf("# PAN %7.2f [%7.2f, %7.2f] | TILT %7.2f [%7.2f, %7.2f] grados\n", q_encoder(0) * 180 / M_PI,
                          qmin[0] * 180 / M_PI, qmax[0] * 180 / M_PI, q_encoder(1) * 180 / M_PI,
                          qmin[1] * 180 / M_PI, qmax[1] * 180 / M_PI);
        }
    }
    abortado = false; // 'q' es el final normal
    registrar = true;
    Serial.printf("TOPES,%.4f,%.4f,%.4f,%.4f\n", qmin[0], qmax[0], qmin[1], qmax[1]);
    Serial.printf("# pan_min = %.4f, pan_max = %.4f, tilt_min = %.4f, tilt_max = %.4f (rad)\n", qmin[0], qmax[0],
                  qmin[1], qmax[1]);
}

void ayuda()
{
    Serial.println("# comandos: e estatico | p/t barrido grado a grado pan/tilt | P/T continuo pan/tilt | "
                   "m medir topes a mano | i info | d apagar drivers | q abortar/terminar");
    Serial.println("LISTO");
}

void ejecutar(char c)
{
    abortado = false;
    motivo = "";
    Serial.printf("INICIO,%c,%lu\n", c, (unsigned long)millis());
    imprimir_cfg();
    if (drivers_on) imprimir_ref(); // si no, la toma encender()
    t_muestra = micros();
    switch (c) {
        case 'e': prueba_estatica(); break;
        case 'p': barrido_grados(0); break;
        case 't': barrido_grados(1); break;
        case 'P': barrido_continuo(0); break;
        case 'T': barrido_continuo(1); break;
        case 'm': medir_topes(); break;
    }
    if (abortado) Serial.printf("ABORT,%s\n", motivo);
    Serial.printf("FIN,%c,%s\n", c, abortado ? "abort" : "ok");
}

} // namespace

void setup()
{
    Serial.setTxBufferSize(16384); // el registro no frena el muestreo
    Serial.begin(BAUDIOS);
    for (int i = 0; i < 2; ++i) {
        pinMode(PIN_EN[i], OUTPUT);
        digitalWrite(PIN_EN[i], HIGH); // drivers apagados hasta la primera prueba
        pinMode(PIN_STEP[i], OUTPUT);
        digitalWrite(PIN_STEP[i], LOW);
        pinMode(PIN_DIR[i], OUTPUT);
        digitalWrite(PIN_DIR[i], LOW);
        pinMode(PIN_FAULT[i], INPUT_PULLUP);
        rad_paso[i] = 2.0 * M_PI / (PASOS_VUELTA * MICROPASOS * RELACION[i]);
        bus[i]->begin(PIN_SDA[i], PIN_SCL[i], FREC_I2C);
        bus[i]->setTimeOut(5);
    }
    delay(300);
    Serial.println("# Barrido de encoders AS5600");
    imprimir_cfg();
    info();
    ayuda();
}

void loop()
{
    if (!Serial.available()) return;
    const char c = Serial.read();
    switch (c) {
        case 'e': case 'p': case 't': case 'P': case 'T': case 'm': ejecutar(c); ayuda(); break;
        case 'i': info(); break;
        case 'd': apagar(); Serial.println("# drivers apagados"); break;
        case 'h': case '?': ayuda(); break;
        default: break; // \r, \n y otros
    }
}
