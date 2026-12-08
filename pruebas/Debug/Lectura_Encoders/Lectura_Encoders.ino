// ============================================================
//  Diagnóstico de los encoders AS5600 (un bus I2C por eje)
// ============================================================
//  Solo prueba la comunicación y muestra lo que entrega cada sensor. Los drivers quedan
//  deshabilitados (EN en alto): los ejes se pueden girar a mano.
//
//  Al arrancar, por cada eje:
//    - escaneo del bus I2C (qué direcciones responden; el AS5600 es 0x36)
//    - registros de configuración: ZMCO, ZPOS, MPOS, MANG y CONF
//
//  Luego, cada PERIODO_IMPRESION_MS, por cada eje:
//    - RAW (0-4095) y ANGLE (con ZPOS/MPOS aplicados)
//    - STATUS: MD (imán detectado), ML (imán muy débil/lejos), MH (imán muy fuerte/cerca)
//    - AGC (ganancia automática, 0-255 a 5 V / 0-128 a 3,3 V: lo ideal es cerca de la mitad)
//      y MAGNITUDE (intensidad del campo)
//    - vueltas del motor y ángulo del eje en grados (con CERO_ENC, SIGNO_ENC y RELACION)
//    - errores I2C: el último y el total, y la duración de la última lectura
//
//  Por la consola: 'r' reinicia los contadores de errores y las vueltas; 's' repite el escaneo
//  y la lectura de la configuración.
// ============================================================
#include <Arduino.h>
#include <Wire.h>

// ------------------------------------------------------------
// Configuración
// ------------------------------------------------------------
// Pines por eje (0 = pan, 1 = tilt), cada uno con su bus I2C
const int PIN_SDA[2] = {21, 33};
const int PIN_SCL[2] = {22, 32};
// EN de cada DRV8825 (M1 = pan, M2 = tilt): se deja en alto para que los motores giren libres a mano.
const int PIN_EN[2] = {18, 13};

// Conversión a ángulo del eje: sentido, cero (lectura cruda con la torreta en (0, 0)) y relación
// de transmisión. Mismos valores que Proyecto_completo/esp32/src/config.h.
const int SIGNO_ENC[2] = {-1, -1};
const int CERO_ENC[2] = {2454, 2844};
const double RELACION[2] = {3.2, 4.0};

const int FREC_I2C = 400000;           // Hz (probar 100000 si hay errores con cables largos)
const uint32_t PERIODO_LECTURA_MS = 5; // cada cuánto se lee (para no perder vueltas al girar a mano)
const uint32_t PERIODO_IMPRESION_MS = 200;

namespace {
const char *NOMBRE[2] = {"PAN", "TILT"};
TwoWire *bus[2] = {&Wire, &Wire1};

// AS5600: dirección y registros
const uint8_t AS5600 = 0x36;
const uint8_t REG_ZMCO = 0x00, REG_ZPOS = 0x01, REG_MPOS = 0x03, REG_MANG = 0x05, REG_CONF = 0x07;
const uint8_t REG_STATUS = 0x0B; // 0x0B STATUS, 0x0C-0D RAW ANGLE, 0x0E-0F ANGLE (se leen juntos)
const uint8_t REG_AGC = 0x1A;    // 0x1A AGC, 0x1B-1C MAGNITUDE (se leen juntos)
const uint8_t BIT_MH = 0x08, BIT_ML = 0x10, BIT_MD = 0x20;

// Estado de cada eje
struct Eje {
    bool presente = false;    // respondió alguna vez
    uint8_t status = 0, agc = 0;
    uint16_t raw = 0, angle = 0, magnitud = 0;
    int raw_previo = 0, vueltas = 0;
    uint8_t ultimo_error = 0; // 0 = la última lectura salió bien
    uint32_t lecturas = 0, errores = 0;
    uint32_t dur_us = 0;      // duración de la última lectura completa
} eje[2];

// Códigos de endTransmission() de Arduino + uno propio (10)
const char *texto_error(uint8_t e)
{
    switch (e) {
        case 0:  return "sin error";
        case 1:  return "datos demasiado largos";
        case 2:  return "NACK en la direccion (no responde: cables, alimentacion o pull-ups)";
        case 3:  return "NACK en los datos";
        case 4:  return "error del bus";
        case 5:  return "timeout (bus colgado)";
        case 10: return "no entrego todos los bytes pedidos";
        default: return "error no catalogado";
    }
}

// Lee n bytes desde el registro reg. Devuelve 0 si salió bien, o el código de error.
uint8_t leer(int i, uint8_t reg, uint8_t *buf, uint8_t n)
{
    bus[i]->beginTransmission(AS5600);
    bus[i]->write(reg);
    const uint8_t err = bus[i]->endTransmission(false); // restart, sin soltar el bus
    if (err != 0) return err;
    if (bus[i]->requestFrom(AS5600, n) != n) return 10;
    for (int k = 0; k < n; ++k) buf[k] = bus[i]->read();
    return 0;
}

uint16_t u12(const uint8_t *b) { return ((uint16_t)(b[0] & 0x0F) << 8) | b[1]; }

// Escanea el bus del eje i e imprime las direcciones que responden.
void escanear(int i)
{
    Serial.printf("[%s] bus I2C (SDA=%d, SCL=%d, %d Hz): ", NOMBRE[i], PIN_SDA[i], PIN_SCL[i], FREC_I2C);
    int n = 0;
    for (uint8_t dir = 1; dir < 127; ++dir) {
        bus[i]->beginTransmission(dir);
        if (bus[i]->endTransmission() == 0) {
            Serial.printf("0x%02X%s ", dir, dir == AS5600 ? " (AS5600)" : "");
            ++n;
        }
    }
    Serial.println(n ? "" : "ningun dispositivo responde");
}

// Lee e imprime los registros de configuración del eje i.
void leer_configuracion(int i)
{
    uint8_t b[9];
    const uint8_t err = leer(i, REG_ZMCO, b, 9); // 0x00 a 0x08
    if (err) {
        Serial.printf("[%s] configuracion: no se pudo leer -> %s\n", NOMBRE[i], texto_error(err));
        return;
    }
    const uint16_t conf = ((uint16_t)(b[7] & 0x3F) << 8) | b[8];
    Serial.printf("[%s] ZMCO=%u (veces grabado), ZPOS=%u, MPOS=%u, MANG=%u, CONF=0x%04X\n", NOMBRE[i],
                  b[0] & 0x03, u12(&b[1]), u12(&b[3]), u12(&b[5]), conf);
    Serial.printf("[%s] CONF: PM=%u HYST=%u OUTS=%u PWMF=%u SF=%u FTH=%u WD=%u\n", NOMBRE[i],
                  conf & 0x3, (conf >> 2) & 0x3, (conf >> 4) & 0x3, (conf >> 6) & 0x3, (conf >> 8) & 0x3,
                  (conf >> 10) & 0x7, (conf >> 13) & 0x1);
}

void diagnostico_inicial()
{
    for (int i = 0; i < 2; ++i) {
        escanear(i);
        leer_configuracion(i);
    }
}

// Una lectura completa del eje i: STATUS, RAW, ANGLE, AGC y MAGNITUDE.
void leer_eje(int i)
{
    Eje &e = eje[i];
    uint8_t a[5], g[3];
    const uint32_t t0 = micros();
    uint8_t err = leer(i, REG_STATUS, a, 5);
    if (!err) err = leer(i, REG_AGC, g, 3);
    e.dur_us = micros() - t0;
    e.lecturas++;

    if (err) {
        if (err != e.ultimo_error)
            Serial.printf("# [%s] FALLO la lectura -> %s\n", NOMBRE[i], texto_error(err));
        e.ultimo_error = err;
        e.errores++;
        return;
    }
    if (e.ultimo_error)
        Serial.printf("# [%s] comunicacion RECUPERADA (errores acumulados: %lu)\n", NOMBRE[i], (unsigned long)e.errores);
    e.ultimo_error = 0;

    e.status = a[0];
    e.raw = u12(&a[1]);
    e.angle = u12(&a[3]);
    e.agc = g[0];
    e.magnitud = u12(&g[1]);

    if (!e.presente) {
        // Primera lectura: la vuelta del motor más cercana al cero.
        e.presente = true;
        e.vueltas = (int)lround(-((double)e.raw - CERO_ENC[i]) / 4096.0);
    } else {
        // Si salta más de media vuelta, pasó por el cero.
        const int delta = (int)e.raw - e.raw_previo;
        if (delta > 2048) e.vueltas--;
        else if (delta < -2048) e.vueltas++;
    }
    e.raw_previo = e.raw;
}

void imprimir()
{
    for (int i = 0; i < 2; ++i) {
        const Eje &e = eje[i];
        if (!e.presente) {
            Serial.printf("%-4s: sin lecturas validas (%s) | ", NOMBRE[i], texto_error(e.ultimo_error));
            continue;
        }
        const double cuentas = 4096.0 * e.vueltas + e.raw - CERO_ENC[i];
        const double grados_eje = SIGNO_ENC[i] * cuentas * 360.0 / 4096.0 / RELACION[i];
        Serial.printf("%-4s: raw=%4u angle=%4u (%6.2f deg motor) | MD=%d ML=%d MH=%d AGC=%3u MAG=%4u | "
                      "vueltas=%d eje=%7.2f deg | err=%lu/%lu %s%lu us | ",
                      NOMBRE[i], e.raw, e.angle, e.raw * 360.0 / 4096.0,
                      !!(e.status & BIT_MD), !!(e.status & BIT_ML), !!(e.status & BIT_MH), e.agc, e.magnitud,
                      e.vueltas, grados_eje, (unsigned long)e.errores, (unsigned long)e.lecturas,
                      e.ultimo_error ? "(ultima FALLO) " : "", (unsigned long)e.dur_us);
    }
    Serial.println();
    // Avisos del imán (los bits del STATUS)
    for (int i = 0; i < 2; ++i) {
        const Eje &e = eje[i];
        if (!e.presente || e.ultimo_error) continue;
        if (!(e.status & BIT_MD)) Serial.printf("   !! %s: no detecta el iman (MD=0)\n", NOMBRE[i]);
        else if (e.status & BIT_ML) Serial.printf("   !! %s: iman muy debil o lejos (ML=1)\n", NOMBRE[i]);
        else if (e.status & BIT_MH) Serial.printf("   !! %s: iman muy fuerte o cerca (MH=1)\n", NOMBRE[i]);
    }
}

} // namespace

void setup()
{
    Serial.begin(115200);
    delay(500);

    // Drivers apagados: los motores quedan libres para girarlos a mano.
    for (int i = 0; i < 2; ++i) {
        pinMode(PIN_EN[i], OUTPUT);
        digitalWrite(PIN_EN[i], HIGH);
    }

    for (int i = 0; i < 2; ++i) {
        if (!bus[i]->begin(PIN_SDA[i], PIN_SCL[i], FREC_I2C))
            Serial.printf("[%s] no se pudo iniciar el bus I2C\n", NOMBRE[i]);
        bus[i]->setTimeOut(10); // ms
    }

    Serial.println("\n===== Diagnostico AS5600 ('r' reinicia contadores, 's' repite el escaneo) =====");
    diagnostico_inicial();
}

void loop()
{
    static uint32_t t_lectura = 0, t_impresion = 0;
    const uint32_t ahora = millis();

    if (Serial.available()) {
        const char c = Serial.read();
        if (c == 'r') {
            for (Eje &e : eje) e = Eje();
            Serial.println("# contadores y vueltas reiniciados");
        } else if (c == 's') {
            diagnostico_inicial();
        }
    }

    if (ahora - t_lectura >= PERIODO_LECTURA_MS) {
        t_lectura = ahora;
        leer_eje(0);
        leer_eje(1);
    }
    if (ahora - t_impresion >= PERIODO_IMPRESION_MS) {
        t_impresion = ahora;
        imprimir();
    }
}
