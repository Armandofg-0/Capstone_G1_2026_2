// ============================================================
//  Lectura de los encoders AS5600 (un bus I2C por eje)
// ============================================================
//  Los drivers quedan apagados: los ejes se giran a mano.
//  Al arrancar escanea cada bus (el AS5600 responde en 0x36). Luego, cada 200 ms y por eje:
//    raw (0-4095), estado del imán (MD detectado, ML débil, MH fuerte), AGC,
//    vueltas del motor, ángulo del eje en grados y errores de I2C.
//  'r' pone en cero las vueltas y los contadores.
// ============================================================
#include <Arduino.h>
#include <Wire.h>

// Pines por eje (0 = pan, 1 = tilt)
const int PIN_SDA[2] = {21, 33};
const int PIN_SCL[2] = {22, 32};
const int PIN_EN[2]  = {18, 13};   // EN de los DRV8825: en alto, motores libres

// Igual que Proyecto_completo/esp32/src/config.h
const int    SIGNO_ENC[2] = {-1, -1};
const int    CERO_ENC[2]  = {2198, 3609};
const double RELACION[2]  = {4.0, 3.2};

const uint8_t AS5600 = 0x36;
const uint8_t REG_STATUS = 0x0B;   // STATUS, RAW ANGLE (2 bytes): se leen juntos
const uint8_t REG_AGC    = 0x1A;
const uint8_t BIT_MH = 0x08, BIT_ML = 0x10, BIT_MD = 0x20;

const char *NOMBRE[2] = {"PAN", "TILT"};
TwoWire *bus[2] = {&Wire, &Wire1};

struct Eje {
  bool presente = false;
  uint8_t status = 0, agc = 0;
  int raw = 0, vueltas = 0;
  uint32_t lecturas = 0, errores = 0;
} eje[2];

// Lee n bytes desde reg. Devuelve true si salió bien.
bool leer(int i, uint8_t reg, uint8_t *buf, uint8_t n)
{
  bus[i]->beginTransmission(AS5600);
  bus[i]->write(reg);
  if (bus[i]->endTransmission(false) != 0) return false;
  if (bus[i]->requestFrom(AS5600, n) != n) return false;
  for (int k = 0; k < n; ++k) buf[k] = bus[i]->read();
  return true;
}

void escanear(int i)
{
  Serial.printf("[%s] bus I2C (SDA=%d, SCL=%d): ", NOMBRE[i], PIN_SDA[i], PIN_SCL[i]);
  int n = 0;
  for (uint8_t dir = 1; dir < 127; ++dir) {
    bus[i]->beginTransmission(dir);
    if (bus[i]->endTransmission() == 0) {
      Serial.printf("0x%02X%s ", dir, dir == AS5600 ? " (AS5600)" : "");
      ++n;
    }
  }
  Serial.println(n ? "" : "ningun dispositivo responde (cables, alimentacion o pull-ups)");
}

void leer_eje(int i)
{
  Eje &e = eje[i];
  uint8_t a[3], g[1];
  e.lecturas++;
  if (!leer(i, REG_STATUS, a, 3) || !leer(i, REG_AGC, g, 1)) { e.errores++; return; }

  const int raw = ((a[1] & 0x0F) << 8) | a[2];
  if (!e.presente) {
    // Primera lectura: la vuelta del motor más cercana al cero
    e.presente = true;
    e.vueltas = (int)lround(-(raw - CERO_ENC[i]) / 4096.0);
  } else {
    // Salto de más de media vuelta: pasó por el cero del sensor
    const int delta = raw - e.raw;
    if (delta > 2048) e.vueltas--;
    else if (delta < -2048) e.vueltas++;
  }
  e.raw = raw;
  e.status = a[0];
  e.agc = g[0];
}

void imprimir()
{
  for (int i = 0; i < 2; ++i) {
    const Eje &e = eje[i];
    if (!e.presente) { Serial.printf("%-4s: sin lecturas | ", NOMBRE[i]); continue; }
    const double cuentas = 4096.0 * e.vueltas + e.raw - CERO_ENC[i];
    const double grados = SIGNO_ENC[i] * cuentas * 360.0 / 4096.0 / RELACION[i];
    Serial.printf("%-4s: raw=%4d MD=%d ML=%d MH=%d AGC=%3u vueltas=%2d eje=%7.2f deg err=%lu/%lu | ",
                  NOMBRE[i], e.raw, !!(e.status & BIT_MD), !!(e.status & BIT_ML), !!(e.status & BIT_MH),
                  e.agc, e.vueltas, grados, (unsigned long)e.errores, (unsigned long)e.lecturas);
  }
  Serial.println();
}

void setup()
{
  Serial.begin(115200);
  delay(500);
  for (int i = 0; i < 2; ++i) {
    pinMode(PIN_EN[i], OUTPUT);
    digitalWrite(PIN_EN[i], HIGH);
    bus[i]->begin(PIN_SDA[i], PIN_SCL[i], 400000);
    bus[i]->setTimeOut(10);   // ms
  }
  Serial.println("\n===== Lectura AS5600 ('r' reinicia vueltas y contadores) =====");
  for (int i = 0; i < 2; ++i) escanear(i);
}

void loop()
{
  static uint32_t t_lectura = 0, t_impresion = 0;
  const uint32_t ahora = millis();

  if (Serial.available() && Serial.read() == 'r') {
    for (Eje &e : eje) e = Eje();
    Serial.println("# vueltas y contadores reiniciados");
  }
  // Se lee cada 5 ms para no perder vueltas al girar rápido a mano
  if (ahora - t_lectura >= 5) {
    t_lectura = ahora;
    leer_eje(0);
    leer_eje(1);
  }
  if (ahora - t_impresion >= 200) {
    t_impresion = ahora;
    imprimir();
  }
}
