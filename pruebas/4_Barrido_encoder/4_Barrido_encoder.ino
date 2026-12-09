// ============================================================
//  Barrido de un encoder contra los pasos del motor
// ============================================================
//  Mueve un eje en lazo abierto de -AMPLITUD a +AMPLITUD y de vuelta, deteniéndose cada PASO_DEG.
//  En cada punto compara el ángulo que dicen los pasos dados con el que lee el encoder.
//  Supone que el motor no pierde pasos: la diferencia es el error del encoder (o pasos perdidos
//  si crece sin volver).
//  Todo es relativo a donde está el eje al empezar: dejarlo cerca del centro de su recorrido.
//
//  Comandos: 'p' barre el pan, 't' barre el tilt, 'q' aborta.
// ============================================================
#include <Arduino.h>
#include <Wire.h>

// Pines por eje (0 = pan, 1 = tilt)
const int PIN_SDA[2]   = {21, 33};
const int PIN_SCL[2]   = {22, 32};
const int PIN_STEP[2]  = {17, 26};
const int PIN_DIR[2]   = {16, 25};
const int PIN_EN[2]    = {18, 13};
const int PIN_FAULT[2] = {23, 27};   // nFAULT: activo en bajo

// Igual que Proyecto_completo/esp32/src/config.h
const int    SIGNO_DIR[2] = {-1, -1};
const int    SIGNO_ENC[2] = {-1, -1};
const double RELACION[2]  = {4.0, 3.2};
const int    MICROPASOS   = 8;

// Barrido
const double AMPLITUD[2] = {60.0, 30.0};   // grados del eje a cada lado del inicio (pan, tilt)
const double PASO_DEG    = 2.0;            // grados entre puntos
const int    PERIODO_US  = 1500;           // entre micropasos al moverse
const int    ESPERA_MS   = 200;            // asentamiento en cada punto
const int    MUESTRAS    = 50;             // lecturas promediadas en cada punto

const char *NOMBRE[2] = {"PAN", "TILT"};
TwoWire *bus[2] = {&Wire, &Wire1};

long pasos_dados = 0;   // micropasos desde el inicio del barrido (+ = sentido positivo del eje)
int raw_previo = 0, vueltas = 0, raw_inicio = 0;
bool abortado = false;

double k_pasos(int i) { return 200.0 * MICROPASOS * RELACION[i] / 360.0; }   // micropasos por grado

bool leer_raw(int i, int &raw)
{
  bus[i]->beginTransmission(0x36);
  bus[i]->write(0x0C);   // RAW ANGLE
  if (bus[i]->endTransmission(false) != 0) return false;
  if (bus[i]->requestFrom((uint8_t)0x36, (uint8_t)2) != 2) return false;
  raw = ((bus[i]->read() & 0x0F) << 8) | bus[i]->read();
  return true;
}

// Ángulo del eje (grados) respecto del inicio del barrido, siguiendo las vueltas del motor.
bool grados_encoder(int i, double &grados)
{
  int raw;
  if (!leer_raw(i, raw)) return false;
  const int delta = raw - raw_previo;
  if (delta > 2048) vueltas--;
  else if (delta < -2048) vueltas++;
  raw_previo = raw;
  const double cuentas = 4096.0 * vueltas + raw - raw_inicio;
  grados = SIGNO_ENC[i] * cuentas * 360.0 / 4096.0 / RELACION[i];
  return true;
}

void revisar_abortar(int i)
{
  if (Serial.available() && Serial.read() == 'q') abortado = true;
  if (digitalRead(PIN_FAULT[i]) == LOW) {
    Serial.println("# nFAULT en bajo: sobrecorriente o sobretemperatura");
    abortado = true;
  }
}

// Mueve el eje hasta 'grados' (según los pasos), a velocidad constante.
void ir_a(int i, double grados)
{
  const long objetivo = lround(grados * k_pasos(i));
  while (pasos_dados != objetivo && !abortado) {
    const int sentido = objetivo > pasos_dados ? 1 : -1;
    digitalWrite(PIN_DIR[i], sentido * SIGNO_DIR[i] > 0 ? HIGH : LOW);
    delayMicroseconds(5);
    digitalWrite(PIN_STEP[i], HIGH);
    delayMicroseconds(5);
    digitalWrite(PIN_STEP[i], LOW);
    delayMicroseconds(PERIODO_US - 10);
    pasos_dados += sentido;
    double g;
    if (pasos_dados % 32 == 0) grados_encoder(i, g);   // sigue las vueltas mientras se mueve
    if (pasos_dados % 256 == 0) revisar_abortar(i);
  }
}

// Mide un punto: imprime pasos, encoder, error y ruido. Devuelve el error (grados).
double medir(int i)
{
  delay(ESPERA_MS);
  double suma = 0, suma2 = 0;
  int n = 0;
  for (int k = 0; k < MUESTRAS; ++k) {
    double g;
    if (grados_encoder(i, g)) { suma += g; suma2 += g * g; ++n; }
    delay(1);
  }
  const double ref = pasos_dados / k_pasos(i);
  if (n == 0) { Serial.printf("%8.2f,sin lectura\n", ref); return 0; }
  const double media = suma / n;
  const double ruido = sqrt(max(0.0, suma2 / n - media * media));
  Serial.printf("%8.2f,%8.3f,%7.3f,%6.3f\n", ref, media, media - ref, ruido);
  return media - ref;
}

void barrer(int i)
{
  if (!leer_raw(i, raw_inicio)) {
    Serial.printf("# %s: el encoder no responde\n", NOMBRE[i]);
    return;
  }
  raw_previo = raw_inicio;
  vueltas = 0;
  pasos_dados = 0;
  abortado = false;

  Serial.printf("\n# Barrido %s: +-%.0f grados cada %.1f\n", NOMBRE[i], AMPLITUD[i], PASO_DEG);
  Serial.println("pasos_deg,encoder_deg,error_deg,ruido_deg");
  digitalWrite(PIN_EN[i], LOW);
  delay(10);

  double error_max = -1e9, error_min = 1e9, error_ini = 0, error_fin = 0;
  const int n = (int)(AMPLITUD[i] / PASO_DEG);
  ir_a(i, -n * PASO_DEG);
  // Ida y vuelta: -A -> +A -> -A
  for (int k = -n; k <= 3 * n && !abortado; ++k) {
    const int pos = k <= n ? k : 2 * n - k;
    ir_a(i, pos * PASO_DEG);
    if (abortado) break;
    const double e = medir(i);
    if (k == -n) error_ini = e;
    error_max = max(error_max, e);
    error_min = min(error_min, e);
    error_fin = e;
  }
  ir_a(i, 0);   // vuelve al inicio (se salta si se abortó)
  if (abortado) { Serial.println("# abortado"); return; }

  Serial.printf("# %s: error entre %.3f y %.3f grados (%.3f de punta a punta)\n",
                NOMBRE[i], error_min, error_max, error_max - error_min);
  Serial.printf("# %s: en -%.0f grados el error cambio %.3f entre la ida y la vuelta "
                "(saltos de ~1 grado: pasos perdidos)\n", NOMBRE[i], AMPLITUD[i], error_fin - error_ini);
}

void setup()
{
  Serial.begin(115200);
  delay(500);
  for (int i = 0; i < 2; ++i) {
    pinMode(PIN_EN[i], OUTPUT);
    digitalWrite(PIN_EN[i], HIGH);   // apagado hasta barrer
    pinMode(PIN_STEP[i], OUTPUT);
    pinMode(PIN_DIR[i], OUTPUT);
    pinMode(PIN_FAULT[i], INPUT_PULLUP);
    bus[i]->begin(PIN_SDA[i], PIN_SCL[i], 400000);
    bus[i]->setTimeOut(10);
  }
  Serial.println("\n===== Barrido de encoder: 'p' pan, 't' tilt, 'q' aborta =====");
}

void loop()
{
  if (!Serial.available()) return;
  const char c = Serial.read();
  if (c == 'p') barrer(0);
  else if (c == 't') barrer(1);
}
