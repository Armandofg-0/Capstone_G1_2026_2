// ============================================================
//  Lazo cerrado con los encoders: círculo y escalones
// ============================================================
//  Mismo lazo interno que el firmware (Proyecto_completo/esp32/src/main.cpp), sin la Raspberry:
//  cada 1 ms se integra la velocidad pedida (con límites de velocidad, aceleración y recorrido)
//  y el objetivo de pasos se corrige con un PI sobre e = q_cmd - q_enc.
//  La referencia la genera el propio sketch:
//    'c'  círculo alrededor de donde está (espiral de 0 a RADIO en T_RAMPA)
//    'p'  escalones del pan: +AMP, 0, -AMP, 0 (T_ESCALON cada uno)
//    't'  escalones del tilt
//    'x'  quieto donde está
//  Al terminar cada prueba imprime, por eje, el error máximo y RMS de e = q_cmd - q_enc.
//  La salida (grados) está en el formato del Serial Plotter del IDE de Arduino.
//
//  Seguridad: apaga los motores si un eje sale de su recorrido, si un encoder falla
//  FALLOS_MAX lecturas seguidas o si un DRV8825 activa nFAULT.
//  ANTES DE ENCENDER: dejar la torreta cerca de (0, 0); la vuelta del motor se deduce de CERO_ENC.
// ============================================================
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// Pines por eje (0 = pan, 1 = tilt)
const int PIN_SDA[2]   = {21, 33};
const int PIN_SCL[2]   = {22, 32};
const int PIN_STEP[2]  = {17, 26};
const int PIN_DIR[2]   = {16, 25};
const int PIN_EN[2]    = {18, 13};
const int PIN_FAULT[2] = {23, 27};

// Igual que Proyecto_completo/esp32/src/config.h y parametros.h
const int    SIGNO_DIR[2] = {-1, -1};
const int    SIGNO_ENC[2] = {-1, -1};
const int    CERO_ENC[2]  = {2198, 3609};
const double RELACION[2]  = {4.0, 3.2};
const int    MICROPASOS   = 8;
const double Q_MIN[2] = {-1.5892, -0.7887};   // rad
const double Q_MAX[2] = {1.5727, 0.9044};
const double MARGEN   = 0.05;

// Lazo (cambiar KP y KI acá para probar otras ganancias)
const double DT        = 0.001;
const double QD_MAX    = 2.0;    // rad/s
const double A_LIM     = 120.0;  // rad/s^2
const double A_FRENADO = 10.0;   // frenado ante los límites de recorrido
const double TAU       = 0.05;   // pasa bajos del error (s)
const double KP        = 0.1;
const double KI        = 5.0;
const double K_REF     = 20.0;   // 1/s: qd pedida = qd de la referencia + K_REF * (q_ref - q_cmd)

// Pruebas
const double RADIO[2]  = {0.2, 0.2};  // rad (pan, tilt)
const double PERIODO   = 4.0;         // s por vuelta del círculo
const double T_RAMPA   = 3.0;         // s
const double AMP       = 0.3;         // rad, escalones
const double T_ESCALON = 1.5;         // s

const int FALLOS_MAX = 50;

enum Modo { QUIETO, CIRCULO, ESCALON_PAN, ESCALON_TILT };
const char *NOMBRE_MODO[] = {"quieto", "circulo", "escalones pan", "escalones tilt"};

TwoWire *bus[2] = {&Wire, &Wire1};

// Compartidas entre la ISR, la tarea del lazo y loop()
volatile long objetivo[2] = {0, 0};
volatile long posicion[2] = {0, 0};
volatile bool habilitado = true;
volatile Modo modo_pedido = QUIETO;
const char *volatile motivo_apagado = nullptr;

// Estado del lazo (solo la tarea)
int raw_previo[2], vueltas[2] = {0, 0}, fallos[2] = {0, 0};
double microstep[2], q_cmd[2], qd_cmd[2], e_lento[2], integral[2] = {0, 0};

// Lo que lee loop(), protegido con el candado
portMUX_TYPE candado = portMUX_INITIALIZER_UNLOCKED;
struct { double q_ref[2], q_enc[2], e[2]; } muestra;
struct { Modo modo; double e_max[2], e_rms[2]; bool listo; } resumen;

// Ángulo del eje i (rad). Si la lectura falla, repite la última.
double angulo(int i)
{
  bus[i]->beginTransmission(0x36);
  bus[i]->write(0x0C);   // RAW ANGLE
  if (bus[i]->endTransmission(false) == 0 && bus[i]->requestFrom((uint8_t)0x36, (uint8_t)2) == 2) {
    const int raw = ((bus[i]->read() & 0x0F) << 8) | bus[i]->read();
    const int delta = raw - raw_previo[i];
    if (delta > 2048) vueltas[i]--;
    else if (delta < -2048) vueltas[i]++;
    raw_previo[i] = raw;
    fallos[i] = 0;
  } else {
    fallos[i]++;
  }
  const double cuentas = 4096.0 * vueltas[i] + raw_previo[i] - CERO_ENC[i];
  return SIGNO_ENC[i] * cuentas * (2.0 * M_PI / 4096.0) / RELACION[i];
}

// ISR cada 50 us: un micropaso usa dos llamadas (subida y bajada de STEP).
// Al cambiar de sentido, primero cambia DIR y espera una llamada.
void IRAM_ATTR pulso()
{
  static bool step_alto[2] = {false, false};
  if (!habilitado) return;
  for (int i = 0; i < 2; ++i) {
    if (step_alto[i]) { digitalWrite(PIN_STEP[i], LOW); step_alto[i] = false; continue; }
    const long error = objetivo[i] - posicion[i];
    if (error == 0) continue;
    const int sentido = error > 0 ? 1 : -1;
    const int nivel_dir = sentido * SIGNO_DIR[i] > 0 ? HIGH : LOW;
    if (digitalRead(PIN_DIR[i]) != nivel_dir) { digitalWrite(PIN_DIR[i], nivel_dir); continue; }
    digitalWrite(PIN_STEP[i], HIGH);
    step_alto[i] = true;
    posicion[i] += sentido;
  }
}

void apagar(const char *motivo)
{
  if (habilitado) motivo_apagado = motivo;
  habilitado = false;
  digitalWrite(PIN_EN[0], HIGH);
  digitalWrite(PIN_EN[1], HIGH);
}

// Referencia de la prueba en el instante t (s desde que empezó): desplazamiento dq respecto del
// centro y su velocidad qd. Devuelve false cuando la prueba terminó.
bool referencia(Modo modo, double t, double dq[2], double qd[2])
{
  dq[0] = dq[1] = qd[0] = qd[1] = 0;
  if (modo == CIRCULO) {
    const double w = 2.0 * M_PI / PERIODO;
    const double s = t < T_RAMPA ? t / T_RAMPA : 1.0;   // fracción del radio
    const double ds = t < T_RAMPA ? 1.0 / T_RAMPA : 0.0;
    const double c = cos(w * t), sn = sin(w * t);
    dq[0] = s * RADIO[0] * c;
    dq[1] = s * RADIO[1] * sn;
    qd[0] = RADIO[0] * (ds * c - s * w * sn);
    qd[1] = RADIO[1] * (ds * sn + s * w * c);
  } else if (modo == ESCALON_PAN || modo == ESCALON_TILT) {
    const int tramo = (int)(t / T_ESCALON);   // +AMP, 0, -AMP, 0
    if (tramo >= 4) return false;
    const double nivel[4] = {AMP, 0.0, -AMP, 0.0};
    dq[modo == ESCALON_PAN ? 0 : 1] = nivel[tramo];
  }
  return true;
}

// Un ciclo del lazo para el eje i (igual que ciclo_eje() del firmware).
void ciclo_eje(int i, double qd_ref, double q_enc)
{
  const double qd = qd_cmd[i];
  qd_ref = constrain(qd_ref, -QD_MAX, QD_MAX);
  double qd_nueva = qd + constrain(qd_ref - qd, -A_LIM * DT, A_LIM * DT);

  // Frena si ya no alcanza a detenerse antes del límite menos el margen
  const double hasta_max = Q_MAX[i] - MARGEN - max(q_enc, q_cmd[i]);
  const double hasta_min = min(q_enc, q_cmd[i]) - (Q_MIN[i] + MARGEN);
  const double dqd_frenado = A_FRENADO * DT;
  const double dist_frenado = qd_nueva * qd_nueva / (2.0 * A_FRENADO);
  if (qd_nueva > 0.0 && qd_nueva * DT + dist_frenado >= hasta_max) {
    qd_nueva = qd > dqd_frenado ? qd - dqd_frenado : 0.0;
    if (qd_nueva * DT > hasta_max) qd_nueva = hasta_max > 0.0 ? hasta_max / DT : 0.0;
  } else if (qd_nueva < 0.0 && -qd_nueva * DT + dist_frenado >= hasta_min) {
    qd_nueva = qd < -dqd_frenado ? qd + dqd_frenado : 0.0;
    if (-qd_nueva * DT > hasta_min) qd_nueva = hasta_min > 0.0 ? -hasta_min / DT : 0.0;
  }

  // Trayectoria comandada y objetivo con la corrección PI
  const double e_med = q_cmd[i] - q_enc;
  q_cmd[i] += 0.5 * (qd + qd_nueva) * DT;
  qd_cmd[i] = qd_nueva;
  e_lento[i] += (e_med - e_lento[i]) * DT / (TAU + DT);
  integral[i] = constrain(integral[i] + KI * e_lento[i] * DT, -4 * microstep[i], 4 * microstep[i]);
  objetivo[i] = lround((q_cmd[i] + KP * e_lento[i] + integral[i]) / microstep[i]);
}

// Tarea del lazo: cada 1 ms, en el núcleo 1.
void tarea_lazo(void *)
{
  Modo modo = QUIETO;
  double centro[2] = {q_cmd[0], q_cmd[1]};
  double suma_e2[2] = {0, 0}, e_max[2] = {0, 0};
  unsigned long n = 0;
  TickType_t despertar = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&despertar, pdMS_TO_TICKS(1));
    const double q_enc[2] = {angulo(0), angulo(1)};

    double dq[2], qd[2];
    const bool sigue = referencia(modo, n * DT, dq, qd);
    // Cambio de prueba (o fin de los escalones): resumen y nuevo centro donde está
    if (modo_pedido != modo || !sigue) {
      portENTER_CRITICAL(&candado);
      resumen.modo = modo;
      for (int i = 0; i < 2; ++i) {
        resumen.e_max[i] = e_max[i];
        resumen.e_rms[i] = n ? sqrt(suma_e2[i] / n) : 0;
      }
      resumen.listo = modo != QUIETO;
      portEXIT_CRITICAL(&candado);
      if (!sigue) modo_pedido = QUIETO;
      modo = modo_pedido;
      for (int i = 0; i < 2; ++i) { centro[i] = q_cmd[i]; suma_e2[i] = e_max[i] = 0; }
      n = 0;
      referencia(modo, 0, dq, qd);
    }

    for (int i = 0; i < 2; ++i) {
      if (fallos[i] >= FALLOS_MAX) apagar("un encoder dejo de responder");
      if (digitalRead(PIN_FAULT[i]) == LOW) apagar("nFAULT de un DRV8825");
      if (q_enc[i] < Q_MIN[i] - MARGEN || q_enc[i] > Q_MAX[i] + MARGEN) apagar("un eje salio de su recorrido");

      const double q_ref = centro[i] + dq[i];
      ciclo_eje(i, qd[i] + K_REF * (q_ref - q_cmd[i]), q_enc[i]);
      const double e = q_cmd[i] - q_enc[i];   // lo que el lazo interno no logra seguir
      suma_e2[i] += e * e;
      e_max[i] = max(e_max[i], fabs(e));
      muestra.q_ref[i] = q_ref;   // copia sin candado: solo para graficar
      muestra.q_enc[i] = q_enc[i];
      muestra.e[i] = e;
    }
    ++n;
  }
}

// Timer de pasos cada 50 us (la API cambió en la versión 3 del núcleo ESP32 de Arduino).
bool iniciar_timer()
{
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  hw_timer_t *timer = timerBegin(1000000);
  if (timer == nullptr) return false;
  timerAttachInterrupt(timer, pulso);
  timerAlarm(timer, 50, true, 0);
#else
  hw_timer_t *timer = timerBegin(0, 80, true);
  if (timer == nullptr) return false;
  timerAttachInterrupt(timer, pulso, true);
  timerAlarmWrite(timer, 50, true);
  timerAlarmEnable(timer);
#endif
  return true;
}

void setup()
{
  Serial.begin(115200);
  delay(500);
  for (int i = 0; i < 2; ++i) {
    pinMode(PIN_EN[i], OUTPUT);
    digitalWrite(PIN_EN[i], HIGH);
    pinMode(PIN_STEP[i], OUTPUT);
    pinMode(PIN_DIR[i], OUTPUT);
    pinMode(PIN_FAULT[i], INPUT_PULLUP);
    microstep[i] = 2.0 * M_PI / (200.0 * MICROPASOS * RELACION[i]);

    bus[i]->begin(PIN_SDA[i], PIN_SCL[i], 400000);
    bus[i]->setTimeOut(10);
    bus[i]->beginTransmission(0x36);
    bus[i]->write(0x0C);
    if (bus[i]->endTransmission(false) != 0 || bus[i]->requestFrom((uint8_t)0x36, (uint8_t)2) != 2) {
      Serial.printf("# Encoder %d no responde: no se encienden los motores\n", i);
      return;
    }
    // Vuelta del motor más cercana al cero
    raw_previo[i] = ((bus[i]->read() & 0x0F) << 8) | bus[i]->read();
    vueltas[i] = (int)lround(-(raw_previo[i] - CERO_ENC[i]) / 4096.0);
    q_cmd[i] = angulo(i);
    objetivo[i] = posicion[i] = lround(q_cmd[i] / microstep[i]);
    Serial.printf("# Eje %d parte en %.2f grados\n", i, q_cmd[i] * 180.0 / M_PI);
  }

  if (digitalRead(PIN_FAULT[0]) == LOW || digitalRead(PIN_FAULT[1]) == LOW) {
    Serial.println("# nFAULT en bajo: no se encienden los motores");
    return;
  }
  if (!iniciar_timer()) { Serial.println("# Fallo el timer de pasos"); return; }
  digitalWrite(PIN_EN[0], LOW);
  digitalWrite(PIN_EN[1], LOW);
  xTaskCreatePinnedToCore(tarea_lazo, "lazo", 4096, nullptr, configMAX_PRIORITIES - 1, nullptr, 1);
  Serial.println("# Listo: 'c' circulo, 'p' escalones pan, 't' escalones tilt, 'x' quieto");
}

void loop()
{
  if (Serial.available()) {
    const char c = Serial.read();
    if (c == 'c') modo_pedido = CIRCULO;
    else if (c == 'p') modo_pedido = ESCALON_PAN;
    else if (c == 't') modo_pedido = ESCALON_TILT;
    else if (c == 'x') modo_pedido = QUIETO;
  }

  static unsigned long t_ultimo = 0;
  if (millis() - t_ultimo < 20) return;
  t_ultimo = millis();

  const double g = 180.0 / M_PI;
  Serial.printf("ref_pan:%.2f enc_pan:%.2f err_pan:%.2f ref_tilt:%.2f enc_tilt:%.2f err_tilt:%.2f\n",
                muestra.q_ref[0] * g, muestra.q_enc[0] * g, muestra.e[0] * g,
                muestra.q_ref[1] * g, muestra.q_enc[1] * g, muestra.e[1] * g);

  portENTER_CRITICAL(&candado);
  const auto r = resumen;
  resumen.listo = false;
  portEXIT_CRITICAL(&candado);
  if (r.listo)
    Serial.printf("# %s: PAN error max %.2f, RMS %.2f | TILT error max %.2f, RMS %.2f (grados)\n",
                  NOMBRE_MODO[r.modo], r.e_max[0] * g, r.e_rms[0] * g, r.e_max[1] * g, r.e_rms[1] * g);

  static bool avisado = false;
  if (!habilitado && motivo_apagado && !avisado) {
    Serial.printf("# MOTORES APAGADOS: %s\n", (const char *)motivo_apagado);
    avisado = true;
  }
}
