// ============================================================
//  Prueba de lazo cerrado con los encoders AS5600: movimiento circular
// ============================================================
//  La torreta parte quieta donde esté y describe un círculo alrededor de esa posición:
//    pan  = centro_pan  + r(t) * cos(w t)
//    tilt = centro_tilt + r(t) * sin(w t)
//  El radio r(t) crece de 0 a RADIO durante T_RAMPA (una espiral hacia afuera), para que el
//  movimiento arranque desde el reposo. Después la vuelta se repite con PERIODO_CIRCULO.
//
//  Cada eje sigue su referencia con el mismo lazo de antes: la trayectoria se integra desde la
//  velocidad de referencia (con límites de velocidad, aceleración y recorrido) y el objetivo de
//  pasos se corrige con un PI sobre el error filtrado del encoder (q_cmd - q_enc).
//
//  Seguridad: los motores se apagan si un eje se sale de su recorrido, si un encoder falla
//  FALLOS_MAX lecturas seguidas o si un DRV8825 activa nFAULT. Un eje sin encoder al arrancar
//  sigue en lazo abierto.
//
//  IMPORTANTE PARA EL ARCHIVO: 0 = PAN, 1 = TILT.
// ============================================================
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ------------------------------------------------------------
// Configuración
// ------------------------------------------------------------
// Pines por eje (0 = pan, 1 = tilt), cada uno con su bus I2C
const int PIN_SDA[2] = {21, 33};
const int PIN_SCL[2] = {22, 32};
// DRV8825 de cada eje (en la PCB, M1 = pan y M2 = tilt). Micropasos fijos a 1/8 en la PCB.
// nFAULT es de drenador abierto y activo en bajo.
const int PIN_STEP[2] = {17, 26};
const int PIN_DIR[2] = {16, 25};
const int PIN_EN[2] = {18, 13};
const int PIN_FAULT[2] = {23, 27};

// Ejes: sentido, cero del encoder (cuentas del motor), micropasos y relación de transmisión
const int SIGNO_DIR[2] = {-1, -1};
const int SIGNO_ENC[2] = {-1, -1};
const int CERO_ENC[2] = {2454, 2844};
const int MICROPASOS = 8; // fijo a 1/8 de paso en la PCB
const double RELACION[2] = {3.2, 4.0}; // relación dadas las poleas impresas
const double PASOS_VUELTA = 200.0;

// Límites de recorrido (rad)
const double Q_MIN[2] = {-1.7257, -0.3612}; // pan, tilt
const double Q_MAX[2] = {1.8791, 0.7567};
const double MARGEN_LIMITE = 0.05;

// Lazo
const double DT_EJECUTOR = 0.001;
const double QD_MAX = 3.0;
const double A_LIM = 120.0;
const double A_FRENADO = 10.0;
const double TAU_CORRECCION = 0.05;
const double KP = 0.1;
const double KI = 2;
const double ALFA = 0.2;  // observador alfa-beta del error (solo para mostrarlo)
const double BETA = 0.02;

// Referencia circular (HAY QUE CAMBIAR ACÁ PARA PROBAR OTROS CÍRCULOS).
// RADIO por eje (pan, tilt) en rad: iguales = círculo en ángulos. Con el tilt lejos de 0, un
// círculo en la imagen pide radio_pan = radio_tilt / cos(tilt). Ojo con el recorrido del tilt
// (-0,36 a 0,76 rad): centro + radio tiene que quedar dentro, o el freno de los límites lo recorta.
const double RADIO[2] = {0.2, 0.2};  // rad
const double PERIODO_CIRCULO = 4.0;  // s por vuelta
const double T_RAMPA = 3.0;          // s para pasar de radio 0 a RADIO
const int SENTIDO_GIRO = 1;          // 1 = antihorario (pan -> tilt), -1 = horario

const int FALLOS_MAX = 50;           // ~50 ms de lectura mala -> apagar motores
const uint32_t PERIODO_IMPRESION_MS = 20;

namespace { // Para agrupar los nombres y variables del archivo.
const char *NOMBRE[2] = {"PAN", "TILT"};
bool encoder_presente[2] = {false, false};  // se decide en setup()
volatile int fallos_seguidos[2] = {0, 0};   // lecturas fallidas consecutivas
// Estado de la comunicación I2C (se escribe en tarea_lazo, se lee en loop):
volatile uint8_t error_i2c[2] = {0, 0};       // 0 = sin error (ver texto_error_i2c)
volatile uint32_t fallos_i2c[2] = {0, 0};     // cantidad total de lecturas fallidas
volatile bool com_ok[2] = {true, true};       // estado actual de la comunicación
// Motivo del último apagado (lo escribe la tarea del lazo, lo muestra loop):
const char *volatile motivo_apagado = nullptr;
// --------------------------------------------------------------
// Comunicación I2C:
const uint8_t AS5600 = 0x36; // dirección I2C del AS5600 (misma para ambos ejes)
const uint8_t AS5600_REG_ANG = 0x0C; // registro desde el cual se lee el "RAW_ANGLE"
TwoWire *bus_i2c[2] = {&Wire, &Wire1}; // 2 buses I2C para que no choquen entre sí los sensores.
// --------------------------------------------------------------
// Variables "volatile", porque las manejan la ISR y la tarea de control del lazo
volatile long objetivo[2] = {0, 0};
volatile long posicion[2] = {0, 0};
volatile bool habilitado = true;

// Variables para la posición de los motores:
int raw_val_previo[2], vueltas[2] = {0, 0};

double microstep[2]; // rad del eje por micropaso
double q_cmd[2], qd_cmd[2]; // posición y velocidad comandadas
double e_hat[2], ed_hat[2]; // error en posición y velocidad del filtro alfa-beta
double e_lento[2]; // error filtrado (pasa bajos) para la corrección desde el encoder
double integral[2] = {0, 0}; // error integral para el PI

// --------------------------------------------------------------
// "Candado": en vez de un mutex, un spinlock de la ESP32 (la CPU espera activa, sin dormir).
portMUX_TYPE candado = portMUX_INITIALIZER_UNLOCKED;
// Con este "candado" se protege la muestra que imprime loop():
struct { double q_ref[2], q_cmd[2], q_enc[2], e_hat[2]; unsigned long dur_max; } muestra;
// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Códigos de endTransmission() de Arduino + uno propio (10):
const char *texto_error_i2c(uint8_t e)
{
    switch (e) {
        case 0:  return "sin error";
        case 2:  return "NACK en la dirección (sensor no responde: revisar cables/alimentación/pull-ups)";
        case 3:  return "NACK en los datos";
        case 4:  return "error desconocido del bus";
        case 5:  return "timeout (bus colgado)";
        case 10: return "el sensor no entregó los 2 bytes";
        default: return "error no catalogado";
    }
}
// -------------------------------------------------------------
// Lectura de 2 bytes por I2C (guarda el código de error en error_i2c):
bool leer_2_bytes(int i, uint8_t direccion, uint8_t reg, uint16_t &valor)
{
    bus_i2c[i]->beginTransmission(direccion);
    bus_i2c[i]->write(reg);
    const uint8_t err = bus_i2c[i]->endTransmission(false); // restart, sin soltar el bus
    if (err != 0) { error_i2c[i] = err; return false; }
    if (bus_i2c[i]->requestFrom(direccion, (uint8_t)2) != 2) { error_i2c[i] = 10; return false; }

    valor = (uint16_t)(bus_i2c[i]->read() << 8); // byte alto
    valor |= (uint16_t)bus_i2c[i]->read();       // byte bajo
    error_i2c[i] = 0;
    return true;
}
// -------------------------------------------------------------
// Ángulo del eje i (rad) desde el cero, contando las vueltas del motor.
// Si la lectura falla, se repite la última. Sin encoder, devuelve la posición comandada.
double angulo(int i)
{
    if (!encoder_presente[i]) return q_cmd[i]; // lazo abierto: error = 0

    uint16_t valor;
    if (leer_2_bytes(i, AS5600, AS5600_REG_ANG, valor)) {
        const int raw_val = valor & 0x0FFF; // 12 bits: 0 a 4095
        const int delta = raw_val - raw_val_previo[i];
        // Si salta más de media vuelta, es porque pasó por el cero:
        if (delta > 2048) vueltas[i]--;
        else if (delta < -2048) vueltas[i]++;
        raw_val_previo[i] = raw_val;
        com_ok[i] = true;
        fallos_seguidos[i] = 0;
    } else {
        com_ok[i] = false;
        fallos_i2c[i]++;
        fallos_seguidos[i]++;
    }
    // 4096 por vuelta + posición dentro de la vuelta (0-4095) - cero
    const double cuentas = 4096.0 * vueltas[i] + raw_val_previo[i] - CERO_ENC[i];
    return SIGNO_ENC[i] * cuentas * (2.0 * M_PI / 4096.0) / RELACION[i];
}
// -------------------------------------------------------------
// ISR del timer de pasos (cada 50 us):
// Un micropaso ocupa dos llamadas (subida y bajada de STEP).
// Al cambiar de sentido, primero se cambia DIR y se espera una llamada (DRV8825).
void IRAM_ATTR pulso() // en la IRAM: tiempos más estables y robusto ante accesos a la flash
{
    static bool step_alto[2] = {false, false};
    if (!habilitado) return;

    for (int i = 0; i < 2; ++i) {
        // Bajada de STEP:
        if (step_alto[i]) {
            digitalWrite(PIN_STEP[i], LOW);
            step_alto[i] = false;
            continue;
        }
        const long error = objetivo[i] - posicion[i];
        if (error == 0) continue;

        // Cambio de sentido:
        const int sentido = error > 0 ? 1 : -1;
        const int nivel_dir = sentido * SIGNO_DIR[i] > 0 ? HIGH : LOW;
        if (digitalRead(PIN_DIR[i]) != nivel_dir) {
            digitalWrite(PIN_DIR[i], nivel_dir);
            continue;
        }
        // Subida de STEP:
        digitalWrite(PIN_STEP[i], HIGH);
        step_alto[i] = true;
        posicion[i] += sentido; // posición en micropasos
    }
}
// -------------------------------------------------------------
// Apaga ambos drivers (EN en alto) y guarda el motivo:
void deshabilitar(const char *motivo)
{
    if (habilitado) motivo_apagado = motivo;
    habilitado = false;
    digitalWrite(PIN_EN[0], HIGH);
    digitalWrite(PIN_EN[1], HIGH);
}
// -------------------------------------------------------------
// Referencia circular en el instante t (s, desde el arranque): desplazamiento respecto del
// centro (dq, rad) y su derivada (qd, rad/s), por eje.
void referencia_circulo(double t, double dq[2], double qd[2])
{
    const double w = SENTIDO_GIRO * 2.0 * M_PI / PERIODO_CIRCULO;
    const double s = t < T_RAMPA ? t / T_RAMPA : 1.0;      // fracción del radio
    const double ds = t < T_RAMPA ? 1.0 / T_RAMPA : 0.0;   // su derivada
    const double c = cos(w * t), sn = sin(w * t);
    // pan = r cos(wt), tilt = r sin(wt), con r = s * RADIO:
    dq[0] = s * RADIO[0] * c;
    dq[1] = s * RADIO[1] * sn;
    qd[0] = RADIO[0] * (ds * c - s * w * sn);
    qd[1] = RADIO[1] * (ds * sn + s * w * c);
}
// -------------------------------------------------------------
// Un ciclo del lazo para el eje i. qd_ref = referencia de velocidad, q_enc = lectura del encoder.
void ciclo_eje(int i, double qd_ref, double q_enc)
{
    const double dt = DT_EJECUTOR; // 1 kHz
    const double q_min = Q_MIN[i], q_max = Q_MAX[i];
    const double qd = qd_cmd[i]; // velocidad del ciclo anterior

    // Limitador de velocidad:
    qd_ref = constrain(qd_ref, -QD_MAX, QD_MAX);
    // Limitador de aceleración:
    const double dqd_max = A_LIM * dt;
    double qd_nueva = qd + constrain(qd_ref - qd, -dqd_max, dqd_max);

    // Límites de recorrido: frena con A_FRENADO si ya no alcanza a detenerse antes del límite
    // menos el margen.
    const double dist_hasta_max = q_max - MARGEN_LIMITE - max(q_enc, q_cmd[i]);
    const double dist_hasta_min = min(q_enc, q_cmd[i]) - (q_min + MARGEN_LIMITE);
    const double dqd_frenado = A_FRENADO * dt;
    const double dist_frenado = qd_nueva * qd_nueva / (2.0 * A_FRENADO);

    if (qd_nueva > 0.0 && qd_nueva * dt + dist_frenado >= dist_hasta_max) { // hacia el máximo
        qd_nueva = qd > dqd_frenado ? qd - dqd_frenado : 0.0;
        // Seguro final: si aun frenando se pasa del límite, llega justo al límite (o 0).
        if (qd_nueva * dt > dist_hasta_max) qd_nueva = dist_hasta_max > 0.0 ? dist_hasta_max / dt : 0.0;
    } else if (qd_nueva < 0.0 && -qd_nueva * dt + dist_frenado >= dist_hasta_min) { // hacia el mínimo
        qd_nueva = qd < -dqd_frenado ? qd + dqd_frenado : 0.0;
        if (-qd_nueva * dt > dist_hasta_min) qd_nueva = dist_hasta_min > 0.0 ? -dist_hasta_min / dt : 0.0;
    }

    // Observador alfa-beta del ángulo de carga (e = q_cmd - q_enc), solo para mostrarlo:
    const double e_med = q_cmd[i] - q_enc; // crece con la carga o la inercia
    const double e_pred = e_hat[i] + ed_hat[i] * dt;
    const double residuo = e_med - e_pred;
    e_hat[i] = e_pred + ALFA * residuo;
    ed_hat[i] += BETA * residuo / dt;

    // Trayectoria comandada (trapecio) y objetivo con la corrección PI desde el encoder:
    q_cmd[i] += 0.5 * (qd + qd_nueva) * dt;
    qd_cmd[i] = qd_nueva;
    e_lento[i] += (e_med - e_lento[i]) * dt / (TAU_CORRECCION + dt); // pasa bajos del error
    integral[i] += KI * e_lento[i] * dt;
    integral[i] = constrain(integral[i], -4 * microstep[i], 4 * microstep[i]); // antiwindup
    objetivo[i] = lround((q_cmd[i] + KP * e_lento[i] + integral[i]) / microstep[i]);
}
// -------------------------------------------------------------
// Tarea del lazo (cada 1 ms, en el núcleo 1):
void tarea_lazo(void *)
{
    unsigned long dur_max = 0; // duración máxima de un ciclo (us), para monitoreo
    double centro[2] = {q_cmd[0], q_cmd[1]}; // el círculo se hace alrededor de la pose inicial
    TickType_t despertar = xTaskGetTickCount();

    for (unsigned long tick = 0;; ++tick) {
        vTaskDelayUntil(&despertar, pdMS_TO_TICKS(1)); // cada 1 ms, sin importar lo que tarde el cálculo
        const unsigned long t0 = micros();
        const double t = tick * DT_EJECUTOR;
        const double q_enc[2] = {angulo(0), angulo(1)}; // lectura del bus I2C
        double dq[2], qd_ref[2];
        referencia_circulo(t, dq, qd_ref);

        for (int i = 0; i < 2; ++i) {
            if (encoder_presente[i] && fallos_seguidos[i] >= FALLOS_MAX) deshabilitar("un encoder dejó de responder");
            if (digitalRead(PIN_FAULT[i]) == LOW) deshabilitar("nFAULT de un DRV8825 (sobrecorriente o sobretemperatura)");
            // Si se sale de los límites, se apagan los motores:
            if (q_enc[i] < Q_MIN[i] - MARGEN_LIMITE || q_enc[i] > Q_MAX[i] + MARGEN_LIMITE)
                deshabilitar("un eje se salió de su recorrido");

            ciclo_eje(i, qd_ref[i], q_enc[i]);
        }
        dur_max = max(dur_max, micros() - t0);

        // Copia para imprimir desde loop():
        portENTER_CRITICAL(&candado);
        for (int i = 0; i < 2; ++i) {
            muestra.q_ref[i] = centro[i] + dq[i];
            muestra.q_cmd[i] = q_cmd[i];
            muestra.q_enc[i] = q_enc[i];
            muestra.e_hat[i] = e_hat[i];
        }
        muestra.dur_max = dur_max;
        portEXIT_CRITICAL(&candado);
    }
}
// -------------------------------------------------------------
// Timer de pasos: alarma cada 50 us (20 kHz) que llama a pulso(). Como cada micropaso usa 2
// llamadas, la velocidad máxima es 10.000 micropasos/s por eje. La API del timer cambió en la
// versión 3 del núcleo ESP32 de Arduino: se cubren las dos.
bool iniciar_timer()
{
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    hw_timer_t *timer = timerBegin(1000000); // 1 MHz: 1 us por cuenta
    if (timer == nullptr) return false;
    timerAttachInterrupt(timer, pulso);
    timerAlarm(timer, 50, true, 0);          // cada 50 us, se recarga sola
#else
    hw_timer_t *timer = timerBegin(0, 80, true); // timer 0, 80 MHz / 80 = 1 MHz
    if (timer == nullptr) return false;
    timerAttachInterrupt(timer, pulso, true);
    timerAlarmWrite(timer, 50, true);
    timerAlarmEnable(timer);
#endif
    return true;
}

} // namespace
// ==========================================================================================
// Setup:
void setup()
{
    Serial.begin(115200);
    delay(500);

    for (int i = 0; i < 2; ++i) {
        // Drivers: apagados (EN en alto) mientras se configura; micropasos fijos en la PCB.
        pinMode(PIN_EN[i], OUTPUT);
        digitalWrite(PIN_EN[i], HIGH);
        for (int pin : {PIN_STEP[i], PIN_DIR[i]}) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }
        pinMode(PIN_FAULT[i], INPUT_PULLUP); // nFAULT: drenador abierto, activo en bajo
        microstep[i] = 2.0 * M_PI / (PASOS_VUELTA * MICROPASOS * RELACION[i]);

        // Encoder: detectar si está conectado
        bus_i2c[i]->begin(PIN_SDA[i], PIN_SCL[i], 400000); // 400 kHz
        bus_i2c[i]->setTimeOut(10); // ms

        bus_i2c[i]->beginTransmission(AS5600);
        encoder_presente[i] = (bus_i2c[i]->endTransmission() == 0); // ¿responde a su dirección?

        uint16_t valor = 0;
        if (encoder_presente[i] && !leer_2_bytes(i, AS5600, AS5600_REG_ANG, valor))
            encoder_presente[i] = false;

        if (encoder_presente[i]) {
            Serial.printf("[I2C] %s: encoder OK (raw = %u)\n", NOMBRE[i], valor & 0x0FFF);
            // Se elige la vuelta del motor más cercana al origen:
            raw_val_previo[i] = valor & 0x0FFF;
            vueltas[i] = (int)lround(-(raw_val_previo[i] - CERO_ENC[i]) / 4096.0);
            q_cmd[i] = angulo(i);
        } else {
            Serial.printf("[I2C] %s: SIN ENCODER -> lazo abierto (parte desde 0 rad): %s\n", NOMBRE[i],
                          texto_error_i2c(error_i2c[i]));
            q_cmd[i] = 0.0;
        }
        Serial.printf("%s: centro del círculo = %.2f deg, radio = %.2f deg\n", NOMBRE[i],
                      q_cmd[i] * 180.0 / M_PI, RADIO[i] * 180.0 / M_PI);

        // El lazo parte quieto en la posición medida (o en 0 si no hay encoder):
        objetivo[i] = posicion[i] = lround(q_cmd[i] / microstep[i]);
    }

    if (digitalRead(PIN_FAULT[0]) == LOW || digitalRead(PIN_FAULT[1]) == LOW) {
        Serial.println("Un DRV8825 tiene nFAULT en bajo: no se encienden los motores");
        habilitado = false;
        return;
    }
    if (!iniciar_timer()) {
        Serial.println("Fallo al crear el timer de pasos");
        habilitado = false;
        return;
    }
    // Ambos objetivos ya están inicializados: se encienden los drivers.
    digitalWrite(PIN_EN[0], LOW);
    digitalWrite(PIN_EN[1], LOW);

    // Tarea del lazo fijada al núcleo 1, con prioridad máxima.
    if (xTaskCreatePinnedToCore(tarea_lazo, "lazo", 4096, nullptr, configMAX_PRIORITIES - 1, nullptr, 1) != pdPASS) {
        deshabilitar("no se pudo crear la tarea del lazo");
        Serial.println("Fallo al crear la tarea del lazo");
        return;
    }
    Serial.printf("Circulo: %.1f s por vuelta, rampa de %.1f s\n", PERIODO_CIRCULO, T_RAMPA);
}
// ==========================================================================================
// Loop: imprime una muestra cada PERIODO_IMPRESION_MS (en grados).
void loop()
{
    static unsigned long t_ultimo = 0;
    const unsigned long ahora = millis();
    if (ahora - t_ultimo < PERIODO_IMPRESION_MS) return; // la resta funciona aunque millis() desborde
    t_ultimo = ahora;

    portENTER_CRITICAL(&candado);
    const auto m = muestra;
    portEXIT_CRITICAL(&candado);

    const double g = 180.0 / M_PI;
    Serial.printf("t=%lu ms | PAN: ref=%.2f cmd=%.2f enc=%.2f err=%.2f | "
                  "TILT: ref=%.2f cmd=%.2f enc=%.2f err=%.2f | dur max=%lu us%s\n",
                  ahora,
                  m.q_ref[0] * g, m.q_cmd[0] * g, m.q_enc[0] * g, m.e_hat[0] * g,
                  m.q_ref[1] * g, m.q_cmd[1] * g, m.q_enc[1] * g, m.e_hat[1] * g,
                  m.dur_max, habilitado ? "" : " OFF");

    // Motivo del apagado (una sola vez):
    static bool apagado_avisado = false;
    if (!habilitado && motivo_apagado && !apagado_avisado) {
        Serial.printf("# MOTORES APAGADOS: %s\n", (const char *)motivo_apagado);
        apagado_avisado = true;
    }
    // Avisa solo cuando cambia el estado de la comunicación (no inunda la consola):
    static bool com_previo[2] = {true, true};
    for (int i = 0; i < 2; ++i) {
        const bool actual = com_ok[i];
        if (actual != com_previo[i]) {
            if (actual) Serial.printf("# [I2C] %s: comunicación RECUPERADA (fallos acumulados: %lu)\n",
                                      NOMBRE[i], (unsigned long)fallos_i2c[i]);
            else        Serial.printf("# [I2C] %s: FALLÓ la lectura -> %s\n", NOMBRE[i], texto_error_i2c(error_i2c[i]));
            com_previo[i] = actual;
        }
    }
    // Avisa cuando el nFAULT de un DRV8825 cambia:
    static bool falla_previa[2] = {false, false};
    for (int i = 0; i < 2; ++i) {
        const bool falla = digitalRead(PIN_FAULT[i]) == LOW;
        if (falla != falla_previa[i]) {
            Serial.printf("# [DRV] %s: %s (nFAULT=GPIO%d)\n", NOMBRE[i], falla ? "EN FALLA" : "sin falla", PIN_FAULT[i]);
            falla_previa[i] = falla;
        }
    }
}
