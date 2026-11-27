#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "config.h"

namespace {// Para agrupar los nombres y variables del archivo.
// IMPORTANTE PARA EL ARCHIVO: 0 = PAN, 1 = TILT.
// --------------------------------------------------------------------------------
// Referencia de prueba:
// (HAY QUE CAMBIAR ACÁ PARA PROBAR DIFERENTES REFERENCIAS).
// En este caso: posicion = posición_inicial + amplitud * sen (2pi * frecuencia)
const double amplitud[2] = {0.3, 0.15}; // rad
const double frecuencia = 0.5; // hz
bool encoder_presente[2] = {false, false};  // se decide en setup()
volatile int fallos_seguidos[2] = {0, 0};   // lecturas fallidas consecutivas
const int FALLOS_MAX = 50;                  // ~50 ms de lectura mala -> apagar motores
// Estado de la comunicación I2C (se escribe en tarea_lazo, se lee en loop):
volatile uint8_t error_i2c[2] = {0, 0};       // 0 = sin error (ver texto_error_i2c)
volatile uint32_t fallos_i2c[2] = {0, 0};     // cantidad total de lecturas fallidas
volatile bool com_ok[2] = {true, true};       // estado actual de la comunicación
// --------------------------------------------------------------
// Comunicación I2C:
const uint8_t AS5600 = 0x36; // dirección I2C del AS5600 (misma para ambos ejes)
const uint8_t AS5600_REG_ANG = 0x0C; // Registro del chip desde el cual se lee el "RAW_ANGLE"
TwoWire *bus_i2c[2] = {&Wire, &Wire1}; // 2 buses I2C para que no choquen entre sí los sensores.
// --------------------------------------------------------------
// Variables "volatile", porque las manejan las ISR y la tarea de control del lazo
volatile long objetivo[2] = {0,0};
volatile long posicion[2] = {0,0};
volatile bool habilitado = true;

// Variables para la posición de los motores:
int raw_val_previo[2], vueltas[2] ={0,0};

double microstep[2]; // ideal ambos en 1/8
double q_cmd[2], qd_cmd[2]; // Posición, velocidad [1 en cada eje]
double e_hat[2], ed_hat[2]; // error en posición y velocidad del filtro alpha-beta
double e_lento[2]; // error filtrado (pasa bajos) para la corrección desde el encoder
double integral[2] = {0,0}; // Error integral para el PI

// --------------------------------------------------------------
// "Candado":
// En vez de un mutex, se usa un spinlock de la ESP32 (básicamente, la cpu
// se queda activa esperando, en vez de dormir).
portMUX_TYPE candado = portMUX_INITIALIZER_UNLOCKED;

// con este "candado" protegemos las siguientes variables:
struct { double q_cmd[2], q_enc[2], e_hat[2]; unsigned long dur_max; } muestra;
// ==========================================================================================
// Funciones:
// -------------------------------------------------------------

// -------------------------------------------------------------
// Ángulo del eje i (rad) desde el cero, contando las vueltas del motor.
// (Si la lectura falla, se repite la última).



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

bool leer_2_bytes(int i, uint8_t direction, uint8_t reg, uint16_t &value)
{
    bus_i2c[i]->beginTransmission(direction);
    bus_i2c[i]->write(reg);
    const uint8_t err = bus_i2c[i]->endTransmission(false);
    if (err != 0) { error_i2c[i] = err; return false; }
    if (bus_i2c[i]->requestFrom(direction, (uint8_t)2) != 2) { error_i2c[i] = 10; return false; }

    value = (uint16_t)(bus_i2c[i]->read() << 8);
    value |= (uint16_t)bus_i2c[i]->read();
    error_i2c[i] = 0;
    return true;
}

double angulo(int i)
{
    // Sin encoder: no se usa I2C, se devuelve la posición comandada (error = 0).
    if (!encoder_presente[i]) return q_cmd[i];

    uint16_t value;
    if (leer_2_bytes(i, AS5600, AS5600_REG_ANG, value)) {
        const int raw_val = value & 0x0FFF;
        const int delta = raw_val - raw_val_previo[i];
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
    const double cuentas = 4096.0 * vueltas[i] + raw_val_previo[i] - CERO_ENC[i];
    return SIGNO_ENC[i] * cuentas * (2.0 * M_PI / 4096.0) / RELACION[i];
}


// -------------------------------------------------------------
// ISR del timer de steps (cada 50 us):
// Un microstep ocupa dos llamadas (subida y bajada de STEP).
// Al cambiar de sentido, primero se cambia DIR y se espera una llamada (DRV8825).

void IRAM_ATTR pulso() // Escribimos esta función en la IRAM (Internal RAM) de la ESP32 porque esto entrega
                       // mayor robustez ante cambios en la flash (importante en el programa final) y da tiempo más estables.
{
    static bool step_alto[2] = {false, false}; // Steps inicialmente 0
    if (!habilitado) return; // En = false

    for (int i = 0; i < 2; ++i) {
        // Bajada de STEP:
        if (step_alto[i]) {
            digitalWrite(PIN_STEP[i], LOW);
            step_alto[i] = false;
            continue;
        }
        // diferencia entre referencia y posición de encoder. Se esperaría que a mayor torque,
        // se empiece a incrementar este error (o a mayor velocidad, hay que ver...)
        const long error = objetivo[i] - posicion[i]; 
        if (error == 0) continue; 

        // Cambio de sentido:
        // condición ? expresión si true : expresión si false: 
        const int sentido = error > 0 ? 1 : -1;
        // REVISAR: Signo_dir lo cambié inicialmente por cómo estaban conectados los motores
        // podríamos literalmente eliminarlo para que de una el sentido cuadre con la dirección de giro:
        const int nivel_dir = sentido * SIGNO_DIR[i] > 0 ? HIGH : LOW;
        // Escritura efectiva del nivel deseado al pin: 
        if (digitalRead(PIN_DIR[i]) != nivel_dir) {
            digitalWrite(PIN_DIR[i], nivel_dir);
            continue;
        }
        // Subida de STEP:
        digitalWrite(PIN_STEP[i], HIGH);
        step_alto[i] = true;
        posicion[i] += sentido; // la posición está dada en steps (microsteps)
    }
}
// -------------------------------------------------------------
// Apaga ambos drivers (EN en alto):
void deshabilitar()
{
    habilitado = false;
    digitalWrite(PIN_EN[0], HIGH); // pan
    digitalWrite(PIN_EN[1], HIGH); // tilt
}
// -------------------------------------------------------------
// Un ciclo del lazo para el eje i. Notación útil:
// qd_ref = referencia de velocidad, q_enc = lectura del encoder.
void ciclo_eje(int i, double qd_ref, double q_enc)
{
    const double dt = DT_EJECUTOR; // frecuencia de ejecución : 1 kHz
    const double q_min = i == 0 ? Q_MIN_PAN : Q_MIN_TILT; // posición min (pan, tilt)
    const double q_max = i == 0 ? Q_MAX_PAN : Q_MAX_TILT; // posición max (pan, tilt)
    const double qd = qd_cmd[i]; // Copia del ciclo anterior (para calcular la nueva velocidad)

    // Limitador de velocidad (REVISAR):
    qd_ref = constrain(qd_ref, -QD_MAX, QD_MAX);
    // Limitador de aceleración:
    const double dqd_max = A_LIM * dt; // (integramos la aceleración máxima para obtener una velocidad)
    double qd_nueva = qd + constrain(qd_ref - qd, -dqd_max, dqd_max); // (limitamos en base a esta velocidad)

    // Límites de recorrido:
    // Frena con A_FRENADO si ya no alcanza a detenerse antes del límite menos el margen.
    const double dist_hasta_max = q_max - MARGEN_LIMITE - max(q_enc, q_cmd[i]);
    const double dist_hasta_min = min(q_enc, q_cmd[i]) - (q_min + MARGEN_LIMITE);
    const double dqd_frenado = A_FRENADO * dt; // Qué velocidad obtenemos de la aceleración
    const double dist_frenado = qd_nueva * qd_nueva / (2.0 * A_FRENADO); // doble integral para dist de frenado

    // seguro límite superior:
    if (qd_nueva > 0.0 && qd_nueva * dt + dist_frenado >= dist_hasta_max) { // hay que empezar a frenar ya
        qd_nueva = qd > dqd_frenado ? qd - dqd_frenado : 0.0; // se reduce la velocidad hasta 0.

        // Seguro final: si aun frenando el avance de este ciclo se pasa del límite,
        // se recorta la velocidad para llegar justo al límite (o 0 si ya está encima).
        if (qd_nueva * dt > dist_hasta_max) qd_nueva = dist_hasta_max > 0.0 ? dist_hasta_max / dt : 0.0;
    
        // seguro límite inferior:
    } else if (qd_nueva < 0.0 && -qd_nueva * dt + dist_frenado >= dist_hasta_min) { // igual, hacia el límite mínimo
        qd_nueva = qd < -dqd_frenado ? qd + dqd_frenado : 0.0; // frena (sube hacia 0) sin cambiar de signo
        // Seguro final hacia el mínimo (mismo criterio, signos invertidos):
        if (-qd_nueva * dt > dist_hasta_min) qd_nueva = dist_hasta_min > 0.0 ? -dist_hasta_min / dt : 0.0;
    }

    // Observador alpha-beta del ángulo de carga (e = q_cmd - q_enc):
    const double e_med = q_cmd[i] - q_enc; // Crece con la carga o la inercia. 
    const double e_pred = e_hat[i] + ed_hat[i] * dt; // Asumimos que el error cambia a velocidad cte.
    const double residuo = e_med - e_pred; // Valor que la predicción no explicó

    // tunear parámetros: Por el momento esto sirve solo para impresión en consola. 
    e_hat[i] = e_pred + ALFA * residuo; // el error estimado se mueve una fracción alpha hacia la medida
    ed_hat[i] += BETA * residuo / dt; // La velocidad estimada se corrige.

    // Trayectoria comandada (trapecio) y objetivo con la corrección desde el encoder:
    q_cmd[i] += 0.5 * (qd + qd_nueva) * dt;
    qd_cmd[i] = qd_nueva;
    e_lento[i] += (e_med - e_lento[i]) * dt / (TAU_CORRECCION + dt); // Filtro pasabajos del error. 
    integral[i] += KI * e_lento[i] * dt;
    integral[i] = constrain(integral[i], -4*microstep[i], 4*microstep[i]); // antiwindup
    objetivo[i] = lround((q_cmd[i] + KP * e_lento[i] + integral[i]) / microstep[i]);// 
}
// -------------------------------------------------------------
// Tarea del lazo (cada 1 ms, en el núcleo 1):
void tarea_lazo(void *)
{
    const double w = 2.0 * M_PI * frecuencia; // paso a frecuencia angular. 
    unsigned long dur_max = 0; // esto es solo para almacenar la duración máxima (es para debug la verdad)
    TickType_t despertar = xTaskGetTickCount(); // Guarda el tick actual. 

    for (unsigned long tick = 0;; ++tick) {
        vTaskDelayUntil(&despertar, pdMS_TO_TICKS(1)); // Despierta cada 1 ms independiente del tiempo de cálculo del proceso. 
        const unsigned long t0 = micros(); // mide tiempo
        const double t = tick * DT_EJECUTOR; // Asumimos cambios constantes
        const double q_enc[2] = {angulo(0), angulo(1)}; // Lectura del bus I2C.

        // Fijación de límites. 
        for (int i = 0; i < 2; ++i) {
            if (encoder_presente[i] && fallos_seguidos[i] >= FALLOS_MAX) deshabilitar();
            const double q_min = i == 0 ? Q_MIN_PAN : Q_MIN_TILT;
            const double q_max = i == 0 ? Q_MAX_PAN : Q_MAX_TILT;
    
            // Si se sale de los límites, se apagan los motores:
            if (q_enc[i] < q_min - MARGEN_LIMITE || q_enc[i] > q_max + MARGEN_LIMITE) deshabilitar();

            // referencia de velocidad = derivada de la referencia sinosoidal: CAMBIAR ESTO IGUAL SI CAMBIAN REFERENCIA
            ciclo_eje(i, amplitud[i] * w * cos(w * t), q_enc[i]);
        }
        dur_max = max(dur_max, micros() - t0); // para monitoreo...

        // Copia para imprimir desde loop():
        // Utilizamos el spinlock para ingresar y al salir del loop. 
        portENTER_CRITICAL(&candado);
        for (int i = 0; i < 2; ++i) {
            muestra.q_cmd[i] = q_cmd[i];
            muestra.q_enc[i] = q_enc[i];
            muestra.e_hat[i] = e_hat[i];
        }
        muestra.dur_max = dur_max;
        portEXIT_CRITICAL(&candado);
    }
}

} // namespace
// ==========================================================================================
// Setup:
// ==========================================================================================
// Setup:
void setup()
{
    Serial.begin(115200); // debug

    for (int i = 0; i < 2; ++i) { //Inicialmente todo a tierra
        // Drivers: pines, micropaso del DRV8825 (M2 a tierra) y EN en bajo (encendidos):
        for (int pin : {PIN_EN[i], PIN_M0[i], PIN_M1[i], PIN_STEP[i], PIN_DIR[i]}) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }
        // Activación según el microstepping
        digitalWrite(PIN_M0[i], MICROPASOS[i] == 2 || MICROPASOS[i] == 8 ? HIGH : LOW);
        digitalWrite(PIN_M1[i], MICROPASOS[i] == 4 || MICROPASOS[i] == 8 ? HIGH : LOW);
        microstep[i] = 2.0 * M_PI / (PASOS_VUELTA * MICROPASOS[i] * RELACION[i]);

        // Encoder: detectar si está conectado
        bus_i2c[i]->begin(PIN_SDA[i], PIN_SCL[i], 400000); // freq de 400 kHz
        bus_i2c[i]->setTimeOut(10); // 10 ms de timeout

        bus_i2c[i]->beginTransmission(AS5600);
        encoder_presente[i] = (bus_i2c[i]->endTransmission() == 0); // ¿responde a su dirección?

        uint16_t value = 0; // para almacenar los datos de 12 bits
        if (encoder_presente[i] && !leer_2_bytes(i, AS5600, AS5600_REG_ANG, value))
            encoder_presente[i] = false;

        if (encoder_presente[i]) {
            Serial.printf("[I2C] %s: encoder OK (raw = %u)\n", i == 0 ? "PAN" : "TILT", value & 0x0FFF);
            // Se elige la vuelta del motor más cercana al origen:
            raw_val_previo[i] = value & 0x0FFF;
            vueltas[i] = (int)lround(-(raw_val_previo[i] - CERO_ENC[i]) / 4096.0);
            q_cmd[i] = angulo(i);
        } else {
            Serial.printf("[I2C] %s: SIN ENCODER -> lazo abierto (parte desde 0 rad)\n", i == 0 ? "PAN" : "TILT");
            q_cmd[i] = 0.0;
        }

        // El lazo parte quieto en la posición medida (o en 0 si no hay encoder):
        objetivo[i] = posicion[i] = lround(q_cmd[i] / microstep[i]);
    }
    // -------------------------------------------------------------
    // Timer de pasos:
    // Timer HW 0, divisor 80 (reloj 80 MHz / 80 = 1 MHz -> 1 us por cuenta), cuenta hacia arriba.
    hw_timer_t *timer = timerBegin(0, 80, true);
    timerAttachInterrupt(timer, pulso, true); // ISR pulso() en cada alarma (true = por flanco)
    timerAlarmWrite(timer, 50, true); // alarma cada 50 us (20 kHz), true = se recarga sola
    timerAlarmEnable(timer); // arranca las interrupciones
    // Como cada micropaso usa 2 llamadas, la velocidad máx. es 10.000 micropasos/s por eje.

    // Tarea del lazo fijada al núcleo 1 (el 0 lo usa WiFi/sistema):
    // función, nombre, stack 4096 bytes, sin parámetro, prioridad máxima, sin handle, núcleo 1.
    xTaskCreatePinnedToCore(tarea_lazo, "lazo", 4096, nullptr, configMAX_PRIORITIES - 1, nullptr, 1);
}
// ==========================================================================================
// Loop: imprime una muestra cada 20 ms.
void loop()
{
    // Contador no bloqueante: solo imprime si pasaron 20 ms desde la última vez.
    static unsigned long t_ultimo = 0;
    const unsigned long ahora = millis();
    if (ahora - t_ultimo < 20) return; // (la resta funciona bien aunque millis() desborde)
    t_ultimo = ahora;

    portENTER_CRITICAL(&candado);
    const auto m = muestra;
    portEXIT_CRITICAL(&candado);

    Serial.printf(
    "Tiempo: %lu ms | "
    "PAN: Ref=%.4f, Posicion Encoder AS5600=%.4f, Error=%.4f | "
    "TILT: Ref=%.4f, Posicion Encoder AS5600=%.4f, Error=%.4f | "
    "Duracion maxima=%u%s\n",
    ahora,
    m.q_cmd[0], m.q_enc[0], m.e_hat[0],
    m.q_cmd[1], m.q_enc[1], m.e_hat[1],
    (unsigned)m.dur_max,
    habilitado ? "" : " OFF"
    );
        // Avisa solo cuando cambia el estado de la comunicación (no inunda la consola):
    static bool com_previo[2] = {true, true};
    for (int i = 0; i < 2; ++i) {
        const bool actual = com_ok[i];
        if (actual != com_previo[i]) {
            if (actual) Serial.printf("# [I2C] %s: comunicación RECUPERADA (fallos acumulados: %lu)\n",
                                      i == 0 ? "PAN" : "TILT", (unsigned long)fallos_i2c[i]);
            else        Serial.printf("# [I2C] %s: FALLÓ la lectura -> %s\n",
                                      i == 0 ? "PAN" : "TILT", texto_error_i2c(error_i2c[i]));
            com_previo[i] = actual;
        }
    }
}