// Firmware de la torreta pan-tilt: ejecuta los planes de aceleracion del MPC de la Raspberry.
//
// Una sola tarea de 1 ms (nucleo 1) hace todo, en orden: lee la UART (planes), lee los encoders,
// pide la aceleracion al ejecutor de planes (plan.h), avanza la referencia de cada eje y cada
// 10 ms envia el estado (protocolo.h). Al hacerlo todo en la misma tarea no hacen falta colas ni
// candados. Un ISR de 50 us genera los pasos de los DRV8825. tarea_salud (núcleo 0) reconecta los
// encoders; loop() guarda la pose en la NVS y muestra por la consola USB cuándo llegan los planes.
//
// La hora es la de esp_timer (us): es la base de tiempo de todo el lazo (contrato en pi/3_control/mpc.h).
// IMPORTANTE PARA EL ARCHIVO: 0 = PAN, 1 = TILT.
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <esp_timer.h>
#include <math.h>

#include "config.h"
#include "plan.h"
#include "protocolo.h"

static_assert(A_LIM >= U_MAX, "el limitador de aceleracion recortaria los planes del MPC");
static_assert(A_FRENADO >= U_MAX, "el freno de los topes actuaria antes que el frenado que planifica el MPC");

namespace { // Para agrupar los nombres y variables del archivo.
// --------------------------------------------------------------
// Comunicación I2C:
const uint8_t AS5600 = 0x36; // dirección I2C del AS5600 (misma para ambos ejes)
const uint8_t AS5600_REG_ANG = 0x0C; // Registro del chip desde el cual se lee el "RAW_ANGLE"
TwoWire *bus_i2c[2] = {&Wire, &Wire1}; // 2 buses I2C para que no choquen entre sí los sensores.
const char *NOMBRE[2] = {"PAN", "TILT"};
// --------------------------------------------------------------
// Variables "volatile", porque las manejan las ISR y las tareas
volatile long objetivo[2] = {0, 0};
volatile long posicion[2] = {0, 0};
volatile bool habilitado[2] = {false, false}; // driver de cada eje encendido (lo mira la ISR)

// Encoders: un eje sin encoder queda con su driver apagado. tarea_salud reintenta cada 1 s y deja
// la lectura en crudo_nuevo con listo = true; el lazo resincroniza el eje y lo vuelve a encender.
// Mientras enc_ok es falso, el lazo no toca ese bus (solo tarea_salud).
volatile bool enc_ok[2] = {false, false}, listo[2] = {false, false};
volatile int crudo_nuevo[2];
bool visto[2] = {false, false}; // respondió alguna vez (para saber cómo contar las vueltas)
int fallas[2] = {0, 0}; // lecturas fallidas seguidas

// Variables para la posición de los motores:
int raw_val_previo[2] = {CERO_ENC[0], CERO_ENC[1]}, vueltas[2] = {0, 0};
volatile int cuentas_motor[2] = {0, 0}; // posición en cuentas del motor desde el cero (la deja angulo)

// Pose guardada en la NVS (cuentas del motor desde el cero), para saber en qué vuelta del motor
// arranca cada eje: el PAN recorre más de una vuelta del motor (ver guardar_pose).
Preferences nvs;
int pose_guardada[2] = {0, 0};

// Llegada de los planes: histograma de t_inicio - llegada, en ms (lo llena el lazo, lo muestra
// loop). Sirve para elegir mpc.latencia (L): llegada - t_estado = L - margen.
const int MARGEN_MIN_MS = -50, MARGEN_BINS = 300; // de -50 a 249 ms; los extremos acumulan
volatile uint32_t hist_margen[MARGEN_BINS];

double microstep[2]; // ideal ambos en 1/8
double q_cmd[2], qd_cmd[2]; // Referencia: posición, velocidad (el estado que modela el MPC)
double e_lento[2]; // error filtrado (pasa bajos) para la corrección desde el encoder
double integral[2] = {0, 0}; // Error integral para el PI

Ejecutor ej; // planes del MPC
Lector lector; // tramas que llegan por la UART
// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Lectura de 2 bytes por I2C:
bool leer_2_bytes(int i, uint8_t direction, uint8_t reg, uint16_t &value)
{
    bus_i2c[i]->beginTransmission(direction); // Empieza a hablar con el sensor en esa dirección
    bus_i2c[i]->write(reg); // Indica desde qué registro se quiere leer
    if (bus_i2c[i]->endTransmission(false) != 0) return false; // Envía sin soltar el bus (false = restart); si falla, sale
    if (bus_i2c[i]->requestFrom(direction, (uint8_t)2) != 2) return false;  // Pide 2 bytes; si no llegan los 2, sale

    value = (uint16_t)(bus_i2c[i]->read() << 8); // byte alto
    value |= (uint16_t)bus_i2c[i]->read();       // byte bajo
    return true; // si se pudo leer
}
// -------------------------------------------------------------
// Nueva lectura cruda (0-4095) del eje i: si salta más de media vuelta, es porque pasó por el cero.
void acumular(int i, int raw_val)
{
    const int delta = raw_val - raw_val_previo[i];
    if (delta > 2048) vueltas[i]--;
    else if (delta < -2048) vueltas[i]++;
    raw_val_previo[i] = raw_val;
}
// -------------------------------------------------------------
// Apaga el driver del eje i y deja su objetivo donde está.
void apagar_eje(int i)
{
    habilitado[i] = false;
    digitalWrite(PIN_EN[i], HIGH);
    objetivo[i] = posicion[i];
    qd_cmd[i] = 0.0;
}
// -------------------------------------------------------------
// Ángulo del eje i (rad) desde el cero, contando las vueltas del motor. Si la lectura falla se
// repite la última, y tras N_FALLA_ENC fallas seguidas el eje queda sin encoder (driver apagado).
double angulo(int i)
{
    uint16_t value; // para el valor "raw" (después hay que eliminar los 4 bits más significativos)
    if (enc_ok[i]) {
        if (leer_2_bytes(i, AS5600, AS5600_REG_ANG, value)) {
            fallas[i] = 0;
            acumular(i, value & 0x0FFF); // 12 bits: 0 a 4095
        } else if (++fallas[i] >= N_FALLA_ENC) {
            enc_ok[i] = false;
            apagar_eje(i);
        }
    }
    // 4096 por vuelta + posición actual dentro de la vuelta (0-4095) + offset inicial
    const double cuentas = 4096.0 * vueltas[i] + raw_val_previo[i] - CERO_ENC[i];
    cuentas_motor[i] = (int)cuentas;
    return SIGNO_ENC[i] * cuentas * (2.0 * M_PI / 4096.0) / RELACION[i]; // conversión a radianes del valor
}
// -------------------------------------------------------------
// El encoder del eje i volvió con la lectura cruda raw_val: la referencia arranca quieta en la
// posición medida y el driver se enciende.
void resincronizar(int i, int raw_val)
{
    if (visto[i]) {
        acumular(i, raw_val); // volvió: el driver estaba apagado, sigue desde la última lectura
    } else {
        // Primera lectura: la vuelta del motor más cercana a la pose guardada (el eje no se movió
        // más de media vuelta del motor desde que se guardó; sin pose guardada, desde el cero).
        raw_val_previo[i] = raw_val;
        vueltas[i] = (int)lround((pose_guardada[i] - ((double)raw_val - CERO_ENC[i])) / 4096.0);
        visto[i] = true;
    }
    fallas[i] = 0;
    q_cmd[i] = angulo(i);
    qd_cmd[i] = 0.0;
    e_lento[i] = integral[i] = 0.0;
    posicion[i] = objetivo[i] = lround(q_cmd[i] / microstep[i]);
    enc_ok[i] = true;
    digitalWrite(PIN_EN[i], LOW);
    habilitado[i] = true;
}
// -------------------------------------------------------------
// ISR del timer de steps (cada 50 us):
// Un microstep ocupa dos llamadas (subida y bajada de STEP).
// Al cambiar de sentido, primero se cambia DIR y se espera una llamada (DRV8825).
void IRAM_ATTR pulso() // En la IRAM: tiempos más estables y robusto ante accesos a la flash.
{
    static bool step_alto[2] = {false, false}; // Steps inicialmente 0

    for (int i = 0; i < 2; ++i) {
        // Bajada de STEP:
        if (step_alto[i]) {
            digitalWrite(PIN_STEP[i], LOW);
            step_alto[i] = false;
            continue;
        }
        if (!habilitado[i]) continue; // driver apagado (EN en alto)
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
        posicion[i] += sentido; // la posición está dada en steps (microsteps)
    }
}
// -------------------------------------------------------------
// Un ciclo del lazo para el eje i. qd_ref = referencia de velocidad, q_enc = lectura del encoder.
void ciclo_eje(int i, double qd_ref, double q_enc)
{
    const double dt = DT_EJECUTOR; // frecuencia de ejecución : 1 kHz
    const double q_min = i == 0 ? Q_MIN_PAN : Q_MIN_TILT; // posición min (pan, tilt)
    const double q_max = i == 0 ? Q_MAX_PAN : Q_MAX_TILT; // posición max (pan, tilt)
    const double qd = qd_cmd[i]; // Copia del ciclo anterior (para calcular la nueva velocidad)

    // Limitador de velocidad:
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

    // Trayectoria comandada (trapecio: exacto con aceleración constante en el tick) y objetivo
    // con la corrección desde el encoder:
    const double e_med = q_cmd[i] - q_enc; // Crece con la carga o la inercia.
    q_cmd[i] += 0.5 * (qd + qd_nueva) * dt;
    qd_cmd[i] = qd_nueva;
    e_lento[i] += (e_med - e_lento[i]) * dt / (TAU_CORRECCION + dt); // Filtro pasabajos del error.
    integral[i] += KI * e_lento[i] * dt;
    integral[i] = constrain(integral[i], -4 * microstep[i], 4 * microstep[i]); // antiwindup
    objetivo[i] = lround((q_cmd[i] + KP * e_lento[i] + integral[i]) / microstep[i]);
}
// -------------------------------------------------------------
// Envía el estado en el instante ahora (antes de avanzar la referencia en este tick).
void enviar_estado(int64_t ahora, uint8_t banderas, const double q_enc[2])
{
    Estado e;
    e.t_estado = ahora;
    e.id = ej.hay_vigente ? ej.vigente.id : 0;
    e.banderas = banderas;
    for (int i = 0; i < 2; ++i) {
        e.q[i] = (float)q_cmd[i];
        e.qd[i] = (float)qd_cmd[i];
        e.q_enc[i] = (float)q_enc[i];
    }
    uint8_t buf[PROTO_MAX];
    Serial2.write(buf, proto_estado_codificar(&e, buf));
}
// -------------------------------------------------------------
// Tarea del lazo (cada 1 ms, en el núcleo 1):
void tarea_lazo(void *)
{
    TickType_t despertar = xTaskGetTickCount(); // Guarda el tick actual.
    const int64_t t0 = esp_timer_get_time();
    int ticks_estado = 0;

    for (;;) {
        vTaskDelayUntil(&despertar, pdMS_TO_TICKS(1)); // Despierta cada 1 ms.
        // Hora del tick redondeada a la grilla de 1 ms que empieza en t0: los t_inicio de los
        // planes (t_estado + latencia, en ms enteros) y sus nodos caen justo en un tick, y el
        // jitter del despertar (us) no corre un nodo al tick siguiente.
        const int64_t ahora = t0 + 1000 * ((esp_timer_get_time() - t0 + 500) / 1000);

        // 1. Planes que llegaron por la UART.
        while (Serial2.available() > 0)
            if (proto_leer(&lector, (uint8_t)Serial2.read()) == PROTO_PLAN) {
                Plan p;
                proto_plan_de(&lector, U_MAX, &p);
                const int margen_ms = (int)floor((p.t_inicio - ahora) / 1000.0) - MARGEN_MIN_MS; // tardío: < 0
                hist_margen[margen_ms < 0 ? 0 : margen_ms >= MARGEN_BINS ? MARGEN_BINS - 1 : margen_ms]++;
                ej_recibir(&ej, &p, ahora);
            }

        // 2. Encoders (los que volvieron se resincronizan) y aceleración que pide el plan vigente.
        for (int i = 0; i < 2; ++i)
            if (!enc_ok[i] && listo[i]) {
                resincronizar(i, crudo_nuevo[i]);
                listo[i] = false;
            }
        const double q_enc[2] = {angulo(0), angulo(1)};
        double u[2];
        uint8_t banderas = (uint8_t)ej_aceleracion(&ej, ahora, qd_cmd, DT_EJECUTOR, u);
        if (!enc_ok[0]) banderas |= ESTADO_SIN_ENC_PAN;
        if (!enc_ok[1]) banderas |= ESTADO_SIN_ENC_TILT;

        // 3. Estado para la Raspberry (x0 del MPC y pose para el EKF).
        if (++ticks_estado >= PERIODO_ESTADO_MS) {
            ticks_estado = 0;
            enviar_estado(ahora, banderas, q_enc);
        }

        // 4. Avanza la referencia de cada eje con la aceleración del plan. ciclo_eje no deja pasar
        // del límite: el eje se queda en él y sale en cuanto el plan pide volver. Un eje sin
        // encoder queda quieto: sin medición no se pueden vigilar sus límites.
        for (int i = 0; i < 2; ++i) {
            if (!enc_ok[i]) continue;
            ciclo_eje(i, qd_cmd[i] + u[i] * DT_EJECUTOR, q_enc[i]);
        }
    }
}
// -------------------------------------------------------------
// Tarea de reconexión (cada 1 s, núcleo 0, baja prioridad): reinicia el bus de cada eje sin
// encoder e intenta leer el AS5600. Fuera del lazo, porque un intento fallido cuesta el timeout
// del bus. Por la consola USB avisa cuando un encoder se pierde o vuelve.
void tarea_salud(void *)
{
    int antes[2] = {-1, -1};
    for (;;) {
        for (int i = 0; i < 2; ++i) {
            if (enc_ok[i] || listo[i]) continue;
            uint16_t v1, v2;
            bus_i2c[i]->end();
            if (bus_i2c[i]->begin(PIN_SDA[i], PIN_SCL[i], 400000)) {
                bus_i2c[i]->setTimeOut(2);
                // Dos lecturas seguidas, para no aceptar un contacto intermitente.
                if (leer_2_bytes(i, AS5600, AS5600_REG_ANG, v1) && leer_2_bytes(i, AS5600, AS5600_REG_ANG, v2)) {
                    crudo_nuevo[i] = v2 & 0x0FFF;
                    listo[i] = true;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
        for (int i = 0; i < 2; ++i)
            if (enc_ok[i] != antes[i]) {
                antes[i] = enc_ok[i];
                Serial.printf("%s: AS5600 %s (SDA=%d, SCL=%d)\n", NOMBRE[i],
                              enc_ok[i] ? "conectado" : "sin respuesta, driver apagado; reintento cada 1 s",
                              PIN_SDA[i], PIN_SCL[i]);
            }
    }
}

// -------------------------------------------------------------
// Guarda en la NVS la pose de cada eje con encoder que quedó quieto 1 s (4 revisiones seguidas,
// cada 250 ms, con menos de 16 cuentas del motor de cambio) lejos de la última guardada (más de
// 256 cuentas = 1/16 de vuelta del motor). Así, al apagar con el eje detenido, el arranque sabe en
// qué vuelta del motor está. Mientras se escribe la flash, el timer de pasos y el lazo se pausan
// unos ms: por eso solo con el eje quieto (lo cumple también un giro de menos de ~2 grados/s).
void guardar_pose()
{
    static int previa[2] = {0, 0}, quieto[2] = {0, 0};
    for (int i = 0; i < 2; ++i) {
        const int c = cuentas_motor[i];
        quieto[i] = enc_ok[i] && abs(c - previa[i]) < 16 ? quieto[i] + 1 : 0;
        previa[i] = c;
        if (quieto[i] >= 4 && abs(c - pose_guardada[i]) > 256) {
            nvs.putInt(i == 0 ? "pose0" : "pose1", c);
            pose_guardada[i] = c;
        }
    }
}
// -------------------------------------------------------------
// Cada 10 s, si llegaron planes, muestra por la consola USB el margen con que llegan (t_inicio -
// llegada, acumulado desde el arranque): planes, tardíos (margen < 0), mínimo, p1 y mediana.
// L mínima recomendada = L actual - p1 (redondeada hacia arriba al ms).
void mostrar_llegadas()
{
    static uint32_t n_antes = 0;
    uint32_t h[MARGEN_BINS], n = 0;
    for (int k = 0; k < MARGEN_BINS; ++k) n += h[k] = hist_margen[k];
    if (n == n_antes) return;
    n_antes = n;
    int minimo = -1, p1 = 0, p50 = 0;
    uint32_t acum = 0, tardios = 0;
    for (int k = 0; k < MARGEN_BINS; ++k) {
        const uint32_t antes = acum;
        acum += h[k];
        if (k < -MARGEN_MIN_MS) tardios += h[k];
        if (minimo < 0 && h[k]) minimo = k;
        if (antes < (n + 99) / 100 && acum >= (n + 99) / 100) p1 = k;
        if (antes < (n + 1) / 2 && acum >= (n + 1) / 2) p50 = k;
    }
    Serial.printf("planes: %u, tardios: %u, margen (ms): min %d, p1 %d, mediana %d\n", (unsigned)n,
                  (unsigned)tardios, minimo + MARGEN_MIN_MS, p1 + MARGEN_MIN_MS, p50 + MARGEN_MIN_MS);
}

} // namespace
// ==========================================================================================
// Setup:
void setup()
{
    // Serial2 (GPIO4/15) es el canal con la Raspberry. Serial (UART0, USB) queda como consola:
    // los mensajes de texto de abajo salen por ahí y no se mezclan con las tramas.
    Serial.begin(BAUDIOS_CONSOLA);
    Serial2.setRxBufferSize(1024);
    Serial2.begin(BAUDIOS, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
    ej_iniciar(&ej, TS_PLAN_US, A_FIN);
    // Pose guardada de cada eje; se descarta si se midió con otro cero (se cambió CERO_ENC).
    nvs.begin("torreta", false);
    for (int i = 0; i < 2; ++i) {
        if (nvs.getInt(i == 0 ? "cero0" : "cero1", -1) == CERO_ENC[i]) {
            pose_guardada[i] = nvs.getInt(i == 0 ? "pose0" : "pose1", 0);
        } else {
            nvs.putInt(i == 0 ? "cero0" : "cero1", CERO_ENC[i]);
            nvs.putInt(i == 0 ? "pose0" : "pose1", 0);
        }
    }
    proto_iniciar(&lector);

    // 0 = PAN, 1 = TILT. EN en HIGH mantiene el driver deshabilitado hasta que su encoder
    // responda (lo enciende resincronizar, desde el lazo).
    for (int i = 0; i < 2; ++i) {
        pinMode(PIN_EN[i], OUTPUT);
        digitalWrite(PIN_EN[i], HIGH);

        // Configura los pines del DRV8825 de este eje.
        for (int pin : {PIN_M0[i], PIN_M1[i], PIN_STEP[i], PIN_DIR[i]}) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }

        // Micropasos (MODE2 está conectado a GND).
        digitalWrite(PIN_M0[i], (MICROPASOS[i] == 2 || MICROPASOS[i] == 8) ? HIGH : LOW);
        digitalWrite(PIN_M1[i], (MICROPASOS[i] == 4 || MICROPASOS[i] == 8) ? HIGH : LOW);

        microstep[i] = 2.0 * M_PI / (PASOS_VUELTA * MICROPASOS[i] * RELACION[i]);
    }
    // Los buses I2C y los AS5600 los abre tarea_salud (PAN usa Wire y TILT usa Wire1): sin
    // encoders la ESP32 igual arranca, envía su estado y reintenta cada 1 s.

    // Timer de 50 us para los pasos, tarea del lazo y tarea de reconexión. Sin ellos no hay
    // firmware: se reinicia la ESP32.
    hw_timer_t *timer = timerBegin(0, 80, true);
    if (timer == nullptr ||
        xTaskCreatePinnedToCore(tarea_lazo, "lazo", 4096, nullptr, configMAX_PRIORITIES - 1, nullptr, 1) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_salud, "salud", 3072, nullptr, 1, nullptr, 0) != pdPASS) {
        Serial.println("Fallo al crear el timer o las tareas: reinicio en 1 s");
        delay(1000);
        esp_restart();
    }
    timerAttachInterrupt(timer, pulso, true);
    timerAlarmWrite(timer, 50, true);
    timerAlarmEnable(timer);
}

// Con prioridad baja (núcleo 1, debajo del lazo): pose a la NVS cada 250 ms y llegadas cada 10 s.
void loop()
{
    for (int k = 0; k < 40; ++k) {
        vTaskDelay(pdMS_TO_TICKS(250));
        guardar_pose();
    }
    mostrar_llegadas();
}
