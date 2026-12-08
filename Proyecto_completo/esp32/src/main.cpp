// main.cpp: firmware de la torreta pan-tilt. Ejecuta los planes de aceleración del MPC de la Raspberry.

// Ideas clave: hay cuatro partes, cada una en su propio hilo de ejecución.
//  - tarea_lazo (núcleo 1, cada 1 ms, la despierta la ISR de pasos): hace todo el control, en este orden:
//      1. lee UART (planes que llegan del MPC),
//      2. lee los encoders y pide la aceleración al ejecutor de planes (plan.h),
//      3. cada 10 ms envía el estado a la Raspberry (protocolo.h),
//      4. avanza la referencia de cada eje y le pide a la ISR dónde debe estar al final del ms siguiente.
//    Al hacerlo todo en la misma tarea no hacen falta queues ni mutex.
//  - pulso (ISR, cada TICK_PASOS_US): genera los pasos de los DRV8825 repartidos de forma pareja
//    dentro de cada ms (pasos.h), y en el borde de cada ms despierta a tarea_lazo. El lazo queda
//    así en fase con los pasos: cada ms tiene siempre los mismos ticks.
//  - tarea_salud (núcleo 0, cada 1 s): reconecta los encoders que se perdieron.
//  - loop (núcleo 1, prioridad baja): guarda la pose en la NVS.
//
// La hora es la de esp_timer (us): es la base de tiempo de todo el lazo (contrato en pi/3_control/mpc.h).
// Los índices de los arreglos de dos elementos son siempre 0 = PAN, 1 = TILT.

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <driver/timer.h>
#include <esp_timer.h>
#include <math.h>

#include "config.h"
#include "pasos.h"
#include "plan.h"
#include "protocolo.h"
#include "correccion_tilt.h"

// Avisa al compilar si no cuadran los límites entre el MPC y el ejecutor:
static_assert(A_LIM >= U_MAX, "el limitador de aceleracion recortaria los planes del MPC");
static_assert(A_FRENADO >= U_MAX, "el freno de los topes actuaria antes que el frenado que planifica el MPC");
static_assert(1000 % TICK_PASOS_US == 0 && TICK_PASOS_US >= 10, "TICK_PASOS_US debe dividir a 1000 (y no bajar de 10 us)");

namespace { // Agrupa los nombres y variables del archivo.
// ==========================================================================================
// Variables:
// -------------------------------------------------------------
// Comunicación I2C:
const uint8_t AS5600 = 0x36; // dirección I2C del AS5600 (misma para ambos ejes)
const uint8_t AS5600_REG_ANG = 0x0C; // registro del chip desde el cual se lee el "RAW_ANGLE"
TwoWire *bus_i2c[2] = {&Wire, &Wire1}; // 2 buses I2C para que no choquen entre sí los sensores
// -------------------------------------------------------------
// Pasos del motor: generador de cada eje (pasos.h). Lo avanza la ISR; las tareas lo tocan solo
// dentro de una sección crítica (mux), para que la ISR no lo vea a medio escribir.
const int32_t TICKS_MS = 1000 / TICK_PASOS_US; // ticks de la ISR por ms (por tramo)
Pasos gen[2];
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool habilitado[2] = {false, false}; // driver de cada eje encendido (lo mira la ISR)
TaskHandle_t lazo = nullptr; // tarea_lazo, a la que la ISR despierta en cada borde de ms
double microstep[2]; // ángulo de un microstep de cada eje (rad), se calcula en setup
// -------------------------------------------------------------
// Encoders: un eje sin encoder queda con su driver apagado. tarea_salud reintenta cada 1 s y deja
// la lectura en crudo_nuevo con listo = true; el lazo resincroniza el eje y lo vuelve a encender.
// Mientras enc_ok es falso, el lazo no toca ese bus (solo tarea_salud).
volatile bool enc_ok[2] = {false, false}, listo[2] = {false, false};
volatile int crudo_nuevo[2];
bool visto[2] = {false, false}; // respondió alguna vez (para saber cómo contar las vueltas)
int fallas[2] = {0, 0}; // lecturas fallidas seguidas
// -------------------------------------------------------------
// Drivers: con nFAULT en bajo (sobrecorriente o sobretemperatura del DRV8825) el eje se apaga; se
// vuelve a encender tras REARME_DRV_MS con nFAULT en alto. Lo maneja solo el lazo.
bool drv_ok[2] = {true, true};
int drv_bajo[2] = {0, 0}, drv_alto[2] = {0, 0}; // ms seguidos con nFAULT en bajo / en alto
// Motores: falso al arrancar (EN en alto, sin corriente). Se encienden con el primer plan y se
// apagan tras APAGADO_SIN_PLAN_MS sin planes. Apagados, la referencia sigue al encoder. Lo maneja
// solo el lazo.
bool motores = false;
int64_t t_ultimo_plan = 0; // us: llegada del último plan aceptado
// -------------------------------------------------------------
// Posición medida de los motores:
int raw_val_previo[2] = {CERO_ENC[0], CERO_ENC[1]}; // última lectura cruda válida (0-4095)
int vueltas[2] = {0, 0}; // vueltas completas del motor desde el cero
volatile int cuentas_motor[2] = {0, 0}; // posición en cuentas del motor desde el cero (la deja angulo)
// -------------------------------------------------------------
// Pose guardada en la NVS (cuentas del motor desde el cero), para saber en qué vuelta del motor
// arranca cada eje: el PAN recorre más de una vuelta del motor (ver guardar_pose).
Preferences nvs;
int pose_guardada[2] = {0, 0};
// -------------------------------------------------------------
// Referencia de cada eje (lo que comanda el MPC) y su corrección desde el encoder:
double q_cmd[2], qd_cmd[2]; // posición (rad) y velocidad (rad/s) comandadas
double e_lento[2]; // error filtrado (pasabajos) para la corrección desde el encoder
double integral[2] = {0, 0}; // error integral para el PI
// -------------------------------------------------------------
// Planes del MPC y tramas de la UART:
Ejecutor ej; // planes del MPC
Lector lector; // tramas que llegan por la UART
// ==========================================================================================
// Funciones:
// -------------------------------------------------------------
// Lectura de 2 bytes por I2C (devuelve false si el sensor no responde):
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
// Apaga el driver del eje i y deja su referencia quieta donde está.
void apagar_eje(int i)
{
    habilitado[i] = false;
    digitalWrite(PIN_EN[i], HIGH);
    portENTER_CRITICAL(&mux);
    pasos_iniciar(&gen[i], gen[i].pos, HIST_PASOS);
    portEXIT_CRITICAL(&mux);
    qd_cmd[i] = 0.0;
}
// -------------------------------------------------------------
// Ángulo del eje i (rad) desde el cero, contando las vueltas del motor. Si la lectura falla se
// repite la última, y tras N_FALLA_ENC fallas seguidas el eje queda sin encoder (driver apagado).
double angulo(int i)
{
    uint16_t value; // lectura cruda del chip: solo valen los 12 bits menos significativos (0-4095)

    // 1. Lectura nueva (solo si el encoder responde) y validación:
    if (enc_ok[i]) {
        bool ok = leer_2_bytes(i, AS5600, AS5600_REG_ANG, value);
        // Salto respecto de la lectura anterior, en escala -2048..2047 (se cuenta la vuelta por el cero):
        if (ok) {
            const int salto = ((value & 0x0FFF) - raw_val_previo[i] + 6144) % 4096 - 2048;
            ok = abs(salto) <= SALTO_MAX_ENC; // se descartan lecturas imposibles
        }
        if (ok) {
            fallas[i] = 0;
            acumular(i, value & 0x0FFF); // 12 bits: 0 a 4095 que indican la posición dentro de la vuelta
        } else if (++fallas[i] >= N_FALLA_ENC) {
            enc_ok[i] = false;
            apagar_eje(i); // fallas seguidas: se da el encoder por perdido y se apaga el eje
        }
    }

    // 2. Posición en cuentas del motor: 4096 por vuelta + posición dentro de la vuelta (0-4095) - cero:
    double cuentas = 4096.0 * vueltas[i] + raw_val_previo[i] - CERO_ENC[i];
    cuentas_motor[i] = (int)cuentas; // sin corregir: es lo que guarda guardar_pose (vuelta del motor)

    // 3. Corrección empírica del encoder del tilt (ver correccion_tilt.h):
    if (i == 1) cuentas -= error_tilt(raw_val_previo[i]);

    // 4. Conversión a radianes del eje: signo, cuentas -> vueltas -> rad, y reducción por la polea:
    return SIGNO_ENC[i] * cuentas * (2.0 * M_PI / 4096.0) / RELACION[i];
}
// -------------------------------------------------------------
// Enciende el driver del eje i con la referencia quieta en la posición medida q (rad). Solo si el
// eje tiene encoder y el driver no está en falla. Con los motores apagados (sin planes) solo deja
// la referencia en q: el driver sigue apagado.
void encender_eje(int i, double q)
{
    if (!enc_ok[i] || !drv_ok[i]) return;
    q_cmd[i] = q;
    qd_cmd[i] = 0.0;
    e_lento[i] = integral[i] = 0.0;
    portENTER_CRITICAL(&mux);
    pasos_iniciar(&gen[i], lround(q_cmd[i] / microstep[i]), HIST_PASOS);
    portEXIT_CRITICAL(&mux);
    if (!motores) return;
    digitalWrite(PIN_EN[i], LOW);
    habilitado[i] = true;
}
// -------------------------------------------------------------
// Vuelta del motor en que arranca el eje i (primera lectura raw_val). Si una sola vuelta deja el eje
// dentro de su recorrido (más MARGEN_VUELTA), es esa: pasa en el tilt, cuyo recorrido (~1,76 rad)
// es menor que una vuelta del motor (2*pi/RELACION = 1,96 rad), así que no depende de la NVS (que
// queda corrida si el eje se movió apagado, p. ej. el tilt cayendo al tope). Si no (el pan recorre
// ~2 vueltas del motor), la más cercana a la pose guardada en la NVS.
const double MARGEN_VUELTA = 0.05; // rad: (1,96 - 1,76) / 2 = 0,10 como máximo para que sea única
int vuelta_inicial(int i, int raw_val)
{
    const int por_nvs = (int)lround((pose_guardada[i] - ((double)raw_val - CERO_ENC[i])) / 4096.0);
    const double q_min = (i == 0 ? Q_MIN_PAN : Q_MIN_TILT) - MARGEN_VUELTA;
    const double q_max = (i == 0 ? Q_MAX_PAN : Q_MAX_TILT) + MARGEN_VUELTA;
    int elegida = por_nvs, validas = 0;
    for (int v = por_nvs - 3; v <= por_nvs + 3; ++v) {
        double cuentas = 4096.0 * v + raw_val - CERO_ENC[i];
        if (i == 1) cuentas -= error_tilt(raw_val);
        const double q = SIGNO_ENC[i] * cuentas * (2.0 * M_PI / 4096.0) / RELACION[i];
        if (q >= q_min && q <= q_max) {
            elegida = v;
            validas++;
        }
    }
    return validas == 1 ? elegida : por_nvs;
}
// -------------------------------------------------------------
// Pedido de CERO desde el dashboard (PROTOCOLO_CERO): la torreta está puesta a mano cerca de (0, 0).
// La vuelta del motor del eje i pasa a ser la que deja su pose más cerca de 0: basta con que el eje
// esté a menos de media vuelta del motor del cero (pan: 45 grados; tilt: 56). CERO_ENC no cambia.
// La pose nueva la guarda guardar_pose en la NVS al quedar quieta 1 s.
void fijar_vuelta_cero(int i)
{
    if (!enc_ok[i]) return;
    vueltas[i] = -(int)lround((double)(raw_val_previo[i] - CERO_ENC[i]) / 4096.0);
}
// -------------------------------------------------------------
// El encoder del eje i volvió con la lectura cruda raw_val: la referencia arranca quieta en la
// posición medida y el driver se enciende (si no está en falla).
void resincronizar(int i, int raw_val)
{
    if (visto[i]) {
        acumular(i, raw_val); // volvió: el driver estaba apagado, sigue desde la última lectura
    } else {
        // Primera lectura: la vuelta del motor más cercana a la pose guardada (el eje no se movió
        // más de media vuelta del motor desde que se guardó; sin pose guardada, desde el cero).
        raw_val_previo[i] = raw_val;
        vueltas[i] = vuelta_inicial(i, raw_val);
        visto[i] = true;
    }
    fallas[i] = 0;
    enc_ok[i] = true;
    encender_eje(i, angulo(i));
}
// -------------------------------------------------------------
// Vigila el nFAULT del driver del eje i (cada 1 ms). q_enc: posición medida, para rearmar.
void vigilar_driver(int i, double q_enc)
{
    if (digitalRead(PIN_FAULT[i]) == LOW) {
        drv_alto[i] = 0;
        if (drv_ok[i] && ++drv_bajo[i] >= N_FALLA_DRV) {
            drv_ok[i] = false;
            apagar_eje(i);
        }
    } else {
        drv_bajo[i] = 0;
        if (!drv_ok[i] && ++drv_alto[i] >= REARME_DRV_MS) {
            drv_ok[i] = true;
            encender_eje(i, q_enc);
        }
    }
}
// -------------------------------------------------------------
// ISR del timer de pasos (cada TICK_PASOS_US), registrada con el driver de timers del IDF para
// poder despertar a tarea_lazo sin esperar al tick de FreeRTOS. Un paso ocupa dos llamadas
// (subida y bajada de STEP) y un cambio de sentido una más: primero DIR, y el paso en la
// siguiente (el DRV8825 pide 650 ns entre DIR y STEP). La referencia de cada eje avanza en
// todas las llamadas (pasos.h), aunque el paso tenga que esperar. Los pines se escriben por
// registro (todos están por debajo del GPIO32): es más rápido que digitalWrite.
inline void IRAM_ATTR pin(int p, bool alto)
{
    if (alto) GPIO.out_w1ts = 1UL << p;
    else GPIO.out_w1tc = 1UL << p;
}

bool IRAM_ATTR pulso(void *) // En la IRAM: tiempos más estables y robusto ante accesos a la flash.
{
    static bool step_alto[2] = {false, false};
    static bool dir_alto[2] = {false, false}; // nivel actual de cada DIR (arranca en LOW)
    static int32_t tick = 0; // tick dentro del ms
    const bool borde = ++tick >= TICKS_MS;
    if (borde) tick = 0;

    portENTER_CRITICAL_ISR(&mux);
    for (int i = 0; i < 2; ++i) {
        const bool bajar = step_alto[i];
        if (bajar) { // bajada de STEP
            pin(PIN_STEP[i], false);
            step_alto[i] = false;
        }
        if (!habilitado[i]) continue; // driver apagado (EN en alto)
        if (borde) pasos_tramo(&gen[i], TICKS_MS);
        const int sentido = pasos_tick(&gen[i]);
        if (bajar || sentido == 0) continue;

        // Cambio de sentido:
        const bool nivel = sentido * SIGNO_DIR[i] > 0;
        if (dir_alto[i] != nivel) {
            pin(PIN_DIR[i], nivel);
            dir_alto[i] = nivel;
            continue;
        }
        // Subida de STEP:
        pin(PIN_STEP[i], true);
        step_alto[i] = true;
        pasos_dado(&gen[i], sentido);
    }
    portEXIT_CRITICAL_ISR(&mux);

    // En el borde del ms despierta al lazo (si tiene más prioridad que la tarea interrumpida,
    // se cambia a él al salir de la ISR).
    BaseType_t cambiar = pdFALSE;
    if (borde && lazo != nullptr) vTaskNotifyGiveFromISR(lazo, &cambiar);
    return cambiar == pdTRUE;
}
// -------------------------------------------------------------
// Un ciclo del lazo para el eje i. qd_ref = referencia de velocidad, q_enc = lectura del encoder.
void ciclo_eje(int i, double qd_ref, double q_enc)
{
    const double dt = DT_EJECUTOR; // periodo del lazo: 1 kHz
    const double q_min = i == 0 ? Q_MIN_PAN : Q_MIN_TILT; // posición mínima del eje (pan, tilt)
    const double q_max = i == 0 ? Q_MAX_PAN : Q_MAX_TILT; // posición máxima del eje (pan, tilt)
    const double qd = qd_cmd[i]; // velocidad del ciclo anterior (para calcular la nueva)

    // 1. Limitadores de velocidad y de aceleración:
    qd_ref = constrain(qd_ref, -QD_MAX, QD_MAX);
    const double dqd_max = A_LIM * dt; // cuánto puede cambiar la velocidad en un ciclo (aceleración máxima integrada)
    double qd_nueva = qd + constrain(qd_ref - qd, -dqd_max, dqd_max); // la velocidad nueva no se aleja más de dqd_max de qd

    // 2. Límites de recorrido:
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

    // 3. Trayectoria comandada (doble integrador: aceleración -> velocidad -> posición):
    const double e_med = q_cmd[i] - q_enc; // error medido: crece con la carga o la inercia
    q_cmd[i] += 0.5 * (qd + qd_nueva) * dt; // regla del trapecio: exacta con aceleración constante en el ciclo
    qd_cmd[i] = qd_nueva;

    // 4. Corrección desde el encoder (PI sobre el error filtrado) y pedido a la ISR (micropasos):
    e_lento[i] += (e_med - e_lento[i]) * dt / (TAU_CORRECCION + dt); // filtro pasabajos del error
    integral[i] += KI * e_lento[i] * dt;
    integral[i] = constrain(integral[i], -4 * microstep[i], 4 * microstep[i]); // antiwindup
    // La ISR toma el pedido en el próximo borde de ms y llega a él en el borde siguiente: se pide
    // la referencia adelantada 1 ms (a velocidad constante). Así, cuando el lazo lee el encoder en
    // el próximo ciclo, el motor está donde iba q_cmd de este ciclo, como antes (e_med no cambia).
    const double x = (q_cmd[i] + KP * e_lento[i] + integral[i]) / microstep[i];
    portENTER_CRITICAL(&mux);
    pasos_pedir(&gen[i], x + qd_cmd[i] * dt / microstep[i]);
    portEXIT_CRITICAL(&mux);
}
// -------------------------------------------------------------
// Envía el estado en el instante "ahora".
void enviar_estado(int64_t ahora, uint8_t flags, const double q_enc[2])
{
    Estado e;
    e.t_estado = ahora;
    e.id = ej.hay_plan_actual ? ej.plan_actual.id : 0;
    e.flags = flags;
    for (int i = 0; i < 2; ++i) {
        e.q[i] = (float)q_cmd[i];
        e.qd[i] = (float)qd_cmd[i];
        e.q_enc[i] = (float)q_enc[i];
    }
    uint8_t buf[PROTOCOLO_LARGO_MAX];
    Serial2.write(buf, protocolo_codificar_estado(&e, buf));
}
// ==========================================================================================
// Tareas:
// -------------------------------------------------------------
// Tarea del lazo (cada 1 ms, en el núcleo 1). Hace todo el control, en el orden descrito arriba:
void tarea_lazo(void *)
{
    // La ISR despierta al lazo en cada borde de ms: t0 es el primero, así la grilla de abajo
    // queda en fase con los bordes.
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const int64_t t0 = esp_timer_get_time();
    int ticks_estado = 0;
    int64_t t_tick_previo = t0;
    bool primero = true;

    for (;;) {
        // Espera el borde de ms (el primero ya llegó). Toma de a un borde: si un ciclo se pasó un
        // poco de 1 ms, los bordes pendientes se procesan seguidos y q_cmd no se atrasa del plan
        // (mientras, la ISR siguió a la misma velocidad: pasos.h).
        if (!primero) ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(10));
        primero = false;
        // Tick atrasado (el bus I2C se trabó, p. ej.): la ISR siguió un par de ms a la misma
        // velocidad y después detuvo la referencia, así que el motor quedó detenido lejos de
        // q_cmd. Recuperarlo de golpe sería un tramo de 1 ms con todo lo atrasado, sin rampa, que
        // el motor no sigue: se descartan los bordes pendientes y cada eje se retoma quieto desde
        // el encoder (abajo) y vuelve a acelerar con el limitador.
        const int64_t t_tick = esp_timer_get_time();
        const bool atrasado = t_tick - t_tick_previo > ATRASO_MAX_US;
        t_tick_previo = t_tick;
        if (atrasado) ulTaskNotifyTake(pdTRUE, 0);
        // Hora del tick redondeada a la grilla de 1 ms que empieza en t0: los t_inicio de los
        // planes (t_estado + latencia, en ms enteros) y sus nodos caen justo en un tick, y el
        // jitter del despertar (us) no corre un nodo al tick siguiente.
        const int64_t ahora = t0 + 1000 * ((esp_timer_get_time() - t0 + 500) / 1000);

        // 1. Planes que llegaron por la UART:
        bool plan_nuevo = false;
        while (Serial2.available() > 0) {
            const int tipo = protocolo_leer(&lector, (uint8_t)Serial2.read());
            if (tipo == PROTOCOLO_PLAN) {
                Plan p;
                protocolo_decodificar_plan(&lector, U_MAX, &p);
                if (ejecutor_recibir(&ej, &p, ahora)) plan_nuevo = true;
            } else if (tipo == PROTOCOLO_CERO && !motores) {
                // Solo con los motores apagados: con el eje en movimiento, el salto de una vuelta
                // en la pose rompería el plan. Apagados, la referencia sigue al encoder (paso 4).
                const uint8_t ejes = protocolo_decodificar_cero(&lector);
                if (ejes & CERO_PAN) fijar_vuelta_cero(0);
                if (ejes & CERO_TILT) fijar_vuelta_cero(1);
            }
        }

        // 2. Encoders (los que volvieron se resincronizan) y aceleración que pide el plan vigente:
        for (int i = 0; i < 2; ++i)
            if (!enc_ok[i] && listo[i]) {
                resincronizar(i, crudo_nuevo[i]);
                listo[i] = false;
            }
        const double q_enc[2] = {angulo(0), angulo(1)};
        // Motores: se encienden con el primer plan aceptado y se apagan si dejan de llegar planes.
        if (plan_nuevo) t_ultimo_plan = ahora;
        if (plan_nuevo && !motores) {
            motores = true;
            for (int i = 0; i < 2; ++i) encender_eje(i, q_enc[i]);
        } else if (motores && ahora - t_ultimo_plan > 1000LL * APAGADO_SIN_PLAN_MS) {
            motores = false;
            for (int i = 0; i < 2; ++i) apagar_eje(i);
        }
        for (int i = 0; i < 2; ++i) {
            if (atrasado && habilitado[i]) encender_eje(i, q_enc[i]);
            vigilar_driver(i, q_enc[i]);
        }
        double u[2];
        uint8_t flags = (uint8_t)ejecutor_aceleracion(&ej, ahora, qd_cmd, DT_EJECUTOR, u);
        if (!enc_ok[0]) flags |= ESTADO_SIN_ENC_PAN;
        if (!enc_ok[1]) flags |= ESTADO_SIN_ENC_TILT;
        if (!drv_ok[0]) flags |= ESTADO_FALLA_DRV_PAN;
        if (!drv_ok[1]) flags |= ESTADO_FALLA_DRV_TILT;
        if (!motores) flags |= ESTADO_MOTORES_APAGADOS;

        // 3. Estado para la Raspberry (x0 del MPC y pose para el EKF), cada PERIODO_ESTADO_MS:
        if (++ticks_estado >= PERIODO_ESTADO_MS) {
            ticks_estado = 0;
            enviar_estado(ahora, flags, q_enc);
        }

        // 4. Avanza la referencia de cada eje con la aceleración del plan. ciclo_eje no deja pasar
        // del límite: el eje se queda en él y sale en cuanto el plan pide volver. Un eje sin
        // encoder queda quieto: sin medición no se pueden vigilar sus límites. Uno con el driver en
        // falla también: su referencia se retoma desde el encoder al rearmarlo.
        // Con los motores apagados el eje se mueve libre (el tilt puede caer): la referencia sigue al
        // encoder, para que el MPC parta de la pose real y el eje se encienda sin saltos.
        for (int i = 0; i < 2; ++i) {
            if (!enc_ok[i] || !drv_ok[i]) continue;
            if (!motores) {
                q_cmd[i] = q_enc[i];
                qd_cmd[i] = 0.0;
                continue;
            }
            ciclo_eje(i, qd_cmd[i] + u[i] * DT_EJECUTOR, q_enc[i]);
        }
    }
}
// -------------------------------------------------------------
// Tarea de salud (cada 1 s, núcleo 0, baja prioridad): reinicia el bus de cada eje sin
// encoder e intenta leer el AS5600. Fuera del lazo, porque un intento fallido cuesta el timeout
// del bus. Si un encoder se pierde o vuelve, o un driver entra en falla o sale de ella, la
// Raspberry lo ve en los flags del estado (ESTADO_SIN_ENC_* y ESTADO_FALLA_DRV_*).
void tarea_salud(void *)
{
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
    }
}
// ==========================================================================================
// Función de loop:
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

} // namespace
// ==========================================================================================
// Setup:
void setup()
{
    // Serial2 (GPIO4/15) es el único canal de comunicación: es el que va a la Raspberry.
    Serial2.setRxBufferSize(1024);
    Serial2.begin(BAUDIOS, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
    ejecutor_iniciar(&ej, TS_PLAN_US, A_FIN);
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
    protocolo_iniciar(&lector);

    // 0 = PAN, 1 = TILT. EN en HIGH mantiene el driver deshabilitado hasta que su encoder
    // responda y llegue el primer plan del MPC (lo enciende el lazo).
    for (int i = 0; i < 2; ++i) {
        pinMode(PIN_EN[i], OUTPUT);
        digitalWrite(PIN_EN[i], HIGH);

        // Pines del DRV8825 de este eje (los micropasos van fijos en la PCB). nFAULT es de drenador
        // abierto: con pull-up interno, por si la PCB no lo tiene.
        for (int pin : {PIN_STEP[i], PIN_DIR[i]}) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }
        pinMode(PIN_FAULT[i], INPUT_PULLUP);

        microstep[i] = 2.0 * M_PI / (PASOS_VUELTA * MICROPASOS * RELACION[i]);
    }
    // Los buses I2C y los AS5600 los abre tarea_salud (PAN usa Wire y TILT usa Wire1): sin
    // encoders la ESP32 igual arranca, envía su estado y reintenta cada 1 s.

    // Tarea del lazo, tarea de reconexión y timer de pasos (grupo 0, timer 0, a 1 MHz: 80 MHz /
    // 80). La ISR se instala desde acá (núcleo 1), así que corre en el mismo núcleo que el lazo.
    // Sin ellos no hay firmware: se reinicia la ESP32.
    for (int i = 0; i < 2; ++i) pasos_iniciar(&gen[i], 0, HIST_PASOS);
    timer_config_t cfg = {};
    cfg.alarm_en = TIMER_ALARM_EN;
    cfg.counter_en = TIMER_PAUSE;
    cfg.intr_type = TIMER_INTR_LEVEL;
    cfg.counter_dir = TIMER_COUNT_UP;
    cfg.auto_reload = TIMER_AUTORELOAD_EN;
    cfg.divider = 80;
    if (xTaskCreatePinnedToCore(tarea_lazo, "lazo", 4096, nullptr, configMAX_PRIORITIES - 1, &lazo, 1) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_salud, "salud", 3072, nullptr, 1, nullptr, 0) != pdPASS ||
        timer_init(TIMER_GROUP_0, TIMER_0, &cfg) != ESP_OK ||
        timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0) != ESP_OK ||
        timer_set_alarm_value(TIMER_GROUP_0, TIMER_0, TICK_PASOS_US) != ESP_OK ||
        timer_enable_intr(TIMER_GROUP_0, TIMER_0) != ESP_OK ||
        timer_isr_callback_add(TIMER_GROUP_0, TIMER_0, pulso, nullptr, 0) != ESP_OK ||
        timer_start(TIMER_GROUP_0, TIMER_0) != ESP_OK) {
        delay(1000);
        esp_restart();
    }
}
// ==========================================================================================
// Loop:
// Con prioridad baja (núcleo 1, debajo del lazo): guarda la pose en la NVS cada 250 ms.
void loop()
{
    vTaskDelay(pdMS_TO_TICKS(250));
    guardar_pose();
}
