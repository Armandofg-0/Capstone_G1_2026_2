// ============================================================
//  Calibración del PI del lazo interno (corrección desde el encoder)
// ============================================================
//  Reproduce el lazo de Proyecto_completo/esp32/src/main.cpp tal cual: ISR de pasos cada
//  TICK_PASOS_US con el mismo generador (pasos.h del firmware, incluido desde allá: ver
//  platformio.ini), que despierta a la tarea del lazo en cada borde de ms (1 kHz), angulo() con el descarte de saltos y la corrección del tilt, y
//  ciclo_eje() con sus limitadores y el PI:
//      e_lento += (e_med - e_lento) * dt / (TAU + dt)       e_med = q_cmd - q_enc
//      integral = constrain(integral + KI * e_lento * dt, ±AW micropasos)
//      objetivo = (q_cmd + KP * e_lento + integral) / microstep   (pedido a la ISR: + qd_cmd * dt)
//  La única diferencia es la referencia: en vez de los planes del MPC, el eje sigue perfiles
//  trapezoidales conocidos (velocidad de crucero y aceleración dadas), y KP, KI, TAU y AW se
//  cambian en tiempo de ejecución.
//
//  Un ENSAYO (un candidato KP/KI/TAU/AW a una velocidad):
//    traslado al extremo inferior (lo) -> espera previa -> IDA lo->hi a la velocidad dada ->
//    asentamiento -> VUELTA hi->lo -> asentamiento.
//  Se mide e = q_cmd - q_enc (lo que el PI intenta llevar a cero) en la ida y en la vuelta, con
//  su asentamiento. Con eso, el costo J de cada sentido (mrad):
//      J = rms_mov + W_PICO * pico_mov + W_ASENT * rms_asent + W_SOBREPASO * sobrepaso + W_FINAL * |e_final|
//  y J del ensayo = promedio de los dos sentidos (infinito si el eje se desbocó).
//
//  Un CANDIDATO se ensaya a todas las velocidades de la lista. Cada J se divide por el de la base
//  (KP = KI = 0, sin corrección) a la misma velocidad: jrel < 1 es mejor que sin PI. El costo del
//  candidato es  0.5 * (peor jrel + jrel promedio): premia lo que funciona bien a TODAS las
//  velocidades, no solo en promedio. La base tiene costo 1.
//
//  ANTES DE EMPEZAR: dejar la torreta cerca de (0, 0) al encender la ESP32. La vuelta del motor en
//  que está cada eje se deduce del cero (CERO_ENC), así que el eje tiene que estar a menos de media
//  vuelta del motor del cero (pan: ±56°, tilt: ±45°). Desde ahí las vueltas se siguen siempre,
//  también con los drivers apagados.
//
//  Comandos (una línea, termina con Enter; eje = 0/pan o 1/tilt):
//    g <eje>                barrido en grilla: lista kp x lista ki (con tau y aw actuales)
//    a <eje> [kp ki]        búsqueda automática (patrón en escala log) desde kp ki, o desde el
//                           mejor ya medido, o desde el firmware (KP, KI)
//    x <eje> <kp> <ki> [tau] [aw]       un candidato a todas las velocidades
//    u <eje> <kp> <ki> <vel> [tau] [aw] un solo ensayo (una velocidad), para mirar la respuesta
//    z <eje>                lleva el eje al centro del ensayo
//    s <param> <valores>    cambia un parámetro (p para verlos) y borra lo medido:
//                           vel, acel, kp, ki (listas), tau, aw, centro <eje> <q>, amp <eje> <q>,
//                           vtras, previo, asent, final (ms), banda (micropasos), inest (rad), decim
//    p                      parámetros    i  estado de encoders y drivers    c  borra lo medido
//    d                      apaga los drivers    h  ayuda
//    q                      (durante una prueba) aborta
//
//  Formato (una línea por registro, campos separados por comas; errores en mrad):
//    INICIO,<comando>,<millis>  /  FIN,<comando>,<ok|abort>  /  ABORT,<motivo>  /  LISTO
//    CFG,<eje>,<relacion>,<rad_micropaso>,<cero_enc>,<q_min>,<q_max>
//    PARAM,<nombre>,<valores...>
//    E,<n>,<eje>,<kp>,<ki>,<tau>,<aw>,<vel>,<acel>          empieza el ensayo n
//    B,<seg>,<etiqueta>,<eje>,<dir>,<medir>,<q_fin>,<vel>,<acel>,<dur_ms>   empieza un segmento
//        (traslado, previo, mov, asent, centro)
//    M,<seg>,<k>,<fase>,<q_cmd>,<q_enc>,<qd_cmd>,<e_lento>,<integral>,<objetivo>,<posicion>
//        muestra del eje ensayado (cada decim ms). k = ms desde el inicio del segmento. q_cmd,
//        q_enc, e_lento e integral en urad; qd_cmd en mrad/s; objetivo y posicion en micropasos.
//        fase: 0 previo, 1 acel, 2 crucero, 3 decel, 4 asentamiento, 5 traslado
//    R,<n>,<eje>,<dir>,<estado>,<rms_mov>,<pico_mov>,<desfase_cru>,<std_cru>,<rms_asent>,
//        <sobrepaso>,<t_asent_ms>,<e_final>,<J>      resultado de un sentido del ensayo n
//        desfase_cru: error medio en la 2a mitad del crucero (> 0: el encoder va atrasado)
//        sobrepaso: cuánto se pasa el eje tras detenerse; t_asent: último instante fuera de la banda
//    S,<eje>,<kp>,<ki>,<tau>,<aw>,<vel>,<J>,<J_base>,<jrel>   un candidato a una velocidad
//    C,<eje>,<kp>,<ki>,<tau>,<aw>,<costo>,<peor>,<media>,<origen>   resultado del candidato
//        (origen: medido o memoria)
//    IT,<eje>,<iter>,<kp>,<ki>,<factor>,<costo>              una iteración de la búsqueda
//    REP,<eje>,<kp>,<ki>,<tau>,<aw>,<costo_1>,<costo_2>      repetición del mejor (ruido)
//    MEJOR,<eje>,<kp>,<ki>,<tau>,<aw>,<costo>
//    MEJOR_V,<eje>,<vel>,<kp>,<ki>,<jrel>                    el mejor a cada velocidad
//    # ...                                                   texto para leer
//
//  IMPORTANTE: 0 = PAN, 1 = TILT. El eje que no se ensaya se queda quieto con el PI del firmware.
// ============================================================
#include <Arduino.h>
#include <Wire.h>
#include <driver/timer.h>
#include <esp_timer.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "correccion_tilt.h"
#include "pasos.h" // el del firmware (Proyecto_completo/esp32/src)

// ------------------------------------------------------------
// Configuración de la torreta (= Proyecto_completo/esp32/src/config.h y parametros.h)
// ------------------------------------------------------------
static const int PIN_SDA[2] = {21, 33};
static const int PIN_SCL[2] = {22, 32};
static const int PIN_STEP[2] = {17, 26};
static const int PIN_DIR[2] = {16, 25};
static const int PIN_EN[2] = {18, 13};
static const int PIN_FAULT[2] = {23, 27};

static const int SIGNO_DIR[2] = {-1, -1};
static const int SIGNO_ENC[2] = {-1, -1};
static const int CERO_ENC[2] = {762, 2091};
#define MICROPASOS 8
static const double RELACION[2] = {3.2, 4.0};
#define PASOS_VUELTA 200.0

static const double Q_MIN[2] = {-2.0272, -0.5274};
static const double Q_MAX[2] = {2.0392, 0.8800};
#define MARGEN_LIMITE 0.05
#define QD_MAX 2.0
#define U_MAX 100.0
#define DT_EJECUTOR 0.001
#define A_LIM 120.0
#define A_FRENADO U_MAX

#define N_FALLA_ENC 10
#define SALTO_MAX_ENC 400
#define ATRASO_MAX_US 5000
#define TICK_PASOS_US 20 // = config.h del firmware
#define HIST_PASOS 0.25  // = config.h del firmware
#define N_FALLA_DRV 3

// PI del firmware: punto de partida y referencia para comparar.
#define TAU_CORRECCION 0.05
#define KP 0.1
#define KI 2
#define AW_MICROPASOS 4 // antiwindup: constrain(integral, ±4 * microstep)

// ------------------------------------------------------------
// Parámetros de las pruebas (se cambian con "s"; estos son los de partida)
// ------------------------------------------------------------
const uint32_t BAUDIOS_USB = 921600;
#define MAX_VEL 8
#define MAX_LISTA 12

double velocidades[MAX_VEL] = {0.25, 0.5, 1.0, 2.0}; // rad/s del eje (tope QD_MAX)
int n_vel = 4;
double acel = 50.0;                                  // rad/s^2 de los perfiles (tope A_LIM)
double kp_lista[MAX_LISTA] = {0, 0.1, 0.25, 0.5, 1.0};
int n_kp = 5;
double ki_lista[MAX_LISTA] = {0, 2, 5, 10, 20};
int n_ki = 5;
double tau_prueba = TAU_CORRECCION;                  // s
double aw_prueba = AW_MICROPASOS;                    // micropasos
double centro[2] = {0.0, 0.18};                      // rad: centro del recorrido de cada eje
double amplitud[2] = {1.5, 0.8};                     // rad: recorrido de la ida y la vuelta
double vel_traslado = 0.5;                           // rad/s
uint32_t t_previo_ms = 500;                          // espera antes de la ida
uint32_t t_asent_ms = 700;                           // asentamiento tras cada movimiento
uint32_t t_final_ms = 200;                           // ventana final del asentamiento (error final)
double banda_micropasos = 1.5;                       // banda del tiempo de asentamiento
double e_inestable = 0.15;                           // rad: con más error el eje se dio por desbocado
int decim = 2;                                       // muestras M cada decim ms (0: sin muestras)

// Costo de un sentido (mrad) y normalización
const double W_PICO = 0.25, W_ASENT = 0.5, W_SOBREPASO = 0.5, W_FINAL = 0.5;
const double J_MIN = 0.3; // mrad: piso del J de la base (no dividir por casi cero)

// Búsqueda automática: patrón en escala log sobre (kp, ki)
const double F_INI = 2.0, F_MIN = 1.12;
const int N_ITER_MAX = 15;
const double KP_MIN_AUTO = 0.02, KP_MAX_AUTO = 4.0, KI_MIN_AUTO = 0.2, KI_MAX_AUTO = 300.0;

// ------------------------------------------------------------
namespace {
const uint8_t AS5600 = 0x36, AS5600_REG_ANG = 0x0C;
TwoWire *bus_i2c[2] = {&Wire, &Wire1};
const char *NOMBRE[2] = {"PAN", "TILT"};

struct Ganancias {
    double kp, ki, tau, aw;
};

// ---------------- Estado del lazo (lo maneja tarea_lazo)
// Generador de pasos de cada eje (pasos.h): lo avanza la ISR; las tareas lo tocan con mux.
const int32_t TICKS_MS = 1000 / TICK_PASOS_US;
Pasos gen[2];
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t lazo = nullptr; // tarea_lazo, a la que la ISR despierta en cada borde de ms
long objetivo[2] = {0, 0}; // referencia corregida redondeada (micropasos), solo para el registro
volatile bool habilitado[2] = {false, false};
double microstep[2];

volatile bool enc_ok[2] = {false, false};
bool visto[2] = {false, false};
int fallas[2] = {0, 0};
int raw_val_previo[2] = {CERO_ENC[0], CERO_ENC[1]};
int vueltas[2] = {0, 0};
volatile double q_med[2] = {0, 0}; // última posición medida (para info)

double q_cmd[2] = {0, 0}, qd_cmd[2] = {0, 0};
double e_lento[2] = {0, 0}, integral[2] = {0, 0};
Ganancias gan[2] = {{KP, KI, TAU_CORRECCION, AW_MICROPASOS}, {KP, KI, TAU_CORRECCION, AW_MICROPASOS}};

// ---------------- Pedidos de loop() a tarea_lazo (se atienden al inicio de un tick)
volatile bool req_iniciar = true; // primera lectura de los encoders
volatile bool req_encender = false, req_apagar = false;
volatile bool req_resync[2] = {false, false}, req_gan[2] = {false, false};
Ganancias gan_nueva[2];
volatile bool drivers_on = false;
volatile bool falla_enc = false, falla_drv = false;
volatile uint32_t n_trabado = 0, n_resync_inestable = 0;

// ---------------- Segmentos: loop() arma uno y tarea_lazo lo ejecuta
enum { SEG_ESPERA, SEG_MOVER };
enum { F_PREVIO = 0, F_ACEL = 1, F_CRUCERO = 2, F_DECEL = 3, F_ASENT = 4, F_TRASLADO = 5 };
struct Segmento {
    int tipo, eje, dir, fase;
    bool medir;
    double q_fin, vel, acel;
    uint32_t dur_ms;
    uint16_t id;
};
Segmento seg;
volatile bool seg_activo = false, seg_cancelar = false, seg_inestable = false;
uint16_t n_seg = 0;

// Métricas de un sentido (las acumula tarea_lazo mientras el segmento tiene medir = true)
struct Metricas {
    uint32_t n_mov, n_cru, n_as, n_fin, t_fuera;
    double s2_mov, pico_mov, s_cru, s2_cru, s2_as, sobrepaso, s_fin;
};
Metricas met;

// Muestras hacia loop() (las imprime fuera del lazo)
struct Muestra {
    uint16_t seg, k;
    int8_t fase;
    int32_t q_cmd, q_enc, qd, e_lento, integral, objetivo, posicion;
};
QueueHandle_t cola = nullptr;
volatile uint32_t muestras_perdidas = 0;

// ---------------- Estado de loop()
bool abortado = false;
const char *motivo = "";
uint32_t n_ensayo = 0;

// ==========================================================================================
// Lazo (copiado de Proyecto_completo/esp32/src/main.cpp salvo los pedidos y la referencia)
// ==========================================================================================
bool leer_2_bytes(int i, uint8_t direction, uint8_t reg, uint16_t &value)
{
    bus_i2c[i]->beginTransmission(direction);
    bus_i2c[i]->write(reg);
    if (bus_i2c[i]->endTransmission(false) != 0) return false;
    if (bus_i2c[i]->requestFrom(direction, (uint8_t)2) != 2) return false;
    value = (uint16_t)(bus_i2c[i]->read() << 8);
    value |= (uint16_t)bus_i2c[i]->read();
    return true;
}

void acumular(int i, int raw_val)
{
    const int delta = raw_val - raw_val_previo[i];
    if (delta > 2048) vueltas[i]--;
    else if (delta < -2048) vueltas[i]++;
    raw_val_previo[i] = raw_val;
}

void apagar_eje(int i)
{
    habilitado[i] = false;
    digitalWrite(PIN_EN[i], HIGH);
    portENTER_CRITICAL(&mux);
    pasos_iniciar(&gen[i], gen[i].pos, HIST_PASOS);
    objetivo[i] = gen[i].pos;
    portEXIT_CRITICAL(&mux);
    qd_cmd[i] = 0.0;
}

double angulo(int i)
{
    uint16_t value;
    if (enc_ok[i]) {
        bool ok = leer_2_bytes(i, AS5600, AS5600_REG_ANG, value);
        if (ok) {
            const int salto = ((value & 0x0FFF) - raw_val_previo[i] + 6144) % 4096 - 2048;
            ok = abs(salto) <= SALTO_MAX_ENC;
        }
        if (ok) {
            fallas[i] = 0;
            acumular(i, value & 0x0FFF);
        } else if (++fallas[i] >= N_FALLA_ENC) {
            enc_ok[i] = false;
            falla_enc = true;
            apagar_eje(i);
        }
    }
    double cuentas = 4096.0 * vueltas[i] + raw_val_previo[i] - CERO_ENC[i];
    if (i == 1) cuentas -= error_tilt(raw_val_previo[i]);
    return SIGNO_ENC[i] * cuentas * (2.0 * M_PI / 4096.0) / RELACION[i];
}

void encender_eje(int i, double q)
{
    if (!enc_ok[i]) return;
    q_cmd[i] = q;
    qd_cmd[i] = 0.0;
    e_lento[i] = integral[i] = 0.0;
    objetivo[i] = lround(q_cmd[i] / microstep[i]);
    portENTER_CRITICAL(&mux);
    pasos_iniciar(&gen[i], objetivo[i], HIST_PASOS);
    portEXIT_CRITICAL(&mux);
    digitalWrite(PIN_EN[i], LOW);
    habilitado[i] = true;
}

// Lectura inicial del encoder i (o reconexión). La primera vez, la vuelta del motor más cercana
// al cero; después, sigue desde la última lectura.
void iniciar_encoder(int i)
{
    uint16_t v1, v2;
    if (!leer_2_bytes(i, AS5600, AS5600_REG_ANG, v1) || !leer_2_bytes(i, AS5600, AS5600_REG_ANG, v2)) {
        enc_ok[i] = false;
        return;
    }
    const int raw = v2 & 0x0FFF;
    if (visto[i]) {
        acumular(i, raw);
    } else {
        raw_val_previo[i] = raw;
        vueltas[i] = (int)lround(-((double)raw - CERO_ENC[i]) / 4096.0);
        visto[i] = true;
    }
    fallas[i] = 0;
    enc_ok[i] = true;
}

// = ISR de pasos del firmware (pulso en Proyecto_completo/esp32/src/main.cpp).
inline void IRAM_ATTR pin(int p, bool alto)
{
    if (alto) GPIO.out_w1ts = 1UL << p;
    else GPIO.out_w1tc = 1UL << p;
}

bool IRAM_ATTR pulso(void *)
{
    static bool step_alto[2] = {false, false};
    static bool dir_alto[2] = {false, false};
    static int32_t tick = 0;
    const bool borde = ++tick >= TICKS_MS;
    if (borde) tick = 0;

    portENTER_CRITICAL_ISR(&mux);
    for (int i = 0; i < 2; ++i) {
        const bool bajar = step_alto[i];
        if (bajar) {
            pin(PIN_STEP[i], false);
            step_alto[i] = false;
        }
        if (!habilitado[i]) continue;
        if (borde) pasos_tramo(&gen[i], TICKS_MS);
        const int sentido = pasos_tick(&gen[i]);
        if (bajar || sentido == 0) continue;
        const bool nivel = sentido * SIGNO_DIR[i] > 0;
        if (dir_alto[i] != nivel) {
            pin(PIN_DIR[i], nivel);
            dir_alto[i] = nivel;
            continue;
        }
        pin(PIN_STEP[i], true);
        step_alto[i] = true;
        pasos_dado(&gen[i], sentido);
    }
    portEXIT_CRITICAL_ISR(&mux);

    BaseType_t cambiar = pdFALSE;
    if (borde && lazo != nullptr) vTaskNotifyGiveFromISR(lazo, &cambiar);
    return cambiar == pdTRUE;
}

// = ciclo_eje del firmware, con las ganancias de gan[i] en vez de las macros KP, KI, TAU y AW.
void ciclo_eje(int i, double qd_ref, double q_enc)
{
    const double dt = DT_EJECUTOR;
    const double q_min = Q_MIN[i], q_max = Q_MAX[i];
    const double qd = qd_cmd[i];

    qd_ref = constrain(qd_ref, -QD_MAX, QD_MAX);
    const double dqd_max = A_LIM * dt;
    double qd_nueva = qd + constrain(qd_ref - qd, -dqd_max, dqd_max);

    const double dist_hasta_max = q_max - MARGEN_LIMITE - max(q_enc, q_cmd[i]);
    const double dist_hasta_min = min(q_enc, q_cmd[i]) - (q_min + MARGEN_LIMITE);
    const double dqd_frenado = A_FRENADO * dt;
    const double dist_frenado = qd_nueva * qd_nueva / (2.0 * A_FRENADO);
    if (qd_nueva > 0.0 && qd_nueva * dt + dist_frenado >= dist_hasta_max) {
        qd_nueva = qd > dqd_frenado ? qd - dqd_frenado : 0.0;
        if (qd_nueva * dt > dist_hasta_max) qd_nueva = dist_hasta_max > 0.0 ? dist_hasta_max / dt : 0.0;
    } else if (qd_nueva < 0.0 && -qd_nueva * dt + dist_frenado >= dist_hasta_min) {
        qd_nueva = qd < -dqd_frenado ? qd + dqd_frenado : 0.0;
        if (-qd_nueva * dt > dist_hasta_min) qd_nueva = dist_hasta_min > 0.0 ? -dist_hasta_min / dt : 0.0;
    }

    const double e_med = q_cmd[i] - q_enc;
    q_cmd[i] += 0.5 * (qd + qd_nueva) * dt;
    qd_cmd[i] = qd_nueva;

    const Ganancias &g = gan[i];
    e_lento[i] += (e_med - e_lento[i]) * dt / (g.tau + dt);
    integral[i] += g.ki * e_lento[i] * dt;
    integral[i] = constrain(integral[i], -g.aw * microstep[i], g.aw * microstep[i]);
    const double x = (q_cmd[i] + g.kp * e_lento[i] + integral[i]) / microstep[i];
    objetivo[i] = lround(x);
    portENTER_CRITICAL(&mux);
    pasos_pedir(&gen[i], x + qd_cmd[i] * dt / microstep[i]); // adelantado 1 ms, como el firmware
    portEXIT_CRITICAL(&mux);
}

// ---------------- Perfil trapezoidal del segmento MOVER (lo calcula el lazo al empezarlo)
struct Perfil {
    double s, A, V, Ta, Tc, T;
} pf;

void iniciar_perfil(double q0, double q_fin, double vel, double a)
{
    const double D = q_fin - q0;
    pf.s = D >= 0 ? 1.0 : -1.0;
    pf.A = a;
    const double d = fabs(D);
    if (d < 1e-9) {
        pf.V = pf.Ta = pf.Tc = pf.T = 0.0;
        return;
    }
    pf.V = min(vel, sqrt(d * a)); // perfil triangular si no alcanza la velocidad de crucero
    pf.Ta = pf.V / a;
    pf.Tc = (d - pf.V * pf.Ta) / pf.V;
    pf.T = 2.0 * pf.Ta + pf.Tc;
}

// Velocidad del perfil en t (s desde el inicio). Lineal por tramos: la regla del trapecio de
// ciclo_eje la integra exacta, así que q_cmd termina en q_fin.
double v_perfil(double t)
{
    double v;
    if (t <= 0.0 || t >= pf.T) v = 0.0;
    else if (t < pf.Ta) v = pf.A * t;
    else if (t < pf.Ta + pf.Tc) v = pf.V;
    else v = pf.V - pf.A * (t - pf.Ta - pf.Tc);
    return pf.s * max(v, 0.0);
}

int fase_perfil(double t)
{
    if (t < pf.Ta) return F_ACEL;
    if (t < pf.Ta + pf.Tc) return F_CRUCERO;
    return F_DECEL;
}

// ---------------- Tarea del lazo (cada 1 ms, núcleo 1, prioridad máxima)
void tarea_lazo(void *)
{
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // primer borde de ms (lo da la ISR)
    int64_t t_tick_previo = esp_timer_get_time();
    bool primero = true;
    int drv_bajo[2] = {0, 0};
    bool seg_iniciado = false;
    uint32_t seg_k = 0;
    const double dt = DT_EJECUTOR;

    for (;;) {
        // Como el firmware: de a un borde de ms; atrasado, se descartan los pendientes.
        if (!primero) ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(10));
        primero = false;
        const int64_t t_tick = esp_timer_get_time();
        const bool atrasado = t_tick - t_tick_previo > ATRASO_MAX_US;
        t_tick_previo = t_tick;
        if (atrasado) ulTaskNotifyTake(pdTRUE, 0);

        // 1. Pedidos de loop()
        if (req_iniciar) {
            for (int i = 0; i < 2; ++i) iniciar_encoder(i);
            req_iniciar = false;
        }
        if (req_apagar) {
            for (int i = 0; i < 2; ++i) apagar_eje(i);
            drivers_on = false;
            req_apagar = false;
        }
        if (req_encender) {
            falla_enc = falla_drv = false;
            for (int i = 0; i < 2; ++i) {
                if (!enc_ok[i]) { // reinicia el bus (como tarea_salud del firmware) y reintenta
                    bus_i2c[i]->end();
                    bus_i2c[i]->begin(PIN_SDA[i], PIN_SCL[i], 400000);
                    bus_i2c[i]->setTimeOut(2);
                    iniciar_encoder(i);
                }
                if (enc_ok[i]) encender_eje(i, angulo(i));
                drv_bajo[i] = 0;
            }
            drivers_on = true;
            req_encender = false;
        }
        for (int i = 0; i < 2; ++i)
            if (req_gan[i]) {
                gan[i] = gan_nueva[i];
                req_gan[i] = false;
            }

        // 2. Encoders, resincronización y vigilancia
        double q_enc[2];
        for (int i = 0; i < 2; ++i) {
            q_enc[i] = angulo(i);
            q_med[i] = q_enc[i];
        }
        for (int i = 0; i < 2; ++i) {
            if (req_resync[i]) {
                if (habilitado[i]) encender_eje(i, q_enc[i]);
                req_resync[i] = false;
            }
            if (atrasado && habilitado[i]) {
                encender_eje(i, q_enc[i]);
                n_trabado++;
            }
            if (habilitado[i]) {
                drv_bajo[i] = digitalRead(PIN_FAULT[i]) == LOW ? drv_bajo[i] + 1 : 0;
                if (drv_bajo[i] >= N_FALLA_DRV) {
                    falla_drv = true;
                    apagar_eje(i);
                }
            }
        }

        // 3. Referencia de velocidad: el eje del segmento sigue el perfil; los demás frenan con
        // "acel" hasta quedar quietos (también el ensayado si se abortó en pleno movimiento).
        double qd_ref[2];
        for (int i = 0; i < 2; ++i) qd_ref[i] = qd_cmd[i] - constrain(qd_cmd[i], -acel * dt, acel * dt);

        const bool activo = seg_activo && !seg_cancelar;
        if (seg_activo && seg_cancelar) {
            seg_activo = false;
            seg_iniciado = false;
        }
        int fase = -1;
        const int ie = seg.eje;
        if (activo) {
            if (!seg_iniciado) {
                seg_k = 0;
                if (seg.tipo == SEG_MOVER) iniciar_perfil(q_cmd[ie], seg.q_fin, seg.vel, seg.acel);
                seg_iniciado = true;
            }
            if (seg.tipo == SEG_MOVER) {
                qd_ref[ie] = v_perfil((seg_k + 1) * dt);
                fase = seg.fase == F_TRASLADO ? F_TRASLADO : fase_perfil(seg_k * dt);
            } else {
                qd_ref[ie] = 0.0;
                fase = seg.fase;
            }
        }

        // 4. Error que ve el PI (antes de avanzar) y ciclo de cada eje
        const double e = q_cmd[ie] - q_enc[ie];
        const double qcmd_prev = q_cmd[ie], qd_prev = qd_cmd[ie];
        for (int i = 0; i < 2; ++i)
            if (habilitado[i]) ciclo_eje(i, qd_ref[i], q_enc[i]);

        // 5. Desbocado: el error pasó de e_inestable. Se retoma quieto desde el encoder.
        for (int i = 0; i < 2; ++i)
            if (habilitado[i] && fabs(q_cmd[i] - q_enc[i]) > e_inestable) {
                encender_eje(i, q_enc[i]);
                n_resync_inestable++;
                if (activo && i == ie) seg_inestable = true;
            }

        if (!activo) continue;

        // 6. Métricas del sentido en curso
        if (seg.medir) {
            if (seg.tipo == SEG_MOVER) {
                met.n_mov++;
                met.s2_mov += e * e;
                met.pico_mov = max(met.pico_mov, fabs(e));
                const double t = seg_k * dt;
                if (fase == F_CRUCERO && t >= pf.Ta + 0.5 * pf.Tc) {
                    met.n_cru++;
                    met.s_cru += e;
                    met.s2_cru += e * e;
                }
            } else {
                met.n_as++;
                met.s2_as += e * e;
                met.sobrepaso = max(met.sobrepaso, -seg.dir * e);
                if (fabs(e) > banda_micropasos * microstep[ie]) met.t_fuera = seg_k + 1;
                if (seg_k + t_final_ms >= seg.dur_ms) {
                    met.n_fin++;
                    met.s_fin += e;
                }
            }
        }

        // 7. Muestra para el registro
        if (decim > 0 && seg_k % decim == 0) {
            Muestra m;
            m.seg = seg.id;
            m.k = (uint16_t)min(seg_k, (uint32_t)65535);
            m.fase = (int8_t)fase;
            m.q_cmd = lround(qcmd_prev * 1e6);
            m.q_enc = lround(q_enc[ie] * 1e6);
            m.qd = lround(qd_prev * 1e3);
            m.e_lento = lround(e_lento[ie] * 1e6);
            m.integral = lround(integral[ie] * 1e6);
            m.objetivo = objetivo[ie];
            portENTER_CRITICAL(&mux);
            m.posicion = gen[ie].pos;
            portEXIT_CRITICAL(&mux);
            if (xQueueSend(cola, &m, 0) != pdTRUE) muestras_perdidas++;
        }

        // 8. Fin del segmento
        seg_k++;
        const bool fin = seg_inestable || (seg.tipo == SEG_MOVER ? seg_k * dt >= pf.T : seg_k >= seg.dur_ms);
        if (fin) {
            seg_iniciado = false;
            seg_activo = false;
        }
    }
}

// ==========================================================================================
// loop(): comandos, secuencia de los ensayos y registro
// ==========================================================================================
void imprimir_muestras()
{
    Muestra m;
    while (xQueueReceive(cola, &m, 0) == pdTRUE)
        Serial.printf("M,%u,%u,%d,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n", m.seg, m.k, m.fase, (long)m.q_cmd, (long)m.q_enc,
                      (long)m.qd, (long)m.e_lento, (long)m.integral, (long)m.objetivo, (long)m.posicion);
}

// Mientras corre una prueba: imprime muestras, atiende 'q' y las fallas.
void servicio()
{
    imprimir_muestras();
    while (Serial.available())
        if (Serial.read() == 'q') {
            abortado = true;
            motivo = "pedido por la consola";
        }
    if (falla_drv && !abortado) {
        abortado = true;
        motivo = "nFAULT de un DRV8825";
    }
    if (falla_enc && !abortado) {
        abortado = true;
        motivo = "se perdió un encoder";
    }
}

void esperar_pedido(volatile bool &req)
{
    while (req) {
        servicio();
        vTaskDelay(1);
    }
}

const char *etiqueta(int fase)
{
    switch (fase) {
        case F_PREVIO: return "previo";
        case F_ASENT: return "asent";
        case F_TRASLADO: return "traslado";
        default: return "mov";
    }
}

// Ejecuta un segmento y espera que termine. false si se abortó o el eje se desbocó.
bool correr(int tipo, int eje, int fase, int dir, bool medir, double q_fin, double vel, double a, uint32_t dur_ms)
{
    if (abortado) return false;
    Segmento s;
    s.tipo = tipo;
    s.eje = eje;
    s.fase = fase;
    s.dir = dir;
    s.medir = medir;
    s.q_fin = q_fin;
    s.vel = vel;
    s.acel = a;
    s.dur_ms = dur_ms;
    s.id = ++n_seg;
    Serial.printf("B,%u,%s,%d,%d,%d,%.5f,%.4f,%.2f,%lu\n", s.id, etiqueta(fase), eje, dir, medir ? 1 : 0,
                  tipo == SEG_MOVER ? q_fin : NAN, vel, a, (unsigned long)dur_ms);
    seg = s;
    seg_inestable = false;
    seg_cancelar = false;
    seg_activo = true;
    while (seg_activo) {
        servicio();
        if (abortado) seg_cancelar = true;
        vTaskDelay(1);
    }
    seg_cancelar = false;
    servicio();
    return !abortado && !seg_inestable;
}

bool mover(int eje, int fase, int dir, bool medir, double q_fin, double vel)
{
    return correr(SEG_MOVER, eje, fase, dir, medir, q_fin, vel, acel, 0);
}

bool esperar(int eje, int fase, int dir, bool medir, uint32_t ms)
{
    return correr(SEG_ESPERA, eje, fase, dir, medir, NAN, 0, 0, ms);
}

bool encender()
{
    if (!drivers_on) {
        req_encender = true;
        esperar_pedido(req_encender);
        vTaskDelay(pdMS_TO_TICKS(100));
        for (int i = 0; i < 2; ++i)
            Serial.printf("# %s: %s, q = %.2f grados\n", NOMBRE[i], enc_ok[i] ? "encoder OK" : "SIN ENCODER",
                          q_med[i] * 180.0 / M_PI);
    }
    return true;
}

void aplicar_ganancias(int eje, const Ganancias &g)
{
    gan_nueva[eje] = g;
    req_gan[eje] = true;
    esperar_pedido(req_gan[eje]);
}

void resincronizar(int eje)
{
    req_resync[eje] = true;
    esperar_pedido(req_resync[eje]);
}

double lo_de(int eje) { return centro[eje] - 0.5 * amplitud[eje]; }
double hi_de(int eje) { return centro[eje] + 0.5 * amplitud[eje]; }

// El recorrido del ensayo queda lejos de los topes (el frenado de ciclo_eje no debe intervenir).
bool recorrido_valido(int eje)
{
    const double m = MARGEN_LIMITE + 0.05;
    return lo_de(eje) >= Q_MIN[eje] + m && hi_de(eje) <= Q_MAX[eje] - m && amplitud[eje] > 0.05;
}

bool preparar(int eje)
{
    encender();
    if (!enc_ok[eje]) {
        abortado = true;
        motivo = "el eje no tiene encoder";
        return false;
    }
    if (!recorrido_valido(eje)) {
        abortado = true;
        motivo = "el recorrido (centro, amp) se acerca demasiado a los topes";
        return false;
    }
    const double q = q_med[eje];
    if (q < Q_MIN[eje] + MARGEN_LIMITE || q > Q_MAX[eje] - MARGEN_LIMITE) {
        abortado = true;
        motivo = "el eje está fuera de su recorrido (¿lejos de (0, 0) al encender la ESP32?)";
        return false;
    }
    return true;
}

// ---------------- Un ensayo: ida y vuelta a una velocidad
struct Resultado {
    bool ok;
    double rms_mov, pico_mov, desfase_cru, std_cru, rms_as, sobrepaso, t_as, e_fin, J;
};

Resultado derivar(const Metricas &m, int dir, bool ok)
{
    Resultado r;
    r.ok = ok;
    const double k = 1e3; // rad -> mrad
    r.rms_mov = m.n_mov ? k * sqrt(m.s2_mov / m.n_mov) : NAN;
    r.pico_mov = k * m.pico_mov;
    if (m.n_cru) {
        const double media = m.s_cru / m.n_cru;
        r.desfase_cru = k * dir * media;
        r.std_cru = k * sqrt(max(m.s2_cru / m.n_cru - media * media, 0.0));
    } else {
        r.desfase_cru = r.std_cru = NAN; // perfil triangular: sin crucero
    }
    r.rms_as = m.n_as ? k * sqrt(m.s2_as / m.n_as) : NAN;
    r.sobrepaso = k * m.sobrepaso;
    r.t_as = m.t_fuera;
    r.e_fin = m.n_fin ? k * m.s_fin / m.n_fin : NAN;
    if (ok)
        r.J = r.rms_mov + W_PICO * r.pico_mov + W_ASENT * r.rms_as + W_SOBREPASO * r.sobrepaso +
              W_FINAL * fabs(r.e_fin);
    else
        r.J = INFINITY;
    return r;
}

// Ensaya g a la velocidad vel. J = promedio de la ida y la vuelta (infinito si se desbocó).
// false solo si se abortó.
bool ensayo(int eje, const Ganancias &g, double vel, double &J)
{
    J = INFINITY;
    if (!preparar(eje)) return false;
    const uint32_t n = ++n_ensayo;
    Serial.printf("E,%lu,%d,%.4f,%.4f,%.4f,%.2f,%.4f,%.2f\n", (unsigned long)n, eje, g.kp, g.ki, g.tau, g.aw, vel,
                  acel);
    aplicar_ganancias(eje, g);
    resincronizar(eje); // integral y filtro en cero, referencia quieta donde está el eje
    const double lo = lo_de(eje), hi = hi_de(eje);
    bool ok = mover(eje, F_TRASLADO, 0, false, lo, vel_traslado) && esperar(eje, F_PREVIO, 0, false, t_previo_ms);
    if (abortado) return false;
    if (!ok) { // se desbocó ya en el traslado
        Serial.printf("R,%lu,%d,0,inestable,nan,nan,nan,nan,nan,nan,nan,nan,inf\n", (unsigned long)n, eje);
        return true;
    }
    double suma = 0.0;
    for (int dir : {1, -1}) {
        memset(&met, 0, sizeof(met));
        ok = mover(eje, F_ACEL, dir, true, dir > 0 ? hi : lo, vel);
        if (ok) ok = esperar(eje, F_ASENT, dir, true, t_asent_ms);
        if (abortado) return false;
        const Resultado r = derivar(met, dir, ok);
        Serial.printf("R,%lu,%d,%d,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.0f,%.4f,%.4f\n", (unsigned long)n, eje, dir,
                      ok ? "ok" : "inestable", r.rms_mov, r.pico_mov, r.desfase_cru, r.std_cru, r.rms_as, r.sobrepaso,
                      r.t_as, r.e_fin, r.J);
        if (!ok) {
            Serial.printf("# %s kp=%.3f ki=%.3f v=%.2f: se desbocó (error > %.3f rad)\n", NOMBRE[eje], g.kp, g.ki, vel,
                          e_inestable);
            return true;
        }
        suma += r.J;
    }
    J = 0.5 * suma;
    return true;
}

// ---------------- Candidatos y memoria de lo medido
struct Entrada {
    int eje;
    float kp, ki, tau, aw;
    float costo, peor, media;
    float jrel[MAX_VEL];
};
#define MAX_MEMORIA 200
Entrada memoria[MAX_MEMORIA];
int n_memoria = 0;
double J_base[2][MAX_VEL];
bool base_ok[2] = {false, false};

bool igual(double a, double b) { return fabs(a - b) <= 1e-6 * max(1.0, fabs(a)); }

bool es_base(const Ganancias &g) { return g.kp == 0.0 && g.ki == 0.0; }

Entrada *buscar(int eje, const Ganancias &g)
{
    for (int k = 0; k < n_memoria; ++k) {
        Entrada &m = memoria[k];
        if (m.eje != eje || !igual(m.kp, g.kp) || !igual(m.ki, g.ki)) continue;
        if (es_base(g) || (igual(m.tau, g.tau) && igual(m.aw, g.aw))) return &m; // sin PI no importan tau ni aw
    }
    return nullptr;
}

void borrar_memoria()
{
    n_memoria = 0;
    base_ok[0] = base_ok[1] = false;
}

void imprimir_c(int eje, const Entrada &m, const char *origen)
{
    Serial.printf("C,%d,%.4f,%.4f,%.4f,%.2f,%.4f,%.4f,%.4f,%s\n", eje, m.kp, m.ki, m.tau, m.aw, m.costo, m.peor,
                  m.media, origen);
}

// Ensaya g a todas las velocidades. Con usar_memoria, lo ya medido no se repite. false si se abortó.
bool evaluar(int eje, const Ganancias &g, Entrada &out, bool usar_memoria = true)
{
    if (usar_memoria) {
        const Entrada *m = buscar(eje, g);
        if (m) {
            out = *m;
            imprimir_c(eje, out, "memoria");
            return true;
        }
    }
    const bool base = es_base(g);
    if (!base && !base_ok[eje]) { // primero la base, para normalizar
        Entrada eb;
        if (!evaluar(eje, Ganancias{0, 0, g.tau, g.aw}, eb)) return false;
    }
    Serial.printf("# %s: candidato kp=%.4f ki=%.4f tau=%.4f aw=%.2f%s\n", NOMBRE[eje], g.kp, g.ki, g.tau, g.aw,
                  base ? " (base, sin PI)" : "");
    double J[MAX_VEL];
    for (int v = 0; v < n_vel; ++v)
        if (!ensayo(eje, g, velocidades[v], J[v])) return false;
    if (base) {
        for (int v = 0; v < n_vel; ++v) J_base[eje][v] = isfinite(J[v]) ? max(J[v], J_MIN) : J_MIN;
        base_ok[eje] = true;
    }
    out.eje = eje;
    out.kp = g.kp;
    out.ki = g.ki;
    out.tau = g.tau;
    out.aw = g.aw;
    double peor = 0.0, suma = 0.0;
    for (int v = 0; v < n_vel; ++v) {
        const double jr = J[v] / J_base[eje][v];
        out.jrel[v] = jr;
        peor = max(peor, jr);
        suma += jr;
        Serial.printf("S,%d,%.4f,%.4f,%.4f,%.2f,%.4f,%.4f,%.4f,%.4f\n", eje, g.kp, g.ki, g.tau, g.aw, velocidades[v],
                      J[v], J_base[eje][v], jr);
    }
    out.peor = peor;
    out.media = suma / n_vel;
    out.costo = 0.5 * (out.peor + out.media);
    imprimir_c(eje, out, "medido");
    Serial.printf("# -> costo %.3f (peor %.3f, media %.3f; base = 1)\n", out.costo, out.peor, out.media);
    if (usar_memoria && n_memoria < MAX_MEMORIA) memoria[n_memoria++] = out;
    return true;
}

// Mejor candidato medido del eje (con tau y aw dados, o cualquiera si cualquiera = true).
const Entrada *mejor_medido(int eje, bool cualquiera = false)
{
    const Entrada *b = nullptr;
    for (int k = 0; k < n_memoria; ++k) {
        const Entrada &m = memoria[k];
        if (m.eje != eje) continue;
        if (!cualquiera && !(igual(m.tau, tau_prueba) && igual(m.aw, aw_prueba)) && !(m.kp == 0 && m.ki == 0))
            continue;
        if (!b || m.costo < b->costo) b = &m;
    }
    return b;
}

void informar_mejor(int eje)
{
    const Entrada *b = mejor_medido(eje);
    if (!b) return;
    Serial.printf("MEJOR,%d,%.4f,%.4f,%.4f,%.2f,%.4f\n", eje, b->kp, b->ki, b->tau, b->aw, b->costo);
    Serial.printf("# MEJOR %s: kp=%.4f ki=%.4f tau=%.4f aw=%.2f -> costo %.3f\n", NOMBRE[eje], b->kp, b->ki, b->tau,
                  b->aw, b->costo);
    for (int v = 0; v < n_vel; ++v) {
        const Entrada *bv = nullptr;
        for (int k = 0; k < n_memoria; ++k)
            if (memoria[k].eje == eje && (!bv || memoria[k].jrel[v] < bv->jrel[v])) bv = &memoria[k];
        if (bv)
            Serial.printf("MEJOR_V,%d,%.4f,%.4f,%.4f,%.4f\n", eje, velocidades[v], bv->kp, bv->ki, bv->jrel[v]);
        Serial.printf("#   v=%.2f rad/s: el mejor es %s (jrel %.3f); el mejor global da jrel %.3f\n", velocidades[v],
                      bv ? (bv == b ? "el mismo" : "otro") : "-", bv ? bv->jrel[v] : NAN, b->jrel[v]);
    }
    const Entrada *fw = buscar(eje, Ganancias{KP, KI, TAU_CORRECCION, AW_MICROPASOS});
    if (fw) Serial.printf("# firmware actual (KP=%.3f KI=%.3f): costo %.3f\n", (double)KP, (double)KI, fw->costo);
}

void volver_al_centro(int eje)
{
    if (abortado || !drivers_on || !habilitado[eje]) return;
    aplicar_ganancias(eje, Ganancias{KP, KI, TAU_CORRECCION, AW_MICROPASOS});
    mover(eje, F_TRASLADO, 0, false, centro[eje], vel_traslado);
}

// ---------------- Pruebas
void prueba_grilla(int eje)
{
    Serial.printf("# grilla %s: %d x %d candidatos x %d velocidades (tau=%.4f aw=%.2f)\n", NOMBRE[eje], n_kp, n_ki,
                  n_vel, tau_prueba, aw_prueba);
    Entrada m;
    if (!evaluar(eje, Ganancias{0, 0, tau_prueba, aw_prueba}, m)) return;
    for (int a = 0; a < n_kp; ++a)
        for (int b = 0; b < n_ki; ++b)
            if (!evaluar(eje, Ganancias{kp_lista[a], ki_lista[b], tau_prueba, aw_prueba}, m)) return;

    Serial.println("# costo (relativo a sin PI, < 1 es mejor). Filas kp, columnas ki:");
    Serial.print("#   kp \\ ki ");
    for (int b = 0; b < n_ki; ++b) Serial.printf("%8.3f", ki_lista[b]);
    Serial.println();
    for (int a = 0; a < n_kp; ++a) {
        Serial.printf("#   %8.3f ", kp_lista[a]);
        for (int b = 0; b < n_ki; ++b) {
            const Entrada *e = buscar(eje, Ganancias{kp_lista[a], ki_lista[b], tau_prueba, aw_prueba});
            Serial.printf("%8.3f", e ? e->costo : NAN);
        }
        Serial.println();
    }
    informar_mejor(eje);
    volver_al_centro(eje);
}

double redondear(double x) // 3 cifras significativas: los candidatos repetidos se reconocen
{
    if (x <= 0) return 0;
    const double p = pow(10.0, floor(log10(x)) - 2);
    return round(x / p) * p;
}

void prueba_auto(int eje, double kp0, double ki0)
{
    if (kp0 < 0) { // sin punto de partida: el mejor medido con PI, o el firmware
        const Entrada *b = mejor_medido(eje);
        kp0 = b && b->kp > 0 ? b->kp : KP;
        ki0 = b && b->ki > 0 ? b->ki : KI;
    }
    double kp = redondear(constrain(kp0, KP_MIN_AUTO, KP_MAX_AUTO));
    double ki = redondear(constrain(ki0, KI_MIN_AUTO, KI_MAX_AUTO));
    double f = F_INI;
    Serial.printf("# búsqueda %s desde kp=%.4f ki=%.4f (tau=%.4f aw=%.2f), factor %.2f -> %.2f\n", NOMBRE[eje], kp, ki,
                  tau_prueba, aw_prueba, F_INI, F_MIN);
    Entrada c;
    if (!evaluar(eje, Ganancias{kp, ki, tau_prueba, aw_prueba}, c)) return;
    for (int it = 1; it <= N_ITER_MAX && f >= F_MIN; ++it) {
        Entrada mejor = c;
        for (int a = -1; a <= 1; ++a)
            for (int b = -1; b <= 1; ++b) {
                if (a == 0 && b == 0) continue;
                const Ganancias g{redondear(constrain(kp * pow(f, a), KP_MIN_AUTO, KP_MAX_AUTO)),
                                  redondear(constrain(ki * pow(f, b), KI_MIN_AUTO, KI_MAX_AUTO)), tau_prueba,
                                  aw_prueba};
                Entrada e;
                if (!evaluar(eje, g, e)) return;
                if (e.costo < mejor.costo) mejor = e;
            }
        if (igual(mejor.kp, kp) && igual(mejor.ki, ki)) {
            f = sqrt(f); // el centro sigue siendo el mejor: se achica el paso
        } else {
            kp = mejor.kp;
            ki = mejor.ki;
            c = mejor;
        }
        Serial.printf("IT,%d,%d,%.4f,%.4f,%.4f,%.4f\n", eje, it, kp, ki, f, c.costo);
        Serial.printf("# iteración %d: kp=%.4f ki=%.4f costo %.3f (factor %.3f)\n", it, kp, ki, c.costo, f);
    }
    // Repetición del mejor (cuánto ruido tiene el costo) y comparación con el firmware.
    Entrada r;
    if (!evaluar(eje, Ganancias{kp, ki, tau_prueba, aw_prueba}, r, false)) return;
    Serial.printf("REP,%d,%.4f,%.4f,%.4f,%.2f,%.4f,%.4f\n", eje, kp, ki, tau_prueba, aw_prueba, c.costo, r.costo);
    Serial.printf("# repetición del mejor: costo %.3f la primera vez, %.3f ahora\n", c.costo, r.costo);
    Entrada fw;
    if (!evaluar(eje, Ganancias{KP, KI, TAU_CORRECCION, AW_MICROPASOS}, fw)) return;
    informar_mejor(eje);
    volver_al_centro(eje);
}

void prueba_candidato(int eje, const Ganancias &g)
{
    Entrada m;
    if (evaluar(eje, g, m)) volver_al_centro(eje);
}

void prueba_unica(int eje, const Ganancias &g, double vel)
{
    double J;
    if (ensayo(eje, g, vel, J)) {
        Serial.printf("# J = %.3f mrad\n", J);
        volver_al_centro(eje);
    }
}

void prueba_centro(int eje)
{
    if (!preparar(eje)) return;
    volver_al_centro(eje);
}

// ---------------- Consola
void imprimir_cfg()
{
    for (int i = 0; i < 2; ++i)
        Serial.printf("CFG,%d,%.4f,%.9f,%d,%.4f,%.4f\n", i, RELACION[i], microstep[i], CERO_ENC[i], Q_MIN[i], Q_MAX[i]);
}

void imprimir_lista(const char *nombre, const double *v, int n)
{
    Serial.printf("PARAM,%s", nombre);
    for (int k = 0; k < n; ++k) Serial.printf(",%.4f", v[k]);
    Serial.println();
}

void imprimir_param()
{
    imprimir_lista("vel", velocidades, n_vel);
    imprimir_lista("kp", kp_lista, n_kp);
    imprimir_lista("ki", ki_lista, n_ki);
    Serial.printf("PARAM,acel,%.2f\nPARAM,tau,%.4f\nPARAM,aw,%.2f\n", acel, tau_prueba, aw_prueba);
    Serial.printf("PARAM,centro,%.4f,%.4f\nPARAM,amp,%.4f,%.4f\nPARAM,vtras,%.3f\n", centro[0], centro[1], amplitud[0],
                  amplitud[1], vel_traslado);
    Serial.printf("PARAM,previo,%lu\nPARAM,asent,%lu\nPARAM,final,%lu\n", (unsigned long)t_previo_ms,
                  (unsigned long)t_asent_ms, (unsigned long)t_final_ms);
    Serial.printf("PARAM,banda,%.2f\nPARAM,inest,%.4f\nPARAM,decim,%d\n", banda_micropasos, e_inestable, decim);
    Serial.printf("PARAM,costo,%.3f,%.3f,%.3f,%.3f,%.3f\n", W_PICO, W_ASENT, W_SOBREPASO, W_FINAL, J_MIN);
    Serial.printf("PARAM,firmware,%.4f,%.4f,%.4f,%.2f\n", (double)KP, (double)KI, (double)TAU_CORRECCION,
                  (double)AW_MICROPASOS);
    for (int i = 0; i < 2; ++i)
        Serial.printf("# %s: recorrido del ensayo %.3f a %.3f rad%s\n", NOMBRE[i], lo_de(i), hi_de(i),
                      recorrido_valido(i) ? "" : "  <- DEMASIADO CERCA DE LOS TOPES");
}

void info()
{
    for (int i = 0; i < 2; ++i)
        Serial.printf("# %s: %s, q = %.2f grados, driver %s, kp=%.4f ki=%.4f tau=%.4f aw=%.2f\n", NOMBRE[i],
                      enc_ok[i] ? "encoder OK" : "SIN ENCODER", q_med[i] * 180.0 / M_PI,
                      habilitado[i] ? "encendido" : "apagado", gan[i].kp, gan[i].ki, gan[i].tau, gan[i].aw);
    Serial.printf("# ticks atrasados: %lu, retomas por desboque: %lu, muestras perdidas: %lu, memoria: %d candidatos\n",
                  (unsigned long)n_trabado, (unsigned long)n_resync_inestable, (unsigned long)muestras_perdidas,
                  n_memoria);
}

void ayuda()
{
    Serial.println("# comandos: g <eje> grilla | a <eje> [kp ki] busqueda | x <eje> kp ki [tau aw] candidato | "
                   "u <eje> kp ki vel [tau aw] ensayo | z <eje> al centro | s <param> <valores> | p parametros | "
                   "i info | c borrar memoria | d apagar drivers | q abortar");
    Serial.println("LISTO");
}

int leer_eje(const char *t)
{
    if (!t) return -1;
    if (!strcmp(t, "0") || !strcasecmp(t, "pan")) return 0;
    if (!strcmp(t, "1") || !strcasecmp(t, "tilt")) return 1;
    return -1;
}

// Lee hasta max números de los tokens restantes (strtok). Devuelve cuántos.
int leer_numeros(double *v, int max_n)
{
    int n = 0;
    for (char *t = strtok(nullptr, " ,\t"); t && n < max_n; t = strtok(nullptr, " ,\t")) v[n++] = atof(t);
    return n;
}

bool cambiar_param(char *nombre)
{
    double v[MAX_LISTA];
    if (!nombre) return false;
    const int n = leer_numeros(v, MAX_LISTA);
    if (n == 0) return false;
    if (!strcmp(nombre, "vel")) {
        for (int k = 0; k < n; ++k)
            if (v[k] <= 0 || v[k] > QD_MAX) return false;
        n_vel = min(n, MAX_VEL);
        memcpy(velocidades, v, n_vel * sizeof(double));
    } else if (!strcmp(nombre, "kp") || !strcmp(nombre, "ki")) {
        for (int k = 0; k < n; ++k)
            if (v[k] < 0) return false;
        double *dst = nombre[1] == 'p' ? kp_lista : ki_lista;
        memcpy(dst, v, n * sizeof(double));
        (nombre[1] == 'p' ? n_kp : n_ki) = n;
    } else if (!strcmp(nombre, "acel")) {
        if (v[0] <= 0 || v[0] > A_LIM) return false;
        acel = v[0];
    } else if (!strcmp(nombre, "tau")) {
        if (v[0] < 0) return false;
        tau_prueba = v[0];
    } else if (!strcmp(nombre, "aw")) {
        if (v[0] < 0) return false;
        aw_prueba = v[0];
    } else if (!strcmp(nombre, "centro") || !strcmp(nombre, "amp")) {
        const int eje = (int)v[0];
        if (n < 2 || (eje != 0 && eje != 1)) return false;
        (nombre[0] == 'c' ? centro : amplitud)[eje] = v[1];
    } else if (!strcmp(nombre, "vtras")) {
        if (v[0] <= 0 || v[0] > QD_MAX) return false;
        vel_traslado = v[0];
    } else if (!strcmp(nombre, "previo")) t_previo_ms = (uint32_t)v[0];
    else if (!strcmp(nombre, "asent")) t_asent_ms = max((uint32_t)v[0], (uint32_t)50);
    else if (!strcmp(nombre, "final")) t_final_ms = max((uint32_t)v[0], (uint32_t)10);
    else if (!strcmp(nombre, "banda")) banda_micropasos = v[0];
    else if (!strcmp(nombre, "inest")) {
        if (v[0] <= 0) return false;
        e_inestable = v[0];
    } else if (!strcmp(nombre, "decim")) {
        decim = max(0, (int)v[0]);
        return true; // no cambia los resultados: no borra la memoria
    } else return false;
    borrar_memoria();
    return true;
}

// Ejecuta una prueba con su encabezado y su cierre.
template <typename F>
void ejecutar(const char *linea, F prueba)
{
    // Tras una falla (nFAULT o encoder perdido) se apagan los drivers: encender() los vuelve a
    // encender limpios (reintenta el encoder y borra las fallas).
    if (falla_drv || falla_enc) {
        Serial.println("# hubo una falla en la prueba anterior: se reinician los drivers");
        req_apagar = true;
        while (req_apagar) vTaskDelay(1);
    }
    abortado = false;
    motivo = "";
    Serial.printf("INICIO,%s,%lu\n", linea, (unsigned long)millis());
    imprimir_cfg();
    imprimir_param();
    prueba();
    servicio();
    if (abortado) Serial.printf("ABORT,%s\n", motivo);
    Serial.printf("FIN,%s,%s\n", linea, abortado ? "abort" : "ok");
}

void procesar(char *linea)
{
    char copia[128];
    strncpy(copia, linea, sizeof(copia) - 1);
    copia[sizeof(copia) - 1] = 0;
    char *cmd = strtok(linea, " ,\t");
    if (!cmd) return;
    const char c = cmd[0];
    if (c == 'g' || c == 'a' || c == 'x' || c == 'u' || c == 'z') {
        const int eje = leer_eje(strtok(nullptr, " ,\t"));
        if (eje < 0) {
            Serial.println("# falta el eje (0/pan o 1/tilt)");
            ayuda();
            return;
        }
        double v[5];
        const int n = leer_numeros(v, 5);
        if (c == 'g') ejecutar(copia, [&] { prueba_grilla(eje); });
        else if (c == 'a') ejecutar(copia, [&] { prueba_auto(eje, n >= 2 ? v[0] : -1, n >= 2 ? v[1] : -1); });
        else if (c == 'z') ejecutar(copia, [&] { prueba_centro(eje); });
        else if (c == 'x') {
            if (n < 2) { Serial.println("# uso: x <eje> <kp> <ki> [tau] [aw]"); ayuda(); return; }
            const Ganancias g{v[0], v[1], n > 2 ? v[2] : tau_prueba, n > 3 ? v[3] : aw_prueba};
            ejecutar(copia, [&] { prueba_candidato(eje, g); });
        } else {
            if (n < 3 || v[2] <= 0 || v[2] > QD_MAX) { Serial.println("# uso: u <eje> <kp> <ki> <vel> [tau] [aw]"); ayuda(); return; }
            const Ganancias g{v[0], v[1], n > 3 ? v[3] : tau_prueba, n > 4 ? v[4] : aw_prueba};
            ejecutar(copia, [&] { prueba_unica(eje, g, v[2]); });
        }
        ayuda();
        return;
    }
    switch (c) {
        case 's':
            if (!cambiar_param(strtok(nullptr, " ,\t"))) Serial.println("# parámetro o valor inválido");
            imprimir_param();
            break;
        case 'p': imprimir_cfg(); imprimir_param(); break;
        case 'i': info(); break;
        case 'c': borrar_memoria(); Serial.println("# memoria borrada"); break;
        case 'd':
            req_apagar = true;
            esperar_pedido(req_apagar);
            Serial.println("# drivers apagados");
            break;
        default: break;
    }
    ayuda();
}

char linea[128];
int n_linea = 0;

} // namespace

void setup()
{
    Serial.setTxBufferSize(16384); // el registro no frena la secuencia
    Serial.begin(BAUDIOS_USB);
    for (int i = 0; i < 2; ++i) {
        pinMode(PIN_EN[i], OUTPUT);
        digitalWrite(PIN_EN[i], HIGH); // drivers apagados hasta la primera prueba
        for (int pin : {PIN_STEP[i], PIN_DIR[i]}) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }
        pinMode(PIN_FAULT[i], INPUT_PULLUP);
        microstep[i] = 2.0 * M_PI / (PASOS_VUELTA * MICROPASOS * RELACION[i]);
        bus_i2c[i]->begin(PIN_SDA[i], PIN_SCL[i], 400000);
        bus_i2c[i]->setTimeOut(2);
    }
    cola = xQueueCreate(1024, sizeof(Muestra));
    // Timer de pasos como en el firmware (driver del IDF, grupo 0 timer 0, 1 MHz).
    for (int i = 0; i < 2; ++i) pasos_iniciar(&gen[i], 0, HIST_PASOS);
    timer_config_t cfg = {};
    cfg.alarm_en = TIMER_ALARM_EN;
    cfg.counter_en = TIMER_PAUSE;
    cfg.intr_type = TIMER_INTR_LEVEL;
    cfg.counter_dir = TIMER_COUNT_UP;
    cfg.auto_reload = TIMER_AUTORELOAD_EN;
    cfg.divider = 80;
    if (cola == nullptr ||
        xTaskCreatePinnedToCore(tarea_lazo, "lazo", 4096, nullptr, configMAX_PRIORITIES - 1, &lazo, 1) != pdPASS ||
        timer_init(TIMER_GROUP_0, TIMER_0, &cfg) != ESP_OK ||
        timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0) != ESP_OK ||
        timer_set_alarm_value(TIMER_GROUP_0, TIMER_0, TICK_PASOS_US) != ESP_OK ||
        timer_enable_intr(TIMER_GROUP_0, TIMER_0) != ESP_OK ||
        timer_isr_callback_add(TIMER_GROUP_0, TIMER_0, pulso, nullptr, 0) != ESP_OK ||
        timer_start(TIMER_GROUP_0, TIMER_0) != ESP_OK) {
        delay(1000);
        esp_restart();
    }

    delay(300);
    Serial.println("# Calibración del PI del lazo interno");
    imprimir_cfg();
    imprimir_param();
    info();
    ayuda();
}

void loop()
{
    while (Serial.available()) {
        const char c = Serial.read();
        if (c == '\r' || c == '\n') {
            linea[n_linea] = 0;
            if (n_linea > 0) procesar(linea);
            n_linea = 0;
        } else if (n_linea < (int)sizeof(linea) - 1) {
            linea[n_linea++] = c;
        }
    }
    vTaskDelay(1);
}
