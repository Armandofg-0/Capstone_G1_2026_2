// ============================================================
//  Suavidad de los pasos: banco de pruebas de la generación de STEP del DRV8825 (1/8 de paso)
// ============================================================
//  Reproduce el lazo de Proyecto_completo/esp32/src/main.cpp (lazo a 1 kHz, angulo() con descarte
//  de saltos y corrección del tilt, ciclo_eje() con limitadores y PI), pero deja elegir CÓMO se
//  convierte la referencia en pasos:
//
//    modo 0 "rafaga" (= firmware actual): cada 1 ms el lazo fija objetivo = round(x) (x en
//        micropasos) y la ISR da los pasos que falten lo antes posible (un paso cada 2 ticks).
//        Los pasos quedan pegados a la grilla de 1 ms: a 0.8 pasos/ms salen a 1 ms y a 2 ms en vez
//        de cada 1.25 ms parejos, y a más de 1 paso/ms salen en ráfagas a 10 kHz con pausas.
//    modo 1 "interp": cada 1 ms el lazo da a la ISR dónde debe estar el eje al final del ms
//        siguiente (x + qd*dt, sin redondear) y la ISR avanza una referencia continua (punto fijo
//        Q16) un poco en cada tick, y da un paso cada vez que la referencia se aleja más de
//        0.5 + hist micropasos de la posición. Los pasos salen repartidos al ritmo de la
//        velocidad, con un error de a lo más un tick.
//
//  También se elige el periodo de la ISR ("tick": 50 us en el firmware; con menos, el instante de
//  cada paso se cuantiza más fino) y una histéresis (hist, micropasos) que evita que el ruido del
//  encoder, a través del PI, haga ir y volver el motor un micropaso estando quieto.
//
//  Qué se mide (eje ensayado):
//    - En la ISR: el intervalo entre pasos durante el crucero (medio, desviación, mín, máx) y las
//      inversiones de sentido. cv = desviación / medio: 0 es perfectamente parejo. Es la
//      irregularidad que el software le impone al motor, independiente de la mecánica.
//    - En el lazo (1 kHz): std del error q_cmd - q_enc en el crucero y "rug" = RMS de la segunda
//      diferencia de q_enc (aceleración del eje a 1 kHz: crece con la vibración).
//      OJO: el lazo lee el encoder sincronizado con su propio periodo de 1 ms, así que lo que
//      ocurre a 1 kHz (las ráfagas) queda escondido por aliasing. Para eso:
//    - Muestreo rápido (rapido = 1): una tarea en el núcleo 0 lee el AS5600 del eje ensayado tan
//      rápido como da el bus (~5-7 kHz) y guarda la ventana medida (líneas F). El lazo usa la
//      última de esas lecturas en vez de leer él el bus (no chocan). analizar.py saca el espectro.
//      Con "filtro" (0-3) se cambia el filtro interno del AS5600 durante la prueba (3 = el más
//      rápido); se restaura al terminar. -1 = no tocarlo.
//
//  Pruebas:
//    PASE (v): traslado al extremo inferior -> espera -> IDA a la velocidad dada (crucero de
//      t_cru ms) -> asentamiento -> VUELTA -> asentamiento. Se mide el crucero de cada sentido.
//    REPOSO (r): el eje quieto en el centro con el PI activo: pasos por segundo e inversiones
//      (idealmente 0) y vibración del encoder.
//    BARRIDO (b): para cada modo de la lista "modos" y cada tick de "ticks": un reposo y un pase a
//      cada velocidad de "vel". Al final, la tabla de resultados.
//
//  ANTES DE EMPEZAR: dejar la torreta cerca de (0, 0) al encender la ESP32 (igual que en la
//  calibración del PI: la vuelta del motor se deduce del cero).
//
//  Comandos (una línea, Enter; eje = 0/pan o 1/tilt):
//    b <eje>                       barrido (modos x ticks x velocidades)
//    v <eje> <vel> [modo] [tick]   un pase (con la configuración actual, o la dada)
//    r <eje> [modo] [tick]         reposo
//    z <eje>                       lleva el eje al centro
//    s <param> <valores>           parámetros (p para verlos):
//        modo (0 rafaga, 1 interp), tick (us, divisor de 1000, >= 10), hist (micropasos),
//        pi <kp> <ki>, modos <lista>, ticks <lista>, vel <lista> (rad/s), acel (rad/s^2),
//        tcru (ms de crucero), salto (ms que se descartan al empezar el crucero),
//        centro <eje> <q>, amp <eje> <q>, vtras, previo, asent, reposo (ms),
//        rapido (0/1), filtro (-1, 0..3), decim (muestras M cada decim ms, 0 = sin ellas)
//    p parámetros   i info   d apaga los drivers   h ayuda   q (durante una prueba) aborta
//
//  Formato (una línea por registro, campos separados por comas):
//    INICIO,<comando>,<millis> / FIN,<comando>,<ok|abort> / ABORT,<motivo> / LISTO
//    CFG,<eje>,<relacion>,<rad_micropaso>,<cero_enc>,<signo_enc>,<q_min>,<q_max>
//    PARAM,<nombre>,<valores...>
//    P,<n>,<eje>,<prueba>,<modo>,<tick_us>,<hist>,<kp>,<ki>,<filtro>,<vel>,<acel>   empieza el pase n
//        (prueba: pase o reposo; en el reposo vel = 0)
//    M,<n>,<dir>,<k>,<fase>,<q_cmd_urad>,<q_enc_urad>,<objetivo>,<posicion>   muestra del lazo
//        (fase: 0 previo, 1 acel, 2 crucero, 3 decel, 4 asentamiento, 6 reposo)
//    R,<n>,<eje>,<dir>,<estado>,<vel>,<pasos>,<int_ideal_us>,<int_medio_us>,<int_std_us>,
//        <int_min_us>,<int_max_us>,<cv>,<inversiones>,<std_e_urad>,<rug_urad>,<n_rapidas>,
//        <tasa_rapida_hz>,<atrasos>,<dur_ms>           resultado del crucero de un sentido
//    Q,<n>,<eje>,<estado>,<pasos_s>,<inversiones_s>,<std_enc_urad>,<pp_enc_urad>,<n_rapidas>,
//        <tasa_rapida_hz>,<atrasos>,<dur_ms>           resultado del reposo
//    F,<n>,<dir>,<t_us>,<raw>      lecturas rápidas del AS5600 (raw 0-4095) de la ventana medida
//    T,<eje>,<modo>,<tick>,<vel>,<cv>,<rug_urad>,<std_e_urad>    tabla final del barrido
//    # ...                         texto para leer
//
//  IMPORTANTE: 0 = PAN, 1 = TILT. El eje que no se ensaya se queda quieto con la misma configuración.
// ============================================================
#include <Arduino.h>
#include <Wire.h>
#include <esp_timer.h>
#include <soc/gpio_struct.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "correccion_tilt.h"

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
#define N_FALLA_DRV 3

#define TAU_CORRECCION 0.05
#define KP 0.1
#define KI 2
#define AW_MICROPASOS 4
#define E_INESTABLE 0.15 // rad: con más error el eje se retoma quieto desde el encoder

// ------------------------------------------------------------
// Parámetros de las pruebas (se cambian con "s")
// ------------------------------------------------------------
const uint32_t BAUDIOS_USB = 921600;
#define MAX_LISTA 12
enum { MODO_RAFAGA = 0, MODO_INTERP = 1 };
const char *NOMBRE_MODO[2] = {"rafaga", "interp"};

int modo_cfg = MODO_RAFAGA;      // configuración vigente
int tick_cfg = 50;               // us
double hist_cfg = 0.0;           // micropasos
double kp_cfg = KP, ki_cfg = KI; // PI
double modos_l[MAX_LISTA] = {0, 1};
int n_modos = 2;
double ticks_l[MAX_LISTA] = {50, 20};
int n_ticks = 2;
double vels[MAX_LISTA] = {0.05, 0.1, 0.2, 0.3, 0.5, 0.75, 1.0, 1.5, 2.0};
int n_vels = 9;
double acel = 20.0;                    // rad/s^2
uint32_t t_cru_ms = 1000;              // crucero de cada pase
uint32_t t_salto_ms = 100;             // se descarta al empezar el crucero
double centro[2] = {0.0, 0.18};        // rad
double amplitud[2] = {1.5, 0.8};       // rad: recorrido máximo de un pase
double vel_traslado = 0.5;             // rad/s
uint32_t t_previo_ms = 300, t_asent_ms = 300, t_reposo_ms = 1500;
bool rapido = true;
int filtro = -1;
int decim = 1;

// ------------------------------------------------------------
namespace {
const uint8_t AS5600 = 0x36, AS5600_REG_ANG = 0x0C, AS5600_REG_CONF = 0x07;
TwoWire *bus_i2c[2] = {&Wire, &Wire1};
const char *NOMBRE[2] = {"PAN", "TILT"};
hw_timer_t *timer = nullptr;

// ---------------- Generación de pasos (ISR)
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile long objetivo[2] = {0, 0};
volatile long posicion[2] = {0, 0};
volatile bool habilitado[2] = {false, false};
volatile int modo_isr = MODO_RAFAGA;
volatile int tick_isr = 50;
volatile uint32_t ticks_por_ms = 20;
volatile int64_t umbral_q16 = 32768;            // (0.5 + hist) micropasos en Q16
volatile int64_t ref_q16[2] = {0, 0}, inc_q16[2] = {0, 0}; // modo interp
volatile uint32_t ticks_sin_act[2] = {0, 0};
volatile uint32_t n_tick = 0;
int nivel_dir[2] = {LOW, LOW};
double microstep[2];
double hist_lazo = 0.0;

struct EstPasos {
    uint32_t pasos, n, rev, mn, mx, ultimo;
    uint64_t s, s2;
    int dir;
    bool hay;
};
volatile bool medir_pasos[2] = {false, false};
EstPasos est[2];

// ---------------- Encoders
volatile bool enc_ok[2] = {false, false};
bool visto[2] = {false, false};
int fallas[2] = {0, 0};
int raw_val_previo[2] = {CERO_ENC[0], CERO_ENC[1]};
int vueltas[2] = {0, 0};
volatile double q_med[2] = {0, 0};
int conf_orig[2] = {-1, -1}; // CONF del AS5600 antes de tocar el filtro

// Muestreo rápido (tarea en el núcleo 0). El lazo le cede el bus del eje (bus_cedido) cuando se
// pide (rapido_pedido) y lo recupera cuando el muestreador no está a mitad de una lectura.
volatile bool rapido_pedido[2] = {false, false}, bus_cedido[2] = {false, false};
volatile bool muestreador_ocupado = false;
volatile uint16_t rap_raw = 0;
volatile uint32_t rap_seq = 0, rap_fallas = 0, rap_reinicios = 0;
// Diagnóstico de las lecturas descartadas del encoder de cada eje (desde el último encender):
// i2c = el bus no respondió, salto = lectura imposible (> SALTO_MAX_ENC), viejo = el muestreador
// rápido no dio lecturas nuevas en 20 ms. Al perderse un eje se guarda una foto (perdida).
volatile uint32_t err_i2c[2] = {0, 0}, err_salto[2] = {0, 0}, err_viejo[2] = {0, 0};
struct Perdida {
    bool hay, cedido;
    int ult_raw, raw_malo, salto;
    uint32_t i2c, saltos, viejo, rap_fallas, rap_reinicios;
    double q, qd;
} perdida[2];
int ultimo_crudo_malo[2] = {-1, -1}, ultimo_salto[2] = {0, 0};
uint32_t seq_visto[2] = {0, 0};
int sin_nuevo[2] = {0, 0};
#define N_CAP 3000
uint32_t cap_t[2][N_CAP];
uint16_t cap_raw[2][N_CAP];
volatile int n_cap[2] = {0, 0};
volatile int cap_idx = 0;
volatile bool capturando = false;

// ---------------- Lazo
double q_cmd[2] = {0, 0}, qd_cmd[2] = {0, 0};
double e_lento[2] = {0, 0}, integral[2] = {0, 0};
double kp_lazo = KP, ki_lazo = KI;

// Pedidos de loop() a tarea_lazo
volatile bool req_iniciar = true, req_encender = false, req_apagar = false, req_cfg = false;
volatile int req_filtro[2] = {-2, -2}; // -2 nada, -1 restaurar, 0..3 SF
volatile bool drivers_on = false, falla_enc = false, falla_drv = false;
volatile uint32_t n_trabado = 0, n_inestable = 0;
struct Cfg {
    int modo, tick;
    double hist, kp, ki;
} cfg_nueva;

// Segmentos
enum { SEG_ESPERA, SEG_MOVER };
enum { F_PREVIO = 0, F_ACEL = 1, F_CRUCERO = 2, F_DECEL = 3, F_ASENT = 4, F_TRASLADO = 5, F_REPOSO = 6 };
struct Segmento {
    int tipo, eje, dir, fase;
    bool medir;
    double q_fin, vel, acel;
    uint32_t dur_ms;
};
Segmento seg;
volatile bool seg_activo = false, seg_cancelar = false, seg_inestable = false;

// Métricas de la ventana medida (las acumula tarea_lazo)
struct Metricas {
    uint32_t n, n_d2, atrasos;
    double s_e, s2_e, s2_d2, qmin, qmax;
};
Metricas met;

struct Muestra {
    uint16_t n, k;
    int8_t dir, fase;
    int32_t q_cmd, q_enc, objetivo, posicion;
};
QueueHandle_t cola = nullptr;
volatile uint32_t muestras_perdidas = 0;

bool abortado = false;
const char *motivo = "";
char motivo_buf[200];
uint16_t n_pase = 0;

// ==========================================================================================
// ISR de pasos (cada tick_isr us). Un paso ocupa dos ticks (subida y bajada de STEP); un cambio
// de DIR, uno más. Escribe los pines por registro (más rápido que digitalWrite).
// ==========================================================================================
inline void IRAM_ATTR pin_alto(int p) { GPIO.out_w1ts = (1UL << p); }
inline void IRAM_ATTR pin_bajo(int p) { GPIO.out_w1tc = (1UL << p); }

void IRAM_ATTR pulso()
{
    static bool step_alto[2] = {false, false};
    const uint32_t t = ++n_tick;
    for (int i = 0; i < 2; ++i) {
        if (step_alto[i]) {
            pin_bajo(PIN_STEP[i]);
            step_alto[i] = false;
            continue;
        }
        if (!habilitado[i]) continue;
        int sentido = 0;
        if (modo_isr == MODO_INTERP) {
            portENTER_CRITICAL_ISR(&mux);
            int64_t r = ref_q16[i];
            if (ticks_sin_act[i] < 2 * ticks_por_ms) { // sin noticias del lazo en 2 ms: se queda
                r += inc_q16[i];
                ref_q16[i] = r;
                ticks_sin_act[i]++;
            }
            portEXIT_CRITICAL_ISR(&mux);
            const int64_t err = r - ((int64_t)posicion[i] << 16);
            if (err > umbral_q16) sentido = 1;
            else if (err < -umbral_q16) sentido = -1;
        } else {
            const long e = objetivo[i] - posicion[i];
            sentido = e > 0 ? 1 : (e < 0 ? -1 : 0);
        }
        if (sentido == 0) continue;
        const int nivel = sentido * SIGNO_DIR[i] > 0 ? HIGH : LOW;
        if (nivel_dir[i] != nivel) {
            if (nivel) pin_alto(PIN_DIR[i]);
            else pin_bajo(PIN_DIR[i]);
            nivel_dir[i] = nivel;
            continue;
        }
        pin_alto(PIN_STEP[i]);
        step_alto[i] = true;
        posicion[i] += sentido;
        if (medir_pasos[i]) {
            EstPasos &s = est[i];
            s.pasos++;
            if (s.hay) {
                const uint32_t d = t - s.ultimo;
                s.n++;
                s.s += d;
                s.s2 += (uint64_t)d * d;
                if (d < s.mn) s.mn = d;
                if (d > s.mx) s.mx = d;
                if (sentido != s.dir) s.rev++;
            }
            s.hay = true;
            s.ultimo = t;
            s.dir = sentido;
        }
    }
}

// ==========================================================================================
// Lazo (copiado de Proyecto_completo salvo los pedidos, la referencia y fijar_objetivo)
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

// Lectura cruda del eje i: del bus, o la última del muestreador si el bus está cedido (si no hay
// una nueva se repite la anterior; tras 20 ms sin lecturas nuevas cuenta como falla).
bool leer_crudo(int i, uint16_t &v)
{
    if (!bus_cedido[i]) return leer_2_bytes(i, AS5600, AS5600_REG_ANG, v);
    const uint32_t s = rap_seq;
    if (s == seq_visto[i]) {
        if (++sin_nuevo[i] > 20) {
            err_viejo[i]++;
            return false;
        }
        v = (uint16_t)raw_val_previo[i];
        return true;
    }
    seq_visto[i] = s;
    sin_nuevo[i] = 0;
    v = rap_raw;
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
    objetivo[i] = posicion[i];
    qd_cmd[i] = 0.0;
}

double angulo(int i)
{
    uint16_t value;
    if (enc_ok[i]) {
        const bool cedido = bus_cedido[i];
        const uint32_t viejo_antes = err_viejo[i];
        bool ok = leer_crudo(i, value);
        if (!ok && err_viejo[i] == viejo_antes) err_i2c[i]++;
        if (ok) {
            const int salto = ((value & 0x0FFF) - raw_val_previo[i] + 6144) % 4096 - 2048;
            ok = abs(salto) <= SALTO_MAX_ENC;
            if (!ok) {
                err_salto[i]++;
                ultimo_crudo_malo[i] = value & 0x0FFF;
                ultimo_salto[i] = salto;
            }
        }
        if (ok) {
            fallas[i] = 0;
            acumular(i, value & 0x0FFF);
        } else if (++fallas[i] >= N_FALLA_ENC) {
            perdida[i] = Perdida{true, cedido, raw_val_previo[i], ultimo_crudo_malo[i], ultimo_salto[i], err_i2c[i],
                                 err_salto[i], err_viejo[i], rap_fallas, rap_reinicios, q_cmd[i], qd_cmd[i]};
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
    portENTER_CRITICAL(&mux);
    posicion[i] = objetivo[i] = lround(q_cmd[i] / microstep[i]);
    ref_q16[i] = (int64_t)posicion[i] << 16;
    inc_q16[i] = 0;
    ticks_sin_act[i] = 0;
    portEXIT_CRITICAL(&mux);
    digitalWrite(PIN_EN[i], LOW);
    habilitado[i] = true;
}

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

// Filtro del AS5600 (bits SF del registro CONF): sf 0..3, o -1 para restaurar el original.
void escribir_filtro(int i, int sf)
{
    uint16_t conf;
    if (!enc_ok[i] || !leer_2_bytes(i, AS5600, AS5600_REG_CONF, conf)) return;
    if (sf >= 0 && conf_orig[i] < 0) conf_orig[i] = conf;
    if (sf < 0 && conf_orig[i] < 0) return;
    uint8_t alto = (uint8_t)((conf >> 8) & 0x3F);
    alto = sf >= 0 ? (uint8_t)((alto & ~0x03) | (sf & 0x03)) : (uint8_t)((conf_orig[i] >> 8) & 0x3F);
    bus_i2c[i]->beginTransmission(AS5600);
    bus_i2c[i]->write(AS5600_REG_CONF);
    bus_i2c[i]->write(alto);
    bus_i2c[i]->endTransmission();
    if (sf < 0) conf_orig[i] = -1;
}

// Convierte la referencia corregida x (micropasos, continua) en lo que usa la ISR.
void fijar_objetivo(int i, double x, double x_siguiente)
{
    if (modo_isr == MODO_RAFAGA) {
        // hist = 0: igual que objetivo = lround(x) del firmware
        if (fabs(x - objetivo[i]) > 0.5 + hist_lazo) objetivo[i] = lround(x);
        return;
    }
    const int64_t fin = llround(x_siguiente * 65536.0);
    portENTER_CRITICAL(&mux);
    inc_q16[i] = (fin - ref_q16[i]) / (int64_t)ticks_por_ms;
    ticks_sin_act[i] = 0;
    portEXIT_CRITICAL(&mux);
    objetivo[i] = lround(x); // solo para el registro
}

// = ciclo_eje del firmware, salvo el último paso (fijar_objetivo).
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

    e_lento[i] += (e_med - e_lento[i]) * dt / (TAU_CORRECCION + dt);
    integral[i] += ki_lazo * e_lento[i] * dt;
    integral[i] = constrain(integral[i], -AW_MICROPASOS * microstep[i], AW_MICROPASOS * microstep[i]);
    const double x = (q_cmd[i] + kp_lazo * e_lento[i] + integral[i]) / microstep[i];
    fijar_objetivo(i, x, x + qd_cmd[i] * dt / microstep[i]);
}

// ---------------- Perfil trapezoidal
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
    pf.V = min(vel, sqrt(d * a));
    pf.Ta = pf.V / a;
    pf.Tc = (d - pf.V * pf.Ta) / pf.V;
    pf.T = 2.0 * pf.Ta + pf.Tc;
}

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

void abrir_ventana(int ie, int dir)
{
    portENTER_CRITICAL(&mux);
    memset(&est[ie], 0, sizeof(EstPasos));
    est[ie].mn = UINT32_MAX;
    medir_pasos[ie] = true;
    portEXIT_CRITICAL(&mux);
    memset(&met, 0, sizeof(met));
    met.qmin = INFINITY;
    met.qmax = -INFINITY;
    cap_idx = dir < 0 ? 1 : 0;
    n_cap[cap_idx] = 0;
    capturando = true;
}

void cerrar_ventana(int ie)
{
    medir_pasos[ie] = false;
    capturando = false;
}

// ---------------- Tarea del lazo (cada 1 ms, núcleo 1, prioridad máxima)
void tarea_lazo(void *)
{
    TickType_t despertar = xTaskGetTickCount();
    int64_t t_tick_previo = esp_timer_get_time();
    int drv_bajo[2] = {0, 0};
    bool seg_iniciado = false, ventana_prev = false;
    uint32_t seg_k = 0;
    double q_ant1 = 0.0, q_ant2 = 0.0;
    const double dt = DT_EJECUTOR;

    for (;;) {
        vTaskDelayUntil(&despertar, pdMS_TO_TICKS(1));
        const int64_t t_tick = esp_timer_get_time();
        const bool atrasado = t_tick - t_tick_previo > ATRASO_MAX_US;
        t_tick_previo = t_tick;
        if (atrasado) despertar = xTaskGetTickCount();

        // 1. Pedidos de loop() y traspaso del bus al muestreador rápido
        for (int i = 0; i < 2; ++i) {
            if (rapido_pedido[i] && !bus_cedido[i]) {
                seq_visto[i] = rap_seq;
                sin_nuevo[i] = 0;
                bus_cedido[i] = true;
            } else if (!rapido_pedido[i] && bus_cedido[i] && !muestreador_ocupado) {
                bus_cedido[i] = false;
            }
            if (req_filtro[i] != -2 && !bus_cedido[i]) {
                escribir_filtro(i, req_filtro[i]);
                req_filtro[i] = -2;
            }
        }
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
            for (int i = 0; i < 2; ++i) err_i2c[i] = err_salto[i] = err_viejo[i] = 0;
            for (int i = 0; i < 2; ++i) {
                if (!enc_ok[i] && !bus_cedido[i]) {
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

        // 2. Encoders y vigilancia
        double q_enc[2];
        for (int i = 0; i < 2; ++i) {
            q_enc[i] = angulo(i);
            q_med[i] = q_enc[i];
        }
        if (req_cfg) { // nueva forma de generar los pasos: se aplica con los ejes retomados quietos
            const Cfg &c = cfg_nueva;
            if (c.tick != tick_isr) {
                timerAlarmDisable(timer);
                timerAlarmWrite(timer, c.tick, true);
                timerWrite(timer, 0);
                tick_isr = c.tick;
                ticks_por_ms = 1000 / c.tick;
                timerAlarmEnable(timer);
            }
            modo_isr = c.modo;
            hist_lazo = c.hist;
            umbral_q16 = llround((0.5 + c.hist) * 65536.0);
            kp_lazo = c.kp;
            ki_lazo = c.ki;
            for (int i = 0; i < 2; ++i)
                if (habilitado[i]) encender_eje(i, q_enc[i]);
            req_cfg = false;
        }
        for (int i = 0; i < 2; ++i) {
            if (atrasado && habilitado[i]) {
                encender_eje(i, q_enc[i]);
                n_trabado++;
                met.atrasos++;
            }
            if (habilitado[i]) {
                drv_bajo[i] = digitalRead(PIN_FAULT[i]) == LOW ? drv_bajo[i] + 1 : 0;
                if (drv_bajo[i] >= N_FALLA_DRV) {
                    falla_drv = true;
                    apagar_eje(i);
                }
            }
        }

        // 3. Referencia: el eje del segmento sigue el perfil; los demás frenan hasta quedar quietos.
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

        // 4. Ciclo de cada eje
        const double e = q_cmd[ie] - q_enc[ie];
        const double qcmd_prev = q_cmd[ie];
        for (int i = 0; i < 2; ++i)
            if (habilitado[i]) ciclo_eje(i, qd_ref[i], q_enc[i]);
        for (int i = 0; i < 2; ++i)
            if (habilitado[i] && fabs(q_cmd[i] - q_enc[i]) > E_INESTABLE) {
                encender_eje(i, q_enc[i]);
                n_inestable++;
                if (activo && i == ie) seg_inestable = true;
            }

        // 5. Ventana medida: el crucero (sin su comienzo) de un segmento con medir, o el reposo.
        bool ventana = false;
        if (activo && seg.medir) {
            if (seg.tipo == SEG_MOVER)
                ventana = fase == F_CRUCERO && seg_k * dt >= pf.Ta + min(t_salto_ms * 1e-3, 0.5 * pf.Tc);
            else
                ventana = true;
        }
        if (ventana && !ventana_prev) abrir_ventana(ie, seg.dir);
        if (!ventana && ventana_prev) cerrar_ventana(ie);
        ventana_prev = ventana;
        if (ventana) {
            met.n++;
            met.s_e += e;
            met.s2_e += e * e;
            met.qmin = min(met.qmin, q_enc[ie]);
            met.qmax = max(met.qmax, q_enc[ie]);
            if (met.n >= 3) {
                const double d2 = q_enc[ie] - 2.0 * q_ant1 + q_ant2;
                met.n_d2++;
                met.s2_d2 += d2 * d2;
            }
        }
        q_ant2 = q_ant1;
        q_ant1 = q_enc[ie];

        if (!activo) continue;

        // 6. Muestra para el registro
        if (decim > 0 && fase != F_TRASLADO && seg_k % decim == 0) {
            Muestra m;
            m.n = n_pase;
            m.k = (uint16_t)min(seg_k, (uint32_t)65535);
            m.dir = (int8_t)seg.dir;
            m.fase = (int8_t)fase;
            m.q_cmd = lround(qcmd_prev * 1e6);
            m.q_enc = lround(q_enc[ie] * 1e6);
            m.objetivo = objetivo[ie];
            m.posicion = posicion[ie];
            if (xQueueSend(cola, &m, 0) != pdTRUE) muestras_perdidas++;
        }

        // 7. Fin del segmento (la ventana se cierra en el mismo tick)
        seg_k++;
        const bool fin = seg_inestable || (seg.tipo == SEG_MOVER ? seg_k * dt >= pf.T : seg_k >= seg.dur_ms);
        if (fin) {
            if (ventana_prev) cerrar_ventana(ie);
            ventana_prev = false;
            seg_iniciado = false;
            seg_activo = false;
        }
    }
}

// ---------------- Muestreador rápido del AS5600 (núcleo 0)
void tarea_muestreo(void *)
{
    int seguidas = 0;
    for (;;) {
        int e = -1;
        for (int i = 0; i < 2; ++i)
            if (rapido_pedido[i] && bus_cedido[i]) e = i;
        if (e < 0) {
            vTaskDelay(1);
            continue;
        }
        muestreador_ocupado = true;
        if (!(rapido_pedido[e] && bus_cedido[e])) { // se recuperó el bus justo ahora
            muestreador_ocupado = false;
            continue;
        }
        uint16_t v;
        const bool ok = leer_2_bytes(e, AS5600, AS5600_REG_ANG, v);
        const uint32_t t = (uint32_t)esp_timer_get_time();
        if (!ok) {
            rap_fallas++;
            // 3 fallas seguidas: se reinicia el bus (como tarea_salud del firmware) y se reintenta.
            if (++seguidas >= 3) {
                bus_i2c[e]->end();
                bus_i2c[e]->begin(PIN_SDA[e], PIN_SCL[e], 400000);
                bus_i2c[e]->setTimeOut(2);
                rap_reinicios++;
                seguidas = 0;
            }
            muestreador_ocupado = false;
            continue;
        }
        seguidas = 0;
        muestreador_ocupado = false;
        rap_raw = v & 0x0FFF;
        rap_seq = rap_seq + 1;
        if (capturando) {
            const int k = cap_idx, n = n_cap[k];
            if (n < N_CAP) {
                cap_t[k][n] = t;
                cap_raw[k][n] = v & 0x0FFF;
                n_cap[k] = n + 1;
            }
        }
    }
}

// ==========================================================================================
// loop(): comandos, secuencia y registro
// ==========================================================================================
void imprimir_muestras()
{
    Muestra m;
    while (xQueueReceive(cola, &m, 0) == pdTRUE)
        Serial.printf("M,%u,%d,%u,%d,%ld,%ld,%ld,%ld\n", m.n, m.dir, m.k, m.fase, (long)m.q_cmd, (long)m.q_enc,
                      (long)m.objetivo, (long)m.posicion);
}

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
        for (int i = 0; i < 2; ++i) {
            const Perdida &p = perdida[i];
            if (!p.hay) continue;
            snprintf(motivo_buf, sizeof(motivo_buf),
                     "se perdió el encoder %s (descartadas: i2c %lu, saltos %lu, sin lecturas rápidas %lu)",
                     NOMBRE[i], (unsigned long)p.i2c, (unsigned long)p.saltos, (unsigned long)p.viejo);
            motivo = motivo_buf;
            Serial.printf("PERDIDA,%d,%s,%d,%d,%d,%lu,%lu,%lu,%lu,%lu,%.4f,%.3f\n", i, p.cedido ? "rapido" : "lazo",
                          p.ult_raw, p.raw_malo, p.salto, (unsigned long)p.i2c, (unsigned long)p.saltos,
                          (unsigned long)p.viejo, (unsigned long)p.rap_fallas, (unsigned long)p.rap_reinicios, p.q,
                          p.qd);
            Serial.printf("# %s perdido leyendo por %s: ultima lectura buena %d, ultima mala %d (salto %d cuentas); "
                          "muestreador: %lu fallas, %lu reinicios del bus; eje en q=%.3f rad, qd=%.2f rad/s\n",
                          NOMBRE[i], p.cedido ? "el muestreador rapido" : "el lazo", p.ult_raw, p.raw_malo, p.salto,
                          (unsigned long)p.rap_fallas, (unsigned long)p.rap_reinicios, p.q, p.qd);
            perdida[i].hay = false;
        }
    }
}

void esperar_pedido(volatile bool &req)
{
    while (req) {
        servicio();
        vTaskDelay(1);
    }
}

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
    vTaskDelay(2);
    servicio();
    return !abortado && !seg_inestable;
}

bool mover(int eje, int fase, int dir, bool medir, double q_fin, double vel, double a)
{
    return correr(SEG_MOVER, eje, fase, dir, medir, q_fin, vel, a, 0);
}

bool esperar(int eje, int fase, int dir, bool medir, uint32_t ms)
{
    return correr(SEG_ESPERA, eje, fase, dir, medir, NAN, 0, 0, ms);
}

void encender()
{
    if (drivers_on) return;
    req_encender = true;
    esperar_pedido(req_encender);
    vTaskDelay(pdMS_TO_TICKS(100));
    for (int i = 0; i < 2; ++i)
        Serial.printf("# %s: %s, q = %.2f grados\n", NOMBRE[i], enc_ok[i] ? "encoder OK" : "SIN ENCODER",
                      q_med[i] * 180.0 / M_PI);
}

void aplicar_cfg(int modo, int tick)
{
    cfg_nueva = Cfg{modo, tick, hist_cfg, kp_cfg, ki_cfg};
    req_cfg = true;
    esperar_pedido(req_cfg);
}

// Muestreo rápido del eje (on) o vuelta a la lectura normal (off). Espera el traspaso.
void muestreo_rapido(int eje, bool on)
{
    if (on && !rapido) return;
    rapido_pedido[eje] = on;
    for (int k = 0; k < 50 && bus_cedido[eje] != on; ++k) {
        servicio();
        vTaskDelay(1);
    }
}

double lo_de(int eje) { return centro[eje] - 0.5 * amplitud[eje]; }
double hi_de(int eje) { return centro[eje] + 0.5 * amplitud[eje]; }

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

void imprimir_p(int eje, const char *prueba, int modo, int tick, double vel)
{
    Serial.printf("P,%u,%d,%s,%d,%d,%.3f,%.4f,%.4f,%d,%.4f,%.2f\n", n_pase, eje, prueba, modo, tick, hist_cfg, kp_cfg,
                  ki_cfg, filtro, vel, acel);
}

// Lecturas rápidas de la ventana k (0 ida o reposo, 1 vuelta).
void volcar_rapidas(int k, int dir, int &n, double &tasa)
{
    n = n_cap[k];
    tasa = n > 1 ? (n - 1) * 1e6 / (double)(cap_t[k][n - 1] - cap_t[k][0]) : 0.0;
    for (int j = 0; j < n; ++j) {
        Serial.printf("F,%u,%d,%lu,%u\n", n_pase, dir, (unsigned long)cap_t[k][j], cap_raw[k][j]);
        if ((j & 63) == 63) servicio();
    }
}

struct ResPase {
    bool ok;
    double cv, rug, std_e;
};

// Un pase a la velocidad vel con la configuración vigente. false solo si se abortó.
bool pase(int eje, int modo, int tick, double vel, ResPase &res)
{
    res = ResPase{false, NAN, NAN, NAN};
    if (!preparar(eje)) return false;
    aplicar_cfg(modo, tick);
    ++n_pase;
    imprimir_p(eje, "pase", modo, tick, vel);
    const double lo = lo_de(eje);
    const double d = min(amplitud[eje], vel * t_cru_ms * 1e-3 + vel * vel / acel);
    bool ok = mover(eje, F_TRASLADO, 0, false, lo, vel_traslado, acel) && esperar(eje, F_PREVIO, 0, false, t_previo_ms);
    if (abortado) return false;
    muestreo_rapido(eje, true);
    double s_cv = 0, s_rug = 0, s_std = 0;
    int n_ok = 0;
    for (int dir : {1, -1}) {
        if (!ok) break;
        ok = mover(eje, F_ACEL, dir, true, dir > 0 ? lo + d : lo, vel, acel);
        const EstPasos s = est[eje];
        const Metricas m = met;
        if (ok) ok = esperar(eje, F_ASENT, dir, false, t_asent_ms);
        if (abortado) break;
        const double tk = tick_isr;
        const double ideal = microstep[eje] / vel * 1e6;
        const double medio = s.n ? (double)s.s / s.n * tk : NAN;
        const double var = s.n ? (double)s.s2 / s.n - pow((double)s.s / s.n, 2) : NAN;
        const double desv = s.n ? sqrt(max(var, 0.0)) * tk : NAN;
        const double cv = desv / medio;
        const double mean_e = m.n ? m.s_e / m.n : 0.0;
        const double std_e = m.n ? 1e6 * sqrt(max(m.s2_e / m.n - mean_e * mean_e, 0.0)) : NAN;
        const double rug = m.n_d2 ? 1e6 * sqrt(m.s2_d2 / m.n_d2) : NAN;
        int nr;
        double tasa;
        // Primero se calcula la tasa sin imprimir (el R va antes que sus F)
        const int k = dir > 0 ? 0 : 1;
        nr = n_cap[k];
        tasa = nr > 1 ? (nr - 1) * 1e6 / (double)(cap_t[k][nr - 1] - cap_t[k][0]) : 0.0;
        Serial.printf("R,%u,%d,%d,%s,%.4f,%lu,%.1f,%.1f,%.1f,%.1f,%.1f,%.4f,%lu,%.1f,%.1f,%d,%.0f,%lu,%lu\n", n_pase, eje,
                      dir, ok ? "ok" : "inestable", vel, (unsigned long)s.pasos, ideal, medio, desv,
                      s.n ? s.mn * tk : NAN, s.n ? s.mx * tk : NAN, cv, (unsigned long)s.rev, std_e, rug, nr, tasa,
                      (unsigned long)m.atrasos, (unsigned long)m.n);
        Serial.printf("#   %s %s %4.0fus v=%.2f %s: pasos cada %.0f us (ideal %.0f), cv=%.3f [%.0f..%.0f us], "
                      "inversiones %lu, std_e=%.0f urad, rug=%.0f urad\n",
                      NOMBRE[eje], NOMBRE_MODO[modo], tk, vel, dir > 0 ? "ida   " : "vuelta", medio, ideal, cv,
                      s.n ? s.mn * tk : NAN, s.n ? s.mx * tk : NAN, (unsigned long)s.rev, std_e, rug);
        if (rapido) volcar_rapidas(k, dir, nr, tasa);
        if (ok && isfinite(cv)) {
            s_cv += cv;
            s_rug += rug;
            s_std += std_e;
            n_ok++;
        }
    }
    muestreo_rapido(eje, false);
    if (abortado) return false;
    if (!ok) Serial.printf("# %s v=%.2f: el eje se desbocó (error > %.2f rad)\n", NOMBRE[eje], vel, E_INESTABLE);
    if (n_ok) res = ResPase{true, s_cv / n_ok, s_rug / n_ok, s_std / n_ok};
    return true;
}

// Reposo en el centro. false solo si se abortó.
bool reposo(int eje, int modo, int tick, double &pasos_s)
{
    pasos_s = NAN;
    if (!preparar(eje)) return false;
    aplicar_cfg(modo, tick);
    ++n_pase;
    imprimir_p(eje, "reposo", modo, tick, 0.0);
    bool ok = mover(eje, F_TRASLADO, 0, false, centro[eje], vel_traslado, acel) && esperar(eje, F_PREVIO, 0, false, 300);
    if (abortado) return false;
    muestreo_rapido(eje, true);
    if (ok) ok = esperar(eje, F_REPOSO, 0, true, t_reposo_ms);
    muestreo_rapido(eje, false);
    if (abortado) return false;
    const EstPasos s = est[eje];
    const Metricas m = met;
    const double dur = m.n * 1e-3;
    const double mean_e = m.n ? m.s_e / m.n : 0.0;
    const double std_e = m.n ? 1e6 * sqrt(max(m.s2_e / m.n - mean_e * mean_e, 0.0)) : NAN;
    pasos_s = dur > 0 ? s.pasos / dur : NAN;
    const int nr = n_cap[0];
    const double tasa = nr > 1 ? (nr - 1) * 1e6 / (double)(cap_t[0][nr - 1] - cap_t[0][0]) : 0.0;
    Serial.printf("Q,%u,%d,%s,%.2f,%.2f,%.1f,%.1f,%d,%.0f,%lu,%lu\n", n_pase, eje, ok ? "ok" : "inestable", pasos_s,
                  dur > 0 ? s.rev / dur : NAN, std_e, 1e6 * (m.qmax - m.qmin), nr, tasa, (unsigned long)m.atrasos,
                  (unsigned long)m.n);
    Serial.printf("#   %s %s %dus reposo: %.1f pasos/s, %.1f inversiones/s, std=%.0f urad, pico a pico=%.0f urad\n",
                  NOMBRE[eje], NOMBRE_MODO[modo], tick, pasos_s, dur > 0 ? s.rev / dur : NAN, std_e,
                  1e6 * (m.qmax - m.qmin));
    int n;
    double t2;
    if (rapido) volcar_rapidas(0, 0, n, t2);
    return true;
}

void volver_al_centro(int eje)
{
    if (abortado || !drivers_on || !habilitado[eje]) return;
    aplicar_cfg(modo_cfg, tick_cfg);
    mover(eje, F_TRASLADO, 0, false, centro[eje], vel_traslado, acel);
}

// ---------------- Pruebas
void prueba_pase(int eje, int modo, int tick, double vel)
{
    ResPase r;
    if (pase(eje, modo, tick, vel, r)) volver_al_centro(eje);
}

void prueba_reposo(int eje, int modo, int tick)
{
    double p;
    if (reposo(eje, modo, tick, p)) volver_al_centro(eje);
}

void prueba_barrido(int eje)
{
    static ResPase tabla[MAX_LISTA][MAX_LISTA][MAX_LISTA];
    static double pasos_reposo[MAX_LISTA][MAX_LISTA];
    Serial.printf("# barrido %s: %d modos x %d ticks x %d velocidades (hist=%.2f, kp=%.3f, ki=%.3f)\n", NOMBRE[eje],
                  n_modos, n_ticks, n_vels, hist_cfg, kp_cfg, ki_cfg);
    for (int a = 0; a < n_modos; ++a)
        for (int b = 0; b < n_ticks; ++b) {
            const int modo = (int)modos_l[a], tick = (int)ticks_l[b];
            Serial.printf("# --- %s, tick %d us\n", NOMBRE_MODO[modo], tick);
            if (!reposo(eje, modo, tick, pasos_reposo[a][b])) return;
            for (int v = 0; v < n_vels; ++v)
                if (!pase(eje, modo, tick, vels[v], tabla[a][b][v])) return;
        }
    Serial.println("# cv del intervalo entre pasos (0 = parejo). Filas configuración, columnas velocidad (rad/s):");
    Serial.print("#                 ");
    for (int v = 0; v < n_vels; ++v) Serial.printf("%7.2f", vels[v]);
    Serial.println("   reposo(pasos/s)");
    for (int a = 0; a < n_modos; ++a)
        for (int b = 0; b < n_ticks; ++b) {
            Serial.printf("#   %-6s %4dus ", NOMBRE_MODO[(int)modos_l[a]], (int)ticks_l[b]);
            for (int v = 0; v < n_vels; ++v) Serial.printf("%7.3f", tabla[a][b][v].cv);
            Serial.printf("   %.1f\n", pasos_reposo[a][b]);
        }
    Serial.println("# rug (urad, vibración vista por el encoder a 1 kHz):");
    for (int a = 0; a < n_modos; ++a)
        for (int b = 0; b < n_ticks; ++b) {
            Serial.printf("#   %-6s %4dus ", NOMBRE_MODO[(int)modos_l[a]], (int)ticks_l[b]);
            for (int v = 0; v < n_vels; ++v) Serial.printf("%7.0f", tabla[a][b][v].rug);
            Serial.println();
            for (int v = 0; v < n_vels; ++v)
                Serial.printf("T,%d,%d,%d,%.4f,%.4f,%.1f,%.1f\n", eje, (int)modos_l[a], (int)ticks_l[b], vels[v],
                              tabla[a][b][v].cv, tabla[a][b][v].rug, tabla[a][b][v].std_e);
        }
    volver_al_centro(eje);
}

void prueba_centro(int eje)
{
    if (preparar(eje)) volver_al_centro(eje);
}

// ---------------- Consola
void imprimir_cfg()
{
    for (int i = 0; i < 2; ++i)
        Serial.printf("CFG,%d,%.4f,%.9f,%d,%d,%.4f,%.4f\n", i, RELACION[i], microstep[i], CERO_ENC[i], SIGNO_ENC[i],
                      Q_MIN[i], Q_MAX[i]);
}

void imprimir_lista(const char *nombre, const double *v, int n)
{
    Serial.printf("PARAM,%s", nombre);
    for (int k = 0; k < n; ++k) Serial.printf(",%g", v[k]);
    Serial.println();
}

void imprimir_param()
{
    Serial.printf("PARAM,modo,%d\nPARAM,tick,%d\nPARAM,hist,%.3f\nPARAM,pi,%.4f,%.4f\n", modo_cfg, tick_cfg, hist_cfg,
                  kp_cfg, ki_cfg);
    imprimir_lista("modos", modos_l, n_modos);
    imprimir_lista("ticks", ticks_l, n_ticks);
    imprimir_lista("vel", vels, n_vels);
    Serial.printf("PARAM,acel,%.2f\nPARAM,tcru,%lu\nPARAM,salto,%lu\n", acel, (unsigned long)t_cru_ms,
                  (unsigned long)t_salto_ms);
    Serial.printf("PARAM,centro,%.4f,%.4f\nPARAM,amp,%.4f,%.4f\nPARAM,vtras,%.3f\n", centro[0], centro[1], amplitud[0],
                  amplitud[1], vel_traslado);
    Serial.printf("PARAM,previo,%lu\nPARAM,asent,%lu\nPARAM,reposo,%lu\n", (unsigned long)t_previo_ms,
                  (unsigned long)t_asent_ms, (unsigned long)t_reposo_ms);
    Serial.printf("PARAM,rapido,%d\nPARAM,filtro,%d\nPARAM,decim,%d\n", rapido ? 1 : 0, filtro, decim);
}

void info()
{
    for (int i = 0; i < 2; ++i)
        Serial.printf("# %s: %s, q = %.2f grados, driver %s; paso completo a 1 rad/s = %.0f Hz\n", NOMBRE[i],
                      enc_ok[i] ? "encoder OK" : "SIN ENCODER", q_med[i] * 180.0 / M_PI,
                      habilitado[i] ? "encendido" : "apagado", PASOS_VUELTA * RELACION[i] / (2.0 * M_PI));
    Serial.printf("# vigente: %s, tick %d us, hist %.2f, kp=%.3f ki=%.3f | ticks atrasados %lu, desboques %lu, "
                  "muestras perdidas %lu, lecturas rápidas fallidas %lu\n",
                  NOMBRE_MODO[modo_isr], tick_isr, hist_lazo, kp_lazo, ki_lazo, (unsigned long)n_trabado,
                  (unsigned long)n_inestable, (unsigned long)muestras_perdidas, (unsigned long)rap_fallas);
    for (int i = 0; i < 2; ++i)
        Serial.printf("# %s: lecturas descartadas desde el último encendido: i2c %lu, saltos %lu, sin lecturas "
                      "rápidas %lu; reinicios del bus por el muestreador %lu\n",
                      NOMBRE[i], (unsigned long)err_i2c[i], (unsigned long)err_salto[i], (unsigned long)err_viejo[i],
                      (unsigned long)rap_reinicios);
}

void ayuda()
{
    Serial.println("# comandos: b <eje> barrido | v <eje> <vel> [modo tick] pase | r <eje> [modo tick] reposo | "
                   "z <eje> centro | s <param> <valores> | p parametros | i info | d apagar | q abortar");
    Serial.println("LISTO");
}

int leer_eje(const char *t)
{
    if (!t) return -1;
    if (!strcmp(t, "0") || !strcasecmp(t, "pan")) return 0;
    if (!strcmp(t, "1") || !strcasecmp(t, "tilt")) return 1;
    return -1;
}

int leer_numeros(double *v, int max_n)
{
    int n = 0;
    for (char *t = strtok(nullptr, " ,\t"); t && n < max_n; t = strtok(nullptr, " ,\t")) v[n++] = atof(t);
    return n;
}

bool tick_valido(double t) { return t >= 10 && t <= 100 && 1000 % (int)t == 0 && t == (int)t; }
bool modo_valido(double m) { return m == 0 || m == 1; }

bool cambiar_param(char *nombre)
{
    double v[MAX_LISTA];
    if (!nombre) return false;
    const int n = leer_numeros(v, MAX_LISTA);
    if (n == 0) return false;
    if (!strcmp(nombre, "modo")) {
        if (!modo_valido(v[0])) return false;
        modo_cfg = (int)v[0];
    } else if (!strcmp(nombre, "tick")) {
        if (!tick_valido(v[0])) return false;
        tick_cfg = (int)v[0];
    } else if (!strcmp(nombre, "hist")) {
        if (v[0] < 0 || v[0] > 2) return false;
        hist_cfg = v[0];
    } else if (!strcmp(nombre, "pi")) {
        if (n < 2 || v[0] < 0 || v[1] < 0) return false;
        kp_cfg = v[0];
        ki_cfg = v[1];
    } else if (!strcmp(nombre, "modos")) {
        for (int k = 0; k < n; ++k)
            if (!modo_valido(v[k])) return false;
        memcpy(modos_l, v, n * sizeof(double));
        n_modos = n;
    } else if (!strcmp(nombre, "ticks")) {
        for (int k = 0; k < n; ++k)
            if (!tick_valido(v[k])) return false;
        memcpy(ticks_l, v, n * sizeof(double));
        n_ticks = n;
    } else if (!strcmp(nombre, "vel")) {
        for (int k = 0; k < n; ++k)
            if (v[k] <= 0 || v[k] > QD_MAX) return false;
        memcpy(vels, v, n * sizeof(double));
        n_vels = n;
    } else if (!strcmp(nombre, "acel")) {
        if (v[0] <= 0 || v[0] > A_LIM) return false;
        acel = v[0];
    } else if (!strcmp(nombre, "tcru")) t_cru_ms = max((uint32_t)v[0], (uint32_t)100);
    else if (!strcmp(nombre, "salto")) t_salto_ms = (uint32_t)v[0];
    else if (!strcmp(nombre, "centro") || !strcmp(nombre, "amp")) {
        const int eje = (int)v[0];
        if (n < 2 || (eje != 0 && eje != 1)) return false;
        (nombre[0] == 'c' ? centro : amplitud)[eje] = v[1];
    } else if (!strcmp(nombre, "vtras")) {
        if (v[0] <= 0 || v[0] > QD_MAX) return false;
        vel_traslado = v[0];
    } else if (!strcmp(nombre, "previo")) t_previo_ms = (uint32_t)v[0];
    else if (!strcmp(nombre, "asent")) t_asent_ms = max((uint32_t)v[0], (uint32_t)50);
    else if (!strcmp(nombre, "reposo")) t_reposo_ms = max((uint32_t)v[0], (uint32_t)100);
    else if (!strcmp(nombre, "rapido")) rapido = v[0] != 0;
    else if (!strcmp(nombre, "filtro")) {
        if (v[0] < -1 || v[0] > 3) return false;
        filtro = (int)v[0];
    } else if (!strcmp(nombre, "decim")) decim = max(0, (int)v[0]);
    else return false;
    return true;
}

void pedir_filtro(int eje, int valor)
{
    req_filtro[eje] = valor;
    for (int k = 0; k < 100 && req_filtro[eje] != -2; ++k) vTaskDelay(1);
}

template <typename F>
void ejecutar(const char *linea, int eje, F prueba)
{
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
    if (filtro >= 0) pedir_filtro(eje, filtro);
    prueba();
    servicio();
    muestreo_rapido(eje, false);
    if (filtro >= 0) pedir_filtro(eje, -1);
    aplicar_cfg(modo_cfg, tick_cfg);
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
    if (c == 'b' || c == 'v' || c == 'r' || c == 'z') {
        const int eje = leer_eje(strtok(nullptr, " ,\t"));
        if (eje < 0) {
            Serial.println("# falta el eje (0/pan o 1/tilt)");
            ayuda();
            return;
        }
        double v[3];
        const int n = leer_numeros(v, 3);
        if (c == 'b') ejecutar(copia, eje, [&] { prueba_barrido(eje); });
        else if (c == 'z') ejecutar(copia, eje, [&] { prueba_centro(eje); });
        else if (c == 'v') {
            if (n < 1 || v[0] <= 0 || v[0] > QD_MAX || (n > 1 && !modo_valido(v[1])) || (n > 2 && !tick_valido(v[2]))) {
                Serial.println("# uso: v <eje> <vel> [modo] [tick]");
                ayuda();
                return;
            }
            const int modo = n > 1 ? (int)v[1] : modo_cfg, tick = n > 2 ? (int)v[2] : tick_cfg;
            ejecutar(copia, eje, [&] { prueba_pase(eje, modo, tick, v[0]); });
        } else {
            if ((n > 0 && !modo_valido(v[0])) || (n > 1 && !tick_valido(v[1]))) {
                Serial.println("# uso: r <eje> [modo] [tick]");
                ayuda();
                return;
            }
            const int modo = n > 0 ? (int)v[0] : modo_cfg, tick = n > 1 ? (int)v[1] : tick_cfg;
            ejecutar(copia, eje, [&] { prueba_reposo(eje, modo, tick); });
        }
        ayuda();
        return;
    }
    switch (c) {
        case 's':
            if (!cambiar_param(strtok(nullptr, " ,\t"))) Serial.println("# parámetro o valor inválido");
            imprimir_param();
            if (drivers_on) aplicar_cfg(modo_cfg, tick_cfg);
            break;
        case 'p': imprimir_cfg(); imprimir_param(); break;
        case 'i': info(); break;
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
    Serial.setTxBufferSize(16384);
    Serial.begin(BAUDIOS_USB);
    for (int i = 0; i < 2; ++i) {
        pinMode(PIN_EN[i], OUTPUT);
        digitalWrite(PIN_EN[i], HIGH);
        for (int pin : {PIN_STEP[i], PIN_DIR[i]}) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }
        pinMode(PIN_FAULT[i], INPUT_PULLUP);
        microstep[i] = 2.0 * M_PI / (PASOS_VUELTA * MICROPASOS * RELACION[i]);
        bus_i2c[i]->begin(PIN_SDA[i], PIN_SCL[i], 400000);
        bus_i2c[i]->setTimeOut(2);
    }
    disableCore0WDT(); // el muestreador rápido casi no suelta el núcleo 0
    cola = xQueueCreate(1024, sizeof(Muestra));
    timer = timerBegin(0, 80, true);
    if (cola == nullptr || timer == nullptr ||
        xTaskCreatePinnedToCore(tarea_lazo, "lazo", 4096, nullptr, configMAX_PRIORITIES - 1, nullptr, 1) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_muestreo, "muestreo", 3072, nullptr, 2, nullptr, 0) != pdPASS) {
        delay(1000);
        esp_restart();
    }
    timerAttachInterrupt(timer, pulso, true);
    timerAlarmWrite(timer, tick_isr, true);
    timerAlarmEnable(timer);

    delay(300);
    Serial.println("# Suavidad de los pasos (DRV8825 a 1/8)");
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
