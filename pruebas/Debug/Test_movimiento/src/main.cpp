// ============================================================
//  Test_movimiento: banco del lazo interno de la ESP32 (sin la Raspberry)
// ============================================================
//  Para qué: descartar (o confirmar) que la oscilación de nivel 4 (~2,8 Hz, ±0,19 rad en el tilt)
//  nace en el lazo interno. Si el encoder sigue a la referencia del plan con ganancia ~1 y pocos ms
//  de retardo a esas frecuencias, quieto no vibra, los escalones no rebotan y no se pierden pasos,
//  la oscilación viene del lazo externo (cámara -> EKF -> MPC).
//
//  Qué es igual al firmware (Proyecto_completo/esp32/src):
//    - Incluidos de allá, no copiados: config.h, parametros.h (constantes, RELACION, KP, KI, límites),
//      pasos.h (generador de pasos), plan.c (ejecutor de planes), protocolo.c, correccion_tilt.h.
//    - Copiado tal cual de main.cpp: angulo(), la ISR pulso(), ciclo_eje() (limitadores, frenado en
//      los topes, PI), encender/apagar ejes, vigilar el nFAULT, la vuelta inicial y la pose en la NVS,
//      el encendido con el primer plan y el apagado tras APAGADO_SIN_PLAN_MS sin planes.
//  Qué cambia: los planes no llegan por la UART. Los arma un "MPC falso" cada 20 ms con una
//  referencia conocida (q_ref), y pasan por la misma codificación de la trama (protocolo_codificar_plan
//  -> protocolo_leer -> protocolo_decodificar_plan, con su cuantización) antes del ejecutor.
//    u_k = a_ref(t_k + Ts/2) + KQ * (q_ref - q_cmd) + KV * (qd_ref - qd_cmd)     (k = 0..9)
//  La corrección (KQ, KV) es lenta (~0,6 Hz) y usa q_cmd, NO el encoder: solo evita que la integración
//  de los planes se corra de q_ref. El único lazo cerrado con el encoder es el del firmware (el PI).
//
//  Qué se mide en cada segmento medido, por eje:
//    e  = q_cmd - q_enc  (lo que el lazo interno no logra seguir; el MPC supone e = 0)
//    er = q_ref - q_cmd  (lo que el camino plan -> ejecutor -> limitadores deforma)
//    deriva = q_enc - posición contada con los pasos dados. La neta (fin - inicio, misma posición)
//      son pasos perdidos: el DRV8825 los pierde de a 4 pasos enteros = 32 micropasos.
//    En los senos, la respuesta en frecuencia de q_enc / q_cmd (ganancia, fase y retardo equivalente).
//    En las esperas tras un movimiento: sobrepaso y tiempo de asentamiento.
//    Además: duración máxima del ciclo del lazo y ticks atrasados.
//
//  ANTES DE EMPEZAR: es el mismo arranque del firmware: la vuelta del motor de cada eje sale de los
//  límites (tilt) o de la pose guardada en la NVS (pan), y el banco la sigue guardando igual que el
//  firmware, así que se puede alternar con él sin perder la vuelta.
//
//  Comandos (una línea, termina con Enter; eje = 0/pan, 1/tilt, 2/ambos):
//    quieto <eje> [seg=10]                mantiene el eje quieto en su centro
//    seno <eje> <f_hz> <amp_rad> [ciclos=10]   seno alrededor del centro (sin recortar: si pasa
//                                         QD_MAX o U_MAX los limitadores lo recortan, como al MPC)
//    barrido <eje> [amp_max=0.1]          senos a cada frecuencia de la lista; la amplitud se achica
//                                         para no pasar 0,8 QD_MAX ni 0,8 U_MAX (respuesta en frecuencia)
//    escalon <eje> <amp> [vel=1.8] [acel=80]   centro -> +amp -> centro -> -amp -> centro, perfiles
//                                         trapezoidales agresivos como los del MPC, 1 s quieto entre ellos
//    manual <eje>                         drivers apagados: muestra las vueltas del motor mientras se gira
//                                         el eje a mano (para medir la RELACION). Termina con q
//    s <param> <valores>                  cambia un parámetro (p para verlos): centro <eje> <q>,
//                                         frec <lista Hz>, adelanto <ms>, jitter <ms>, perdida <0-1>,
//                                         corr <kq> <kv>, decim <ms>, tras <vel> <acel>
//    p  parámetros     i  estado     d  apaga los drivers     h  ayuda     q  aborta la prueba
//
//  Formato (campos separados por comas; ángulos en mrad salvo que se diga otra cosa):
//    LISTO / INICIO,<comando> / FIN,<comando>,<ok|abort> / ABORT,<motivo> / # texto
//    CFG,<relacion_pan>,<relacion_tilt>,<kp>,<ki>,<tau>,<qd_max>,<u_max>,<a_lim>
//    SEG,<n>,<etiqueta>,<t0_ms>,<dur_ms>,<medir>,<f_hz>
//    M,<t_ms>,<seg>,<q_ref0>,<q_cmd0>,<q_enc0>,<pos0>,<q_ref1>,<q_cmd1>,<q_enc1>,<pos1>
//        cada decim ms (q en urad, pos en micropasos; t desde el origen de la referencia)
//    R,<seg>,<etiqueta>,<eje>,<n_ms>,<rms_e>,<max_e>,<rms_er>,<max_er>,<pp_enc>,<sobrepaso>,
//      <t_asent_ms>,<cruces_e>,<micropasos_s>,<deriva_pp_upasos>,<deriva_neta_upasos>
//    F,<seg>,<eje>,<f_hz>,<amp_ref>,<amp_cmd>,<amp_enc>,<gan_enc_cmd>,<fase_enc_cmd_deg>,
//      <retardo_ms>,<gan_cmd_ref>,<fase_cmd_ref_deg>
//    T,<ciclo_max_us>,<ciclos_sobre_800us>,<ticks_atrasados>,<muestras_perdidas>,<planes>,<planes_rechazados>
//    MAN,<eje>,<vueltas_motor>,<grados_eje>
// ============================================================
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <driver/timer.h>
#include <esp_timer.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// Del firmware (ver platformio.ini):
#include "config.h"
#include "correccion_tilt.h"
#include "pasos.h"
#include "plan.h"
#include "protocolo.h"

static_assert(A_LIM >= U_MAX, "el limitador de aceleracion recortaria los planes del MPC");
static_assert(A_FRENADO >= U_MAX, "el freno de los topes actuaria antes que el frenado que planifica el MPC");
static_assert(1000 % TICK_PASOS_US == 0 && TICK_PASOS_US >= 10, "TICK_PASOS_US debe dividir a 1000 (y no bajar de 10 us)");

// ------------------------------------------------------------
// Parámetros del banco (se cambian con "s")
// ------------------------------------------------------------
const uint32_t BAUDIOS_USB = 921600;
#define MAX_SEG 64
#define MAX_FREC 16
#define BANDA_UPASOS 1.5     // banda del tiempo de asentamiento (micropasos)
#define MARGEN_PRUEBA 0.03   // rad: las pruebas no se acercan a menos de esto del límite - MARGEN_LIMITE
#define E_DESBOCADO 0.3      // rad: con más error se aborta (el eje no sigue)
#define COLA_MS 300          // planes que se siguen enviando tras el último segmento

double centro[2] = {0.0, 0.5 * (Q_MIN_TILT + Q_MAX_TILT)};
double frec[MAX_FREC] = {0.5, 1.0, 1.5, 2.0, 2.5, 2.8, 3.0, 3.5, 4.0, 5.0, 6.0};
int n_frec = 11;
int adelanto_ms = 10;   // t_inicio del plan - su llegada (real: t_estado + 20 ms - cálculo del MPC)
int jitter_ms = 0;      // llegada de cada plan: +- esto al azar
double perdida = 0.0;   // fracción de planes que no llegan
double KQ = 16.0, KV = 8.0; // corrección lenta de la referencia (wn = 4 rad/s, zeta = 1)
int decim = 2;          // muestras M cada decim ms (0: sin muestras)
double vel_tras = 0.5, acel_tras = 20.0; // traslados entre segmentos
const int PERIODO_PLAN_MS = 20; // como el MPC (50 fps)

namespace {
// ==========================================================================================
// Copia del firmware (Proyecto_completo/esp32/src/main.cpp): mismos nombres y mismo código.
// ==========================================================================================
const uint8_t AS5600 = 0x36;
const uint8_t AS5600_REG_ANG = 0x0C;
TwoWire *bus_i2c[2] = {&Wire, &Wire1};
const int32_t TICKS_MS = 1000 / TICK_PASOS_US;
Pasos gen[2];
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool habilitado[2] = {false, false};
TaskHandle_t lazo = nullptr;
double microstep[2];
volatile bool enc_ok[2] = {false, false};
bool visto[2] = {false, false};
int fallas[2] = {0, 0};
bool drv_ok[2] = {true, true};
int drv_bajo[2] = {0, 0}, drv_alto[2] = {0, 0};
bool motores = false;
int64_t t_ultimo_plan = 0;
int raw_val_previo[2] = {CERO_ENC[0], CERO_ENC[1]};
int vueltas[2] = {0, 0};
volatile int cuentas_motor[2] = {0, 0};
Preferences nvs;
int pose_guardada[2] = {0, 0};
double q_cmd[2], qd_cmd[2];
double e_lento[2];
double integral[2] = {0, 0};
Ejecutor ej;
Lector lector;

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
            apagar_eje(i);
        }
    }
    double cuentas = 4096.0 * vueltas[i] + raw_val_previo[i] - CERO_ENC[i];
    cuentas_motor[i] = (int)cuentas;
    if (i == 1) cuentas -= error_tilt(raw_val_previo[i]);
    return SIGNO_ENC[i] * cuentas * (2.0 * M_PI / 4096.0) / RELACION[i];
}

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

const double MARGEN_VUELTA = 0.05;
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

void resincronizar(int i, int raw_val)
{
    if (visto[i]) {
        acumular(i, raw_val);
    } else {
        raw_val_previo[i] = raw_val;
        vueltas[i] = vuelta_inicial(i, raw_val);
        visto[i] = true;
    }
    fallas[i] = 0;
    enc_ok[i] = true;
    encender_eje(i, angulo(i));
}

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

void ciclo_eje(int i, double qd_ref, double q_enc)
{
    const double dt = DT_EJECUTOR;
    const double q_min = i == 0 ? Q_MIN_PAN : Q_MIN_TILT;
    const double q_max = i == 0 ? Q_MAX_PAN : Q_MAX_TILT;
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
    integral[i] += KI * e_lento[i] * dt;
    integral[i] = constrain(integral[i], -4 * microstep[i], 4 * microstep[i]);
    const double x = (q_cmd[i] + KP * e_lento[i] + integral[i]) / microstep[i];
    portENTER_CRITICAL(&mux);
    pasos_pedir(&gen[i], x + qd_cmd[i] * dt / microstep[i]);
    portEXIT_CRITICAL(&mux);
}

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

// ==========================================================================================
// Banco: referencia por segmentos, "MPC falso" y métricas.
// ==========================================================================================
const char *NOMBRE[2] = {"PAN", "TILT"};
enum { ESPERA, TRAPECIO, SENO };

// Un segmento: lo mismo en el tiempo para los dos ejes; cada eje con su tipo.
struct SegEje {
    uint8_t tipo;
    double q0, q1;        // inicio y fin (q1 = NAN en TRAPECIO: se queda donde está)
    double v, a;          // TRAPECIO: velocidad y aceleración máximas
    double ta, tc, vp, T; // TRAPECIO: tiempos de aceleración y crucero, velocidad pico, duración
    double c, A;          // SENO: q = c - A cos(w t) (arranca y termina en c - A con qd = 0)
    double dir;           // ESPERA tras un TRAPECIO: sentido del movimiento (para el sobrepaso)
};
struct Seg {
    SegEje e[2];
    double w;          // SENO: rad/s
    double ciclos;     // SENO
    double dur_s;      // ESPERA: duración pedida
    int64_t t0, dur;   // us (t0 absoluto en el reloj de la ESP32), los fija activar()
    bool medir;
    char etq[12];
};
// Métricas de un segmento medido, por eje.
struct Met {
    uint32_t n;
    double s_e2, max_e, s_er2, max_er;
    double enc_min, enc_max;
    double d0, dmin, dmax, dfin; // deriva (micropasos)
    double sobrepaso;
    int64_t t_asent_us;
    int cruces, signo_prev;
    uint32_t pasos;
    int32_t pos_prev;
    double zr_c, zr_s, zc_c, zc_s, ze_c, ze_s; // proyecciones de Fourier (SENO)
};

Seg segs[MAX_SEG];
int nseg = 0;
Met met[MAX_SEG][2];
int mask_prueba = 0;          // ejes medidos (bit 0 pan, bit 1 tilt)
char cmd_prueba[64] = "";
double fin_prev[2];           // fin del último segmento armado (solo para las comprobaciones)

// Estado de la prueba (lo maneja tarea_lazo; loop() solo pide y lee al terminar)
volatile bool req_prueba = false, req_abortar = false, req_apagar = false;
volatile bool prueba_activa = false, prueba_fin = false;
volatile bool modo_manual = false;
char motivo_abort[48] = "";
int64_t T0 = 0, T_fin = 0;    // origen y fin de la referencia (us)
int64_t base_plan = 0, llegada_plan = 0;
uint16_t id_plan = 0;
volatile uint32_t n_planes = 0, n_rechazados = 0;
volatile uint32_t ciclo_max_us = 0, n_largos = 0, n_atrasados = 0, muestras_perdidas = 0;

struct Muestra {
    int32_t t_ms;
    uint8_t seg;
    int32_t qr[2], qc[2], qe[2], pos[2];
};
QueueHandle_t cola = nullptr;

// -------------------------------------------------------------
// Referencia
void trap_tiempos(SegEje &s)
{
    const double D = fabs(s.q1 - s.q0);
    if (D <= 0.0) {
        s.ta = s.tc = s.vp = s.T = 0.0;
    } else if (D * s.a < s.v * s.v) { // triangular: no alcanza la velocidad máxima
        s.ta = sqrt(D / s.a);
        s.tc = 0.0;
        s.vp = s.a * s.ta;
    } else {
        s.ta = s.v / s.a;
        s.tc = D / s.v - s.ta;
        s.vp = s.v;
    }
    s.T = 2.0 * s.ta + s.tc;
}

void eval_seg(const Seg &g, int i, double t, double &q, double &qd, double &a)
{
    const SegEje &s = g.e[i];
    q = s.q0;
    qd = a = 0.0;
    if (t <= 0.0) return;
    if (s.tipo == TRAPECIO) {
        const double sg = s.q1 >= s.q0 ? 1.0 : -1.0;
        double x, v, ac;
        if (t < s.ta) {
            x = 0.5 * s.a * t * t; v = s.a * t; ac = s.a;
        } else if (t < s.ta + s.tc) {
            x = 0.5 * s.a * s.ta * s.ta + s.vp * (t - s.ta); v = s.vp; ac = 0.0;
        } else if (t < s.T) {
            const double tr = s.T - t;
            x = fabs(s.q1 - s.q0) - 0.5 * s.a * tr * tr; v = s.a * tr; ac = -s.a;
        } else {
            x = fabs(s.q1 - s.q0); v = 0.0; ac = 0.0;
        }
        q = s.q0 + sg * x; qd = sg * v; a = sg * ac;
    } else if (s.tipo == SENO) {
        const double tf = min(t, g.ciclos * 2.0 * M_PI / g.w);
        const double th = g.w * tf;
        q = s.c - s.A * cos(th);
        if (t < g.ciclos * 2.0 * M_PI / g.w) {
            qd = s.A * g.w * sin(th);
            a = s.A * g.w * g.w * cos(th);
        }
    }
}

// Fin de un segmento (dónde queda el eje i).
double fin_seg(const Seg &g, int i)
{
    const SegEje &s = g.e[i];
    if (s.tipo == TRAPECIO) return s.q1;
    if (s.tipo == SENO) return s.c - s.A;
    return s.q0;
}

int seg_en(int64_t t)
{
    for (int k = 0; k < nseg; ++k)
        if (t < segs[k].t0 + segs[k].dur) return k;
    return nseg - 1;
}

void ref(int i, int64_t t, double &q, double &qd, double &a)
{
    if (t < T0) {
        q = segs[0].e[i].q0; qd = a = 0.0;
        return;
    }
    const int k = seg_en(t);
    eval_seg(segs[k], i, (t - segs[k].t0) * 1e-6, q, qd, a);
}

// Fija los inicios (q0) desde la pose actual y los tiempos de todos los segmentos (en tarea_lazo).
void activar(int64_t ahora)
{
    double q[2] = {q_cmd[0], q_cmd[1]};
    T0 = ahora + 1000LL * adelanto_ms;
    int64_t t = T0;
    double dir_prev[2] = {0, 0};
    for (int k = 0; k < nseg; ++k) {
        Seg &g = segs[k];
        double dur = 0.0;
        for (int i = 0; i < 2; ++i) {
            SegEje &s = g.e[i];
            s.q0 = q[i];
            s.dir = 0.0;
            if (s.tipo == TRAPECIO) {
                if (isnan(s.q1)) s.q1 = s.q0;
                trap_tiempos(s);
                dur = max(dur, s.T);
                dir_prev[i] = s.q1 > s.q0 ? 1.0 : (s.q1 < s.q0 ? -1.0 : 0.0);
            } else if (s.tipo == ESPERA) {
                s.dir = dir_prev[i];
                dir_prev[i] = 0.0;
            } else {
                dir_prev[i] = 0.0;
            }
            q[i] = fin_seg(g, i);
        }
        if (g.e[0].tipo == SENO || g.e[1].tipo == SENO) dur = max(dur, g.ciclos * 2.0 * M_PI / g.w);
        dur = max(dur, g.dur_s);
        g.t0 = t;
        g.dur = (int64_t)llround(dur * 1e6);
        t += g.dur;
    }
    T_fin = t;
    base_plan = ahora;
    llegada_plan = ahora;
    memset(met, 0, sizeof(met));
    ciclo_max_us = n_largos = n_atrasados = muestras_perdidas = 0;
    n_planes = n_rechazados = 0;
    motivo_abort[0] = 0;
}

// -------------------------------------------------------------
// "MPC falso": arma el plan que llega en "ahora" y lo pasa por la trama de la UART al ejecutor.
bool enviar_plan(int64_t ahora, int64_t t_inicio)
{
    Plan p;
    p.id = ++id_plan;
    p.t_inicio = t_inicio;
    double corr[2];
    for (int i = 0; i < 2; ++i) {
        double qr, qdr, ar;
        ref(i, ahora, qr, qdr, ar);
        corr[i] = KQ * (qr - q_cmd[i]) + KV * (qdr - qd_cmd[i]);
    }
    for (int k = 0; k < HORIZONTE_MPC; ++k) {
        const int64_t tm = t_inicio + (int64_t)k * TS_PLAN_US + TS_PLAN_US / 2;
        for (int i = 0; i < 2; ++i) {
            double qr, qdr, ar;
            ref(i, tm, qr, qdr, ar);
            p.U[k][i] = (float)constrain(ar + corr[i], -U_MAX, U_MAX);
        }
    }
    uint8_t buf[PROTOCOLO_LARGO_MAX];
    const int n = protocolo_codificar_plan(&p, U_MAX, buf);
    bool aceptado = false;
    for (int b = 0; b < n; ++b)
        if (protocolo_leer(&lector, buf[b]) == PROTOCOLO_PLAN) {
            Plan r;
            protocolo_decodificar_plan(&lector, U_MAX, &r);
            aceptado = ejecutor_recibir(&ej, &r, ahora) != 0;
        }
    n_planes++;
    if (!aceptado) n_rechazados++;
    return aceptado;
}

int jitter_us()
{
    if (jitter_ms <= 0) return 0;
    return (int)(esp_random() % (2000u * jitter_ms + 1)) - 1000 * jitter_ms;
}

// -------------------------------------------------------------
// Métricas de un tick (antes de ciclo_eje: q_cmd, q_enc y q_ref son del mismo instante "ahora").
void medir(int64_t ahora, const double q_enc[2])
{
    const int k = seg_en(ahora);
    const Seg &g = segs[k];
    const double t = (ahora - g.t0) * 1e-6;
    for (int i = 0; i < 2; ++i) {
        if (!(mask_prueba & (1 << i))) continue;
        Met &m = met[k][i];
        double qr, qdr, ar;
        eval_seg(g, i, t, qr, qdr, ar);
        int32_t pos;
        portENTER_CRITICAL(&mux);
        pos = gen[i].pos;
        portEXIT_CRITICAL(&mux);
        const double e = q_cmd[i] - q_enc[i];
        const double er = qr - q_cmd[i];
        const double d = (q_enc[i] - pos * microstep[i]) / microstep[i];
        if (m.n == 0) {
            m.enc_min = m.enc_max = q_enc[i];
            m.d0 = m.dmin = m.dmax = d;
            m.pos_prev = pos;
            m.signo_prev = 0;
            m.t_asent_us = 0;
        }
        m.n++;
        m.s_e2 += e * e;
        m.max_e = max(m.max_e, fabs(e));
        m.s_er2 += er * er;
        m.max_er = max(m.max_er, fabs(er));
        m.enc_min = min(m.enc_min, q_enc[i]);
        m.enc_max = max(m.enc_max, q_enc[i]);
        m.dmin = min(m.dmin, d);
        m.dmax = max(m.dmax, d);
        m.dfin = d;
        m.pasos += abs(pos - m.pos_prev);
        m.pos_prev = pos;
        // Cruces de e por cero (con banda de medio micropaso): oscilación del error del lazo interno.
        const double banda = 0.5 * microstep[i];
        const int sg = e > banda ? 1 : (e < -banda ? -1 : 0);
        if (sg != 0) {
            if (m.signo_prev != 0 && sg != m.signo_prev) m.cruces++;
            m.signo_prev = sg;
        }
        if (g.e[i].tipo == ESPERA) {
            if (g.e[i].dir != 0.0) m.sobrepaso = max(m.sobrepaso, g.e[i].dir * (q_enc[i] - g.e[i].q0));
            if (fabs(e) > BANDA_UPASOS * microstep[i]) m.t_asent_us = ahora - g.t0;
        }
        if (g.e[i].tipo == SENO) {
            const double th = fmod(g.w * t, 2.0 * M_PI);
            const double c = cos(th), s = sin(th);
            const double c0 = g.e[i].c;
            m.zr_c += (qr - c0) * c; m.zr_s += (qr - c0) * s;
            m.zc_c += (q_cmd[i] - c0) * c; m.zc_s += (q_cmd[i] - c0) * s;
            m.ze_c += (q_enc[i] - c0) * c; m.ze_s += (q_enc[i] - c0) * s;
        }
    }
}

void terminar(const char *motivo)
{
    if (motivo != nullptr && motivo_abort[0] == 0) strlcpy(motivo_abort, motivo, sizeof(motivo_abort));
    prueba_activa = false;
    prueba_fin = true;
}

// ==========================================================================================
// Tarea del lazo: la del firmware, con los planes del "MPC falso" en vez de la UART.
// ==========================================================================================
void tarea_lazo(void *)
{
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const int64_t t0 = esp_timer_get_time();
    int64_t t_tick_previo = t0;
    bool primero = true;
    int ticks_muestra = 0;

    for (;;) {
        if (!primero) ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(10));
        primero = false;
        const int64_t t_tick = esp_timer_get_time();
        const bool atrasado = t_tick - t_tick_previo > ATRASO_MAX_US;
        t_tick_previo = t_tick;
        if (atrasado) ulTaskNotifyTake(pdTRUE, 0);
        const int64_t ahora = t0 + 1000 * ((esp_timer_get_time() - t0 + 500) / 1000);

        // 0. Pedidos de loop():
        if (req_apagar) {
            req_apagar = false;
            if (prueba_activa) terminar("apagado (d)");
            motores = false;
            for (int i = 0; i < 2; ++i) apagar_eje(i);
        }
        if (req_prueba && !prueba_activa) {
            req_prueba = false;
            activar(ahora);
            prueba_activa = true;
        }
        if (prueba_activa && req_abortar) {
            req_abortar = false;
            terminar("abortada (q)");
        }

        // 1. Planes: del "MPC falso" (en el firmware, de la UART).
        bool plan_nuevo = false;
        if (prueba_activa && ahora >= llegada_plan && base_plan <= T_fin + 1000LL * COLA_MS) {
            const int64_t t_inicio = base_plan + 1000LL * adelanto_ms;
            const bool llega = perdida <= 0.0 || (esp_random() / 4294967296.0) >= perdida;
            if (llega && enviar_plan(ahora, t_inicio)) plan_nuevo = true;
            base_plan += 1000LL * PERIODO_PLAN_MS;
            llegada_plan = base_plan + jitter_us();
        }

        // 2. Encoders y aceleración del plan vigente (= firmware):
        const double q_enc[2] = {angulo(0), angulo(1)};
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
        ejecutor_aceleracion(&ej, ahora, qd_cmd, DT_EJECUTOR, u);

        // 3. Medición (en vez del estado a la Raspberry):
        if (prueba_activa) {
            if (atrasado) n_atrasados++;
            for (int i = 0; i < 2; ++i) {
                if (!(mask_prueba & (1 << i))) continue;
                if (!enc_ok[i]) terminar(i == 0 ? "se perdio el encoder del PAN" : "se perdio el encoder del TILT");
                else if (!drv_ok[i]) terminar(i == 0 ? "nFAULT del driver del PAN" : "nFAULT del driver del TILT");
                // Solo en segmentos medidos: el traslado del principio incluye el resbalón del tilt al
                // encender los drivers (ver SALTO_MAX_ENC en config.h), que se mide en "inicio".
                else if (motores && ahora >= T0 && ahora < T_fin && segs[seg_en(ahora)].medir &&
                         fabs(q_cmd[i] - q_enc[i]) > E_DESBOCADO) terminar(i == 0 ? "el PAN no sigue (desbocado)" : "el TILT no sigue (desbocado)");
            }
        }
        if (prueba_activa && ahora >= T0) {
            if (ahora < T_fin && segs[seg_en(ahora)].medir) medir(ahora, q_enc);
            if (decim > 0 && ++ticks_muestra >= decim) {
                ticks_muestra = 0;
                Muestra m;
                m.t_ms = (int32_t)((ahora - T0) / 1000);
                m.seg = (uint8_t)(ahora < T_fin ? seg_en(ahora) : 255);
                for (int i = 0; i < 2; ++i) {
                    double qr, qdr, ar;
                    ref(i, ahora, qr, qdr, ar);
                    m.qr[i] = (int32_t)lround(qr * 1e6);
                    m.qc[i] = (int32_t)lround(q_cmd[i] * 1e6);
                    m.qe[i] = (int32_t)lround(q_enc[i] * 1e6);
                    m.pos[i] = gen[i].pos;
                }
                if (xQueueSend(cola, &m, 0) != pdTRUE) muestras_perdidas++;
            }
            if (ahora > T_fin + 1000LL * (COLA_MS + 300)) terminar(nullptr);
        }

        // 4. Referencia de cada eje (= firmware):
        for (int i = 0; i < 2; ++i) {
            if (!enc_ok[i] || !drv_ok[i]) continue;
            if (!motores) {
                q_cmd[i] = q_enc[i];
                qd_cmd[i] = 0.0;
                continue;
            }
            ciclo_eje(i, qd_cmd[i] + u[i] * DT_EJECUTOR, q_enc[i]);
        }

        if (prueba_activa && ahora >= T0) { // sin el tick de activar() (borra las métricas: no es del firmware)
            const uint32_t dur = (uint32_t)(esp_timer_get_time() - t_tick);
            if (dur > ciclo_max_us) ciclo_max_us = dur;
            if (dur > 800) n_largos++;
        }
    }
}

// ==========================================================================================
// Armado de las pruebas (en loop(), con la prueba anterior terminada)
// ==========================================================================================
bool dentro(int i, double q)
{
    const double lo = (i == 0 ? Q_MIN_PAN : Q_MIN_TILT) + MARGEN_LIMITE + MARGEN_PRUEBA;
    const double hi = (i == 0 ? Q_MAX_PAN : Q_MAX_TILT) - MARGEN_LIMITE - MARGEN_PRUEBA;
    if (q >= lo && q <= hi) return true;
    Serial.printf("# %s: %.3f rad queda fuera del recorrido de prueba [%.3f, %.3f]\n", NOMBRE[i], q, lo, hi);
    return false;
}

Seg *nuevo_seg(const char *etq, bool medir_seg)
{
    if (nseg >= MAX_SEG) return nullptr;
    Seg &g = segs[nseg++];
    memset(&g, 0, sizeof(g));
    strlcpy(g.etq, etq, sizeof(g.etq));
    g.medir = medir_seg;
    for (int i = 0; i < 2; ++i) g.e[i].tipo = ESPERA;
    return &g;
}

// Traslado (o movimiento medido) a q[i] (NAN: el eje se queda donde está).
bool add_trap(const double q[2], double v, double a, const char *etq, bool medir_seg)
{
    Seg *g = nuevo_seg(etq, medir_seg);
    if (g == nullptr) return false;
    for (int i = 0; i < 2; ++i) {
        g->e[i].tipo = TRAPECIO;
        g->e[i].q1 = q[i];
        g->e[i].v = v;
        g->e[i].a = a;
        if (!isnan(q[i])) {
            if (!dentro(i, q[i])) return false;
            fin_prev[i] = q[i];
        }
    }
    return true;
}

bool add_espera(double s, const char *etq, bool medir_seg)
{
    Seg *g = nuevo_seg(etq, medir_seg);
    if (g == nullptr) return false;
    g->dur_s = s;
    return true;
}

// Seno en los ejes de mask alrededor de c[i] (los otros quietos). Lleva antes el eje a c - A.
bool add_seno(int mask, double f, double A, double ciclos, double ciclos_previos)
{
    double q[2] = {NAN, NAN};
    for (int i = 0; i < 2; ++i)
        if (mask & (1 << i)) {
            if (!dentro(i, centro[i] - A) || !dentro(i, centro[i] + A)) return false;
            q[i] = centro[i] - A;
        }
    if (!add_trap(q, vel_tras, acel_tras, "tras", false) || !add_espera(0.3, "previo", false)) return false;
    for (int r = 0; r < 2; ++r) {
        const double n = r == 0 ? ciclos_previos : ciclos;
        if (n <= 0) continue;
        Seg *g = nuevo_seg(r == 0 ? "seno_prev" : "seno", r == 1);
        if (g == nullptr) return false;
        g->w = 2.0 * M_PI * f;
        g->ciclos = n;
        for (int i = 0; i < 2; ++i)
            if (mask & (1 << i)) {
                g->e[i].tipo = SENO;
                g->e[i].c = centro[i];
                g->e[i].A = A;
            }
    }
    return true;
}

// Todas empiezan llevando los dos ejes a su centro.
bool empezar(int mask, const char *cmd)
{
    nseg = 0;
    mask_prueba = mask;
    strlcpy(cmd_prueba, cmd, sizeof(cmd_prueba));
    for (int i = 0; i < 2; ++i)
        if (!enc_ok[i]) {
            Serial.printf("# %s sin encoder: no se puede probar\n", NOMBRE[i]);
            return false;
        }
    // "tras" incluye el encendido de los drivers; "inicio" (medido) muestra el error que dejó: si
    // el tilt resbaló al encender, q_cmd - q_enc queda corrido y el PI solo corrige una parte.
    return add_trap(centro, vel_tras, acel_tras, "tras", false) && add_espera(1.0, "inicio", true);
}

bool armar_quieto(int mask, double s, const char *cmd)
{
    return empezar(mask, cmd) && add_espera(s, "quieto", true);
}

bool armar_seno(int mask, double f, double A, double ciclos, const char *cmd)
{
    if (f <= 0 || A <= 0 || ciclos <= 0) return false;
    const double w = 2 * M_PI * f;
    if (A * w > QD_MAX || A * w * w > U_MAX)
        Serial.printf("# OJO: pide %.2f rad/s y %.0f rad/s^2 (topes %.1f y %.0f): los limitadores lo recortan\n",
                      A * w, A * w * w, QD_MAX, U_MAX);
    return empezar(mask, cmd) && add_seno(mask, f, A, ciclos, 1) && add_trap(centro, vel_tras, acel_tras, "tras", false);
}

bool armar_barrido(int mask, double amp, const char *cmd)
{
    if (!empezar(mask, cmd)) return false;
    for (int k = 0; k < n_frec; ++k) {
        const double w = 2 * M_PI * frec[k];
        const double A = min(amp, min(0.8 * QD_MAX / w, 0.8 * U_MAX / (w * w)));
        const double ciclos = max(3.0, ceil(2.0 * frec[k]));
        if (!add_seno(mask, frec[k], A, ciclos, 1)) return false;
    }
    return add_trap(centro, vel_tras, acel_tras, "tras", false);
}

bool armar_escalon(int mask, double A, double v, double a, const char *cmd)
{
    if (!empezar(mask, cmd)) return false;
    const double paso[4] = {A, 0.0, -A, 0.0};
    for (int k = 0; k < 4; ++k) {
        double q[2] = {NAN, NAN};
        for (int i = 0; i < 2; ++i)
            if (mask & (1 << i)) q[i] = centro[i] + paso[k];
        if (!add_trap(q, v, a, "mov", true) || !add_espera(1.0, "asent", true)) return false;
    }
    return true;
}

// ==========================================================================================
// Salida (en loop())
// ==========================================================================================
void imprimir_cfg()
{
    Serial.printf("CFG,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,%.1f,%.1f\n", RELACION[0], RELACION[1], (double)KP, (double)KI,
                  (double)TAU_CORRECCION, (double)QD_MAX, (double)U_MAX, (double)A_LIM);
}

void imprimir_param()
{
    Serial.printf("# centro: pan %.3f, tilt %.3f rad\n", centro[0], centro[1]);
    Serial.printf("# frec:");
    for (int k = 0; k < n_frec; ++k) Serial.printf(" %.2f", frec[k]);
    Serial.printf(" Hz\n# adelanto %d ms, jitter %d ms, perdida %.2f, corr kq %.1f kv %.1f, decim %d ms, tras %.2f rad/s %.0f rad/s^2\n",
                  adelanto_ms, jitter_ms, perdida, KQ, KV, decim, vel_tras, acel_tras);
    imprimir_cfg();
}

void imprimir_estado()
{
    for (int i = 0; i < 2; ++i)
        Serial.printf("# %s: encoder %s, driver %s, habilitado %d, q_cmd %.4f rad, cuentas %d, pose NVS %d\n", NOMBRE[i],
                      enc_ok[i] ? "ok" : "PERDIDO", drv_ok[i] ? "ok" : "EN FALLA", (int)habilitado[i], q_cmd[i],
                      cuentas_motor[i], pose_guardada[i]);
    Serial.printf("# motores %s\n", motores ? "encendidos" : "apagados");
}

void imprimir_ayuda()
{
    Serial.println("# quieto <eje> [seg] | seno <eje> <f> <amp> [ciclos] | barrido <eje> [amp_max]");
    Serial.println("# escalon <eje> <amp> [vel] [acel] | manual <eje> | s <param> <valores> | p | i | d | h | q");
    Serial.println("# eje: 0/pan, 1/tilt, 2/ambos");
}

void imprimir_resultados()
{
    for (int k = 0; k < nseg; ++k)
        Serial.printf("SEG,%d,%s,%lld,%lld,%d,%.3f\n", k, segs[k].etq, (segs[k].t0 - T0) / 1000, segs[k].dur / 1000,
                      (int)segs[k].medir, segs[k].w / (2 * M_PI));
    for (int k = 0; k < nseg; ++k) {
        if (!segs[k].medir) continue;
        for (int i = 0; i < 2; ++i) {
            const Met &m = met[k][i];
            if (!(mask_prueba & (1 << i)) || m.n == 0) continue;
            Serial.printf("R,%d,%s,%d,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%lld,%d,%.1f,%.1f,%.1f\n", k, segs[k].etq, i, m.n,
                          1e3 * sqrt(m.s_e2 / m.n), 1e3 * m.max_e, 1e3 * sqrt(m.s_er2 / m.n), 1e3 * m.max_er,
                          1e3 * (m.enc_max - m.enc_min), 1e3 * m.sobrepaso, m.t_asent_us / 1000, m.cruces,
                          m.pasos * 1000.0 / m.n, m.dmax - m.dmin, m.dfin - m.d0);
            if (segs[k].e[i].tipo == SENO) {
                const double f = segs[k].w / (2 * M_PI);
                // Z = sum x (cos - j sin): para x = A cos(th - fi), Z ~ A e^{-j fi}
                const double ar = hypot(m.zr_c, m.zr_s), ac = hypot(m.zc_c, m.zc_s), ae = hypot(m.ze_c, m.ze_s);
                const double fr = atan2(-m.zr_s, m.zr_c), fc = atan2(-m.zc_s, m.zc_c), fe = atan2(-m.ze_s, m.ze_c);
                double d_ec = fe - fc, d_cr = fc - fr;
                d_ec = atan2(sin(d_ec), cos(d_ec));
                d_cr = atan2(sin(d_cr), cos(d_cr));
                const double esc = 2.0 / m.n;
                Serial.printf("F,%d,%d,%.3f,%.3f,%.3f,%.3f,%.4f,%.2f,%.2f,%.4f,%.2f\n", k, i, f, 1e3 * esc * ar,
                              1e3 * esc * ac, 1e3 * esc * ae, ae / ac, d_ec * 180 / M_PI, -d_ec / (2 * M_PI * f) * 1e3,
                              ac / ar, d_cr * 180 / M_PI);
            }
        }
    }
    Serial.printf("T,%u,%u,%u,%u,%u,%u\n", ciclo_max_us, n_largos, n_atrasados, muestras_perdidas, n_planes, n_rechazados);
    // Resumen para leer en el monitor
    Serial.println("# ---- resumen (referencia: la oscilacion de nivel 4 fue ~2,8 Hz y +-190 mrad en el tilt) ----");
    for (int i = 0; i < 2; ++i) {
        if (!(mask_prueba & (1 << i))) continue;
        double peor_e = 0, peor_deriva = 0, peor_sobre = 0;
        for (int k = 0; k < nseg; ++k)
            if (segs[k].medir && met[k][i].n) {
                peor_e = max(peor_e, met[k][i].max_e);
                peor_deriva = max(peor_deriva, fabs(met[k][i].dfin - met[k][i].d0));
                peor_sobre = max(peor_sobre, met[k][i].sobrepaso);
            }
        Serial.printf("# %s: |q_cmd - q_enc| max %.2f mrad, sobrepaso max %.2f mrad, deriva neta max %.1f micropasos%s\n",
                      NOMBRE[i], 1e3 * peor_e, 1e3 * peor_sobre, peor_deriva,
                      peor_deriva > 16 ? "  <-- PASOS PERDIDOS?" : "");
    }
    Serial.printf("# ciclo del lazo: max %u us, %u sobre 800 us, %u ticks atrasados; muestras perdidas %u\n", ciclo_max_us,
                  n_largos, n_atrasados, muestras_perdidas);
}

// ==========================================================================================
// Comandos
// ==========================================================================================
int leer_eje(const char *s)
{
    if (s == nullptr) return -1;
    if (!strcmp(s, "0") || !strcasecmp(s, "pan")) return 1;
    if (!strcmp(s, "1") || !strcasecmp(s, "tilt")) return 2;
    if (!strcmp(s, "2") || !strcasecmp(s, "ambos")) return 3;
    return -1;
}

double num(char *s, double def) { return s ? atof(s) : def; }

int eje_manual = -1;
double vueltas_manual0 = 0.0;

void comando(char *linea)
{
    char copia[64];
    strlcpy(copia, linea, sizeof(copia));
    char *c = strtok(linea, " \t");
    if (c == nullptr) return;
    if (prueba_activa || req_prueba || modo_manual) {
        Serial.println("# hay una prueba en curso (q para terminarla)");
        return;
    }
    char *a1 = strtok(nullptr, " \t"), *a2 = strtok(nullptr, " \t"), *a3 = strtok(nullptr, " \t"),
         *a4 = strtok(nullptr, " \t");
    bool ok = false, es_prueba = true;
    int mask = leer_eje(a1);
    if (!strcmp(c, "quieto") && mask > 0) ok = armar_quieto(mask, num(a2, 10.0), copia);
    else if (!strcmp(c, "seno") && mask > 0 && a2 && a3) ok = armar_seno(mask, atof(a2), atof(a3), num(a4, 10.0), copia);
    else if (!strcmp(c, "barrido") && mask > 0) ok = armar_barrido(mask, num(a2, 0.1), copia);
    else if (!strcmp(c, "escalon") && mask > 0 && a2) ok = armar_escalon(mask, atof(a2), num(a3, 0.9 * QD_MAX), num(a4, 80.0), copia);
    else {
        es_prueba = false;
        if (!strcmp(c, "manual") && (mask == 1 || mask == 2)) {
            eje_manual = mask == 1 ? 0 : 1;
            req_apagar = true;
            delay(5);
            vueltas_manual0 = q_cmd[eje_manual] * RELACION[eje_manual] / (2 * M_PI);
            modo_manual = true;
            Serial.printf("INICIO,%s\n# drivers apagados. Gira el %s a mano un angulo conocido (p. ej. 90 grados).\n"
                          "# relacion = vueltas del motor * 360 / grados girados. q para terminar\n", copia, NOMBRE[eje_manual]);
            return;
        } else if (!strcmp(c, "s") && a1) {
            if (!strcmp(a1, "centro") && a2 && a3 && (leer_eje(a2) == 1 || leer_eje(a2) == 2)) centro[leer_eje(a2) - 1] = atof(a3);
            else if (!strcmp(a1, "frec") && a2) {
                // La lista puede ser larga: se vuelve a separar la línea entera ("s frec f1 f2 ...").
                char lista[64];
                strlcpy(lista, copia, sizeof(lista));
                strtok(lista, " \t");
                strtok(nullptr, " \t");
                n_frec = 0;
                for (char *v = strtok(nullptr, " \t"); v && n_frec < MAX_FREC; v = strtok(nullptr, " \t"))
                    if (atof(v) > 0) frec[n_frec++] = atof(v);
            } else if (!strcmp(a1, "adelanto") && a2) adelanto_ms = atoi(a2);
            else if (!strcmp(a1, "jitter") && a2) jitter_ms = atoi(a2);
            else if (!strcmp(a1, "perdida") && a2) perdida = atof(a2);
            else if (!strcmp(a1, "corr") && a2 && a3) { KQ = atof(a2); KV = atof(a3); }
            else if (!strcmp(a1, "decim") && a2) decim = atoi(a2);
            else if (!strcmp(a1, "tras") && a2 && a3) { vel_tras = atof(a2); acel_tras = atof(a3); }
            else Serial.println("# parametro desconocido (h: ayuda)");
            imprimir_param();
        } else if (!strcmp(c, "p")) imprimir_param();
        else if (!strcmp(c, "i")) imprimir_estado();
        else if (!strcmp(c, "d")) { req_apagar = true; Serial.println("# drivers apagados"); }
        else imprimir_ayuda();
        Serial.println("LISTO");
        return;
    }
    if (!es_prueba || !ok) {
        Serial.println("# no se armo la prueba (h: ayuda)");
        Serial.println("LISTO");
        return;
    }
    Serial.printf("INICIO,%s,%lu\n", copia, millis());
    imprimir_cfg();
    prueba_fin = false;
    req_abortar = false;
    req_prueba = true;
}

void imprimir_muestras()
{
    Muestra m;
    while (xQueueReceive(cola, &m, 0) == pdTRUE)
        Serial.printf("M,%ld,%d,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n", (long)m.t_ms, m.seg == 255 ? -1 : (int)m.seg, (long)m.qr[0],
                      (long)m.qc[0], (long)m.qe[0], (long)m.pos[0], (long)m.qr[1], (long)m.qc[1], (long)m.qe[1],
                      (long)m.pos[1]);
}

} // namespace

// ==========================================================================================
// Setup y loop
// ==========================================================================================
void setup()
{
    Serial.setTxBufferSize(16384);
    Serial.begin(BAUDIOS_USB);
    delay(200);
    ejecutor_iniciar(&ej, TS_PLAN_US, A_FIN);
    protocolo_iniciar(&lector);
    nvs.begin("torreta", false); // la misma NVS del firmware: la vuelta de cada eje sigue igual
    for (int i = 0; i < 2; ++i) {
        if (nvs.getInt(i == 0 ? "cero0" : "cero1", -1) == CERO_ENC[i]) {
            pose_guardada[i] = nvs.getInt(i == 0 ? "pose0" : "pose1", 0);
        } else {
            nvs.putInt(i == 0 ? "cero0" : "cero1", CERO_ENC[i]);
            nvs.putInt(i == 0 ? "pose0" : "pose1", 0);
        }
    }
    for (int i = 0; i < 2; ++i) {
        pinMode(PIN_EN[i], OUTPUT);
        digitalWrite(PIN_EN[i], HIGH);
        for (int p : {PIN_STEP[i], PIN_DIR[i]}) {
            pinMode(p, OUTPUT);
            digitalWrite(p, LOW);
        }
        pinMode(PIN_FAULT[i], INPUT_PULLUP);
        microstep[i] = 2.0 * M_PI / (PASOS_VUELTA * MICROPASOS * RELACION[i]);
        pasos_iniciar(&gen[i], 0, HIST_PASOS);
    }
    // Encoders (en el firmware los abre tarea_salud; acá basta con abrirlos una vez):
    for (int i = 0; i < 2; ++i) {
        uint16_t v1, v2;
        if (bus_i2c[i]->begin(PIN_SDA[i], PIN_SCL[i], 400000)) {
            bus_i2c[i]->setTimeOut(2);
            if (leer_2_bytes(i, AS5600, AS5600_REG_ANG, v1) && leer_2_bytes(i, AS5600, AS5600_REG_ANG, v2))
                resincronizar(i, v2 & 0x0FFF);
        }
        if (!enc_ok[i]) Serial.printf("# %s: el AS5600 no responde\n", NOMBRE[i]);
    }

    cola = xQueueCreate(1024, sizeof(Muestra));
    timer_config_t cfg = {};
    cfg.alarm_en = TIMER_ALARM_EN;
    cfg.counter_en = TIMER_PAUSE;
    cfg.intr_type = TIMER_INTR_LEVEL;
    cfg.counter_dir = TIMER_COUNT_UP;
    cfg.auto_reload = TIMER_AUTORELOAD_EN;
    cfg.divider = 80;
    if (cola == nullptr ||
        xTaskCreatePinnedToCore(tarea_lazo, "lazo", 6144, nullptr, configMAX_PRIORITIES - 1, &lazo, 1) != pdPASS ||
        timer_init(TIMER_GROUP_0, TIMER_0, &cfg) != ESP_OK ||
        timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0) != ESP_OK ||
        timer_set_alarm_value(TIMER_GROUP_0, TIMER_0, TICK_PASOS_US) != ESP_OK ||
        timer_enable_intr(TIMER_GROUP_0, TIMER_0) != ESP_OK ||
        timer_isr_callback_add(TIMER_GROUP_0, TIMER_0, pulso, nullptr, 0) != ESP_OK ||
        timer_start(TIMER_GROUP_0, TIMER_0) != ESP_OK) {
        Serial.println("# no se pudo iniciar el lazo");
        delay(1000);
        esp_restart();
    }
    Serial.println("# Test_movimiento: banco del lazo interno (h: ayuda)");
    imprimir_param();
    imprimir_estado();
    Serial.println("LISTO");
}

void loop()
{
    static char linea[64];
    static int n = 0;
    while (Serial.available() > 0) {
        const char ch = (char)Serial.read();
        // q aborta al tiro (también sin Enter), pero solo con una prueba en curso: si no, es la
        // primera letra de un comando ("quieto").
        if ((ch == 'q' || ch == 'Q') && n == 0 && (prueba_activa || req_prueba || modo_manual)) {
            if (prueba_activa || req_prueba) req_abortar = true;
            if (modo_manual) {
                modo_manual = false;
                Serial.printf("FIN,manual,ok\nLISTO\n");
            }
            continue;
        }
        if (ch == '\r') continue;
        if (ch == '\n') {
            linea[n] = 0;
            n = 0;
            comando(linea);
        } else if (n < (int)sizeof(linea) - 1) {
            linea[n++] = ch;
        }
    }

    imprimir_muestras();
    if (prueba_fin) {
        prueba_fin = false;
        imprimir_muestras();
        if (motivo_abort[0]) Serial.printf("ABORT,%s\n", motivo_abort);
        imprimir_resultados();
        Serial.printf("FIN,%s,%s\nLISTO\n", cmd_prueba, motivo_abort[0] ? "abort" : "ok");
    }

    static uint32_t t_manual = 0, t_pose = 0;
    if (modo_manual && millis() - t_manual >= 200) {
        t_manual = millis();
        const int i = eje_manual;
        const double vm = q_cmd[i] * RELACION[i] / (2 * M_PI) - vueltas_manual0;
        Serial.printf("MAN,%d,%.4f,%.2f\n", i, vm, vm * 360.0 / RELACION[i]);
    }
    // Pose en la NVS como el firmware, pero solo sin prueba: escribir la flash pausa el lazo unos ms.
    if (!prueba_activa && !req_prueba && millis() - t_pose >= 250) {
        t_pose = millis();
        guardar_pose();
    }
    delay(1);
}
