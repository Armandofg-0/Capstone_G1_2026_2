#include "protocolo.h"
#include <math.h>
#include <string.h>

// ==========================================================================================
// Funciones auxiliares:
// -------------------------------------------------------------
// CRC-16/CCITT-FALSE (polinomio 0x1021, inicio 0xFFFF) de n bytes:
static uint16_t crc16(const uint8_t *d, int n)
{
    uint16_t c = 0xFFFF; // valor inicial
    for (int i = 0; i < n; ++i) {
        c ^= (uint16_t)(d[i] << 8); // entra el byte por la parte alta
        for (int b = 0; b < 8; ++b) // un bit por vez: si sale un 1, se aplica el polinomio
            c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
    }
    return c;
}
// -------------------------------------------------------------
// Función para pasar de número a byte:
static void meter(uint8_t *byte, uint64_t numero, int n){
    for (int i = 0; i<n; ++i){
        // en "byte" almacenamos primer los menos significativos:
        byte[i] = (uint8_t)(numero >> (8*i));
    }
}
// Función para pasar de bytes a números:
static uint64_t sacar(const uint8_t *byte, int n){
    uint64_t numero = 0;
    for (int i = 0; i < n; ++i){
        numero |= (uint64_t)byte[i] << (8 * i);
    }
    return numero;
}
// -------------------------------------------------------------
// Funciones que hacen lo mismo que antes, pero para floats:
static void meter_float(uint8_t *byte, float f)
{
    uint32_t numero_f;
    memcpy(&numero_f, &f, 4); // mismos bits, sin conversión
    meter(byte, numero_f, 4);
}
static float sacar_float(const uint8_t *byte)
{
    const uint32_t numero_f = (uint32_t)sacar(byte, 4);
    float f;
    memcpy(&f, &numero_f, 4);
    return f;
}
// -------------------------------------------------------------
// Largo de la carga de cada tipo (bytes); -1 si el tipo no existe:
static int largo_dato(int tipo)
{
    switch (tipo) {
    case PROTOCOLO_PLAN: return PROTOCOLO_DATOS_PLAN;
    case PROTOCOLO_ESTADO: return PROTOCOLO_DATOS_ESTADO;
    case PROTOCOLO_CERO: return PROTOCOLO_DATOS_CERO;
    default: return -1;
    }
}
// -------------------------------------------------------------
// Completa la trama de bytes alrededor de los datos (Estado o Plan). Devuelve el largo total de la trama.
static int cerrar(uint8_t *buf, int tipo)
{
    const int n = largo_dato(tipo);
    // header para sincronizar:
    buf[0] = 0xA5; 
    buf[1] = 0x5A;
    // tipo de mensaje: 
    buf[2] = (uint8_t)tipo;
    // Escribe el crc16 al final (n = largo del dato a enviar). Lo arma desde buf[2] en adelante.
    meter(buf + 3 + n, crc16(buf + 2, 1 + n), 2);
    return 5 + n; // retorna el largo total: 2 header + 1 tipo + n dato + 2 CRC. 
}
// ==========================================================================================
// Codificar:
// -------------------------------------------------------------
// Función que codifica el PLAN que envía la Raspberry a la ESP32: 
int protocolo_codificar_plan(const Plan *p, double u_max, uint8_t *buf){
    uint8_t *d = buf + 3; // Posición del dato dentro del buffer.
    meter(d, p->id, 2); // Escribe el id (2 bytes)
    meter(d + 2, (uint64_t)p->t_inicio, 8); // escribe el timestamp (8 bytes)

    for (int k = 0; k < HORIZONTE_MPC; ++k){ // nodo "k" del MPC
        for (int j = 0; j < 2; ++j){ // eje "j" (0 = pan, 1 = tilt)
            double valor = p->U[k][j] / u_max * 32767.0; // Transformación a uint16_t (normalizamos y luego escalamos)
            valor = isfinite(valor) ? (valor > 32767.0 ? 32767.0 : (valor < -32767.0 ? -32767.0 : valor)) : 0.0; // satura; NaN o inf -> 0
            meter(d + 10 + 4*k + 2 * j, (uint16_t)(int16_t)lround(valor), 2); // vamos metiendo las aceleraciones de los 2 ejes
        }   
    } // del loop salen 10 x 4 bytes (10 nodos, 2 ejes, 2 bytes cada aceleración)
    return cerrar(buf, PROTOCOLO_PLAN);
}
// -------------------------------------------------------------
// Función que codifica el ESTADO que envía la ESP32 a la Raspberry: 
int protocolo_codificar_estado(const Estado *e, uint8_t *buf)
{
    uint8_t *d = buf + 3; // inicio de la carga
    meter(d, (uint64_t)e->t_estado, 8); // t_estado en us (8)
    meter(d + 8, e->id, 2); // id del plan vigente (2)
    d[10] = e->flags; // banderas (1)
    for (int j = 0; j < 2; ++j) { // eje j (0 = pan, 1 = tilt)
        meter_float(d + 11 + 4 * j, e->q[j]); // q comandado
        meter_float(d + 19 + 4 * j, e->qd[j]); // qd comandado
        meter_float(d + 27 + 4 * j, e->q_enc[j]); // q del encoder
    }
    return cerrar(buf, PROTOCOLO_ESTADO);
}
// -------------------------------------------------------------
// Función que codifica el pedido de CERO (Raspberry -> ESP32): ejes = CERO_PAN | CERO_TILT.
int protocolo_codificar_cero(uint8_t ejes, uint8_t *buf)
{
    buf[3] = ejes;
    return cerrar(buf, PROTOCOLO_CERO);
}
// ==========================================================================================
// Leer:
// -------------------------------------------------------------
// Lector vacío:
void protocolo_iniciar(Lector *l)
{
    l->n = 0;
}
// -------------------------------------------------------------
// Agrega un byte recibido. Al completar una trama con CRC correcto devuelve su tipo (el dato
// queda en l->buf + 3); si no, 0. La función se llama una vez por byte
int protocolo_leer(Lector *l, uint8_t byte)
{
    // Header: si un byte no calza, se vuelve a buscar (A5-5A).
    if (l->n == 0 || (l->n == 1 && byte != 0x5A)) {
        l->n = 0;
        if (byte == 0xA5)
            l->buf[l->n++] = byte; // extrae el inicio (primera parte del header)
        return 0;
    }
    l->buf[l->n++] = byte;
    if (l->n < 3)
        return 0; // falta el tipo

    // Con el tipo se sabe el largo de la carga:
    const int dato = largo_dato(l->buf[2]);
    if (dato < 0) { // tipo desconocido: se descarta y se vuelve a buscar el header
        l->n = 0;
        return 0;
    }
    if (l->n < 5 + dato)
        return 0; // trama incompleta

    // Trama completa: se verifica el CRC y se deja el lector listo para la siguiente.
    l->n = 0;
    return (uint16_t)sacar(l->buf + 3 + dato, 2) == crc16(l->buf + 2, 1 + dato) ? l->buf[2] : 0;
}
// -------------------------------------------------------------
// Plan de la última trama válida (deshace el escalado por u_max):
void protocolo_decodificar_plan(const Lector *l, double u_max, Plan *p)
{
    const uint8_t *d = l->buf + 3; // inicio del dato
    p->id = (uint16_t)sacar(d, 2);
    p->t_inicio = (int64_t)sacar(d + 2, 8);
    for (int k = 0; k < HORIZONTE_MPC; ++k)
        for (int j = 0; j < 2; ++j) // int16 con signo -> rad/s^2
            p->U[k][j] = (float)((int16_t)(uint16_t)sacar(d + 10 + 4 * k + 2 * j, 2) * u_max / 32767.0);
}
// -------------------------------------------------------------
// Estado de la última trama válida:
void protocolo_decodificar_estado(const Lector *l, Estado *e)
{
    const uint8_t *d = l->buf + 3; // inicio de la carga
    e->t_estado = (int64_t)sacar(d, 8);
    e->id = (uint16_t)sacar(d + 8, 2);
    e->flags = d[10];
    for (int j = 0; j < 2; ++j) {
        e->q[j] = sacar_float(d + 11 + 4 * j);
        e->qd[j] = sacar_float(d + 19 + 4 * j);
        e->q_enc[j] = sacar_float(d + 27 + 4 * j);
    }
}
// -------------------------------------------------------------
// Ejes del pedido de CERO de la última trama válida:
uint8_t protocolo_decodificar_cero(const Lector *l)
{
    return l->buf[3];
}
