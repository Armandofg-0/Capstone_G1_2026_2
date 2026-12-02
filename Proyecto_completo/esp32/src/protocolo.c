// Mensajes por la UART entre la Raspberry y la ESP32 (ver protocolo.h).
//
// Trama: A5 5A | tipo (1) | carga (largo fijo según el tipo) | CRC16 (2) sobre tipo y carga.
// La carga empieza siempre en buf + 3. Todo en little-endian.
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
// Enteros little-endian, byte a byte (no depende del orden de la máquina ni del relleno de structs).
// Escribe los n bytes menos significativos de v (primero el más bajo):
static void poner(uint8_t *b, uint64_t v, int n)
{
    for (int i = 0; i < n; ++i)
        b[i] = (uint8_t)(v >> (8 * i));
}
// Lee n bytes como entero sin signo:
static uint64_t sacar(const uint8_t *b, int n)
{
    uint64_t v = 0;
    for (int i = 0; i < n; ++i)
        v |= (uint64_t)b[i] << (8 * i);
    return v;
}
// -------------------------------------------------------------
// Floats de 32 bits: se copian sus bits a un entero y se escriben como tal.
static void poner_float(uint8_t *b, float f)
{
    uint32_t v;
    memcpy(&v, &f, 4); // mismos bits, sin conversión
    poner(b, v, 4);
}
static float sacar_float(const uint8_t *b)
{
    const uint32_t v = (uint32_t)sacar(b, 4);
    float f;
    memcpy(&f, &v, 4);
    return f;
}
// -------------------------------------------------------------
// Largo de la carga de cada tipo (bytes); -1 si el tipo no existe:
static int largo_carga(int tipo)
{
    return tipo == PROTO_PLAN ? PROTO_CARGA_PLAN : (tipo == PROTO_ESTADO ? PROTO_CARGA_ESTADO : -1);
}
// -------------------------------------------------------------
// Completa la trama alrededor de la carga ya escrita en buf + 3: marca, tipo y CRC.
// Devuelve el largo total de la trama.
static int cerrar(uint8_t *buf, int tipo)
{
    const int n = largo_carga(tipo);
    buf[0] = 0xA5; // marca de inicio
    buf[1] = 0x5A;
    buf[2] = (uint8_t)tipo;
    poner(buf + 3 + n, crc16(buf + 2, 1 + n), 2); // CRC sobre tipo y carga, al final
    return 5 + n; // marca (2) + tipo (1) + carga + CRC (2)
}
// ==========================================================================================
// Codificar:
// -------------------------------------------------------------
// Trama de un plan (Raspberry -> ESP32). Devuelve su largo.
// Cada aceleración viaja como int16: U / u_max * 32767 (resolución u_max / 32767).
int proto_plan_codificar(const Plan *p, double u_max, uint8_t *buf)
{
    uint8_t *c = buf + 3; // inicio de la carga
    poner(c, p->id, 2); // id (2)
    poner(c + 2, (uint64_t)p->t_inicio, 8); // t_inicio en us (8)
    for (int k = 0; k < PLAN_N; ++k)
        for (int j = 0; j < 2; ++j) { // nodo k, eje j (0 = pan, 1 = tilt): 4 bytes por nodo
            double v = p->U[k][j] / u_max * 32767.0;
            v = isfinite(v) ? (v > 32767.0 ? 32767.0 : (v < -32767.0 ? -32767.0 : v)) : 0.0; // satura; NaN o inf -> 0
            poner(c + 10 + 4 * k + 2 * j, (uint16_t)(int16_t)lround(v), 2);
        }
    return cerrar(buf, PROTO_PLAN);
}
// -------------------------------------------------------------
// Trama del estado (ESP32 -> Raspberry). Devuelve su largo.
int proto_estado_codificar(const Estado *e, uint8_t *buf)
{
    uint8_t *c = buf + 3; // inicio de la carga
    poner(c, (uint64_t)e->t_estado, 8); // t_estado en us (8)
    poner(c + 8, e->id, 2); // id del plan vigente (2)
    c[10] = e->banderas; // banderas (1)
    for (int j = 0; j < 2; ++j) { // eje j (0 = pan, 1 = tilt)
        poner_float(c + 11 + 4 * j, e->q[j]); // q comandado
        poner_float(c + 19 + 4 * j, e->qd[j]); // qd comandado
        poner_float(c + 27 + 4 * j, e->q_enc[j]); // q del encoder
    }
    return cerrar(buf, PROTO_ESTADO);
}
// ==========================================================================================
// Leer:
// -------------------------------------------------------------
// Lector vacío (buscando la marca de inicio):
void proto_iniciar(Lector *l)
{
    l->n = 0;
}
// -------------------------------------------------------------
// Agrega un byte recibido. Al completar una trama con CRC correcto devuelve su tipo (la carga
// queda en l->buf + 3); si no, 0. Con basura o bytes perdidos se resincroniza sola en la próxima marca.
int proto_leer(Lector *l, uint8_t byte)
{
    // Marca: si un byte no calza, se vuelve a buscar (A5 puede empezar una marca nueva).
    if (l->n == 0 || (l->n == 1 && byte != 0x5A)) {
        l->n = 0;
        if (byte == 0xA5)
            l->buf[l->n++] = byte;
        return 0;
    }
    l->buf[l->n++] = byte;
    if (l->n < 3)
        return 0; // falta el tipo

    // Con el tipo se sabe el largo de la carga:
    const int carga = largo_carga(l->buf[2]);
    if (carga < 0) { // tipo desconocido: se descarta y se vuelve a buscar la marca
        l->n = 0;
        return 0;
    }
    if (l->n < 5 + carga)
        return 0; // trama incompleta

    // Trama completa: se verifica el CRC y se deja el lector listo para la siguiente.
    l->n = 0;
    return (uint16_t)sacar(l->buf + 3 + carga, 2) == crc16(l->buf + 2, 1 + carga) ? l->buf[2] : 0;
}
// -------------------------------------------------------------
// Plan de la última trama válida (deshace el escalado por u_max):
void proto_plan_de(const Lector *l, double u_max, Plan *p)
{
    const uint8_t *c = l->buf + 3; // inicio de la carga
    p->id = (uint16_t)sacar(c, 2);
    p->t_inicio = (int64_t)sacar(c + 2, 8);
    for (int k = 0; k < PLAN_N; ++k)
        for (int j = 0; j < 2; ++j) // int16 con signo -> rad/s^2
            p->U[k][j] = (float)((int16_t)(uint16_t)sacar(c + 10 + 4 * k + 2 * j, 2) * u_max / 32767.0);
}
// -------------------------------------------------------------
// Estado de la última trama válida:
void proto_estado_de(const Lector *l, Estado *e)
{
    const uint8_t *c = l->buf + 3; // inicio de la carga
    e->t_estado = (int64_t)sacar(c, 8);
    e->id = (uint16_t)sacar(c + 8, 2);
    e->banderas = c[10];
    for (int j = 0; j < 2; ++j) {
        e->q[j] = sacar_float(c + 11 + 4 * j);
        e->qd[j] = sacar_float(c + 19 + 4 * j);
        e->q_enc[j] = sacar_float(c + 27 + 4 * j);
    }
}
