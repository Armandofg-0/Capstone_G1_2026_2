// pasos.h: generador del tren de pulsos de un eje (lo corre la ISR de pasos de main.cpp).
//
// Ideas clave: el lazo (1 kHz) no da un objetivo entero al que la ISR llega "lo antes posible"
// (eso agrupaba los pasos en ráfagas al inicio de cada ms). Da, cada ms, dónde debe estar el eje
// al final del tramo siguiente (pasos_pedir). La ISR, en el borde de cada ms (pasos_tramo), toma
// ese pedido y reparte el avance en partes iguales entre los ticks del ms: la referencia continua
// avanza a velocidad constante dentro del tramo, y cada paso sale cuando la referencia se aleja
// más de medio micropaso de la posición (pasos_tick). Así los pulsos quedan espaciados de forma
// pareja, con un error de a lo más un tick, y el resultado es determinista: solo depende de los
// pedidos, no de cuándo despertó el lazo dentro del ms.
//
// Unidades: posiciones en micropasos; la referencia en punto fijo Q16 (1 micropaso = 65536), en
// int32: alcanza para +-32767 micropasos (el pan recorre ~3300). Para dar la vuelta se exige
// además hist de más (histéresis): el ruido del encoder que llega por el PI no hace vibrar el eje
// de ida y vuelta entre dos micropasos cuando está quieto, mientras su amplitud (pico a pico) no
// pase de 2 * hist.
// C portable (solo funciones inline): lo compilan el firmware y las pruebas del PC.

#ifndef PASOS_H
#define PASOS_H

#include <stdint.h>

#if defined(__GNUC__)
#define PASOS_INLINE static inline __attribute__((always_inline)) // dentro de la ISR (IRAM)
#else
#define PASOS_INLINE static inline
#endif

#define PASOS_UNO 65536 // 1 micropaso en Q16
// Tramos seguidos sin pedido del lazo en que la referencia sigue a la misma velocidad (el lazo se
// atrasó un poco): después se detiene, hasta el siguiente pedido.
#define PASOS_TRAMOS_SIN_LAZO 2

typedef struct {
    int32_t ref;      // referencia continua (Q16)
    int32_t inc;      // avance de la referencia por tick en el tramo actual (Q16)
    int32_t resto;    // ticks del tramo que todavía avanzan una unidad más (resto de la división)
    int32_t extra;    // esa unidad: +1 o -1
    int32_t fin;      // pedido del lazo: referencia al final del tramo siguiente (Q16)
    int32_t pos;      // posición del motor (micropasos), contada con los pasos dados
    int32_t hist;     // histéresis para dar la vuelta (Q16)
    int8_t ultimo;    // sentido del último paso (+1, -1; 0 si no hubo)
    uint8_t nuevo;    // hay un pedido que la ISR no tomó
    uint8_t sin_lazo; // tramos seguidos sin pedido nuevo
} Pasos;

// Eje quieto en la posición pos (micropasos). hist: histéresis (micropasos).
PASOS_INLINE void pasos_iniciar(Pasos *p, int32_t pos, double hist)
{
    p->pos = pos;
    p->ref = p->fin = pos * PASOS_UNO;
    p->inc = p->resto = 0;
    p->extra = 1;
    p->hist = (int32_t)(hist * PASOS_UNO + 0.5);
    p->ultimo = 0;
    p->nuevo = 0;
    p->sin_lazo = 0;
}

// Pedido del lazo: x_fin (micropasos, continuo) es dónde debe estar el eje al final del tramo
// siguiente. Si llega más de uno antes del borde, vale el último.
PASOS_INLINE void pasos_pedir(Pasos *p, double x_fin)
{
    const double q = x_fin * PASOS_UNO;
    p->fin = (int32_t)(q >= 0.0 ? q + 0.5 : q - 0.5);
    p->nuevo = 1;
}

// Borde de ms (cada ticks ticks): empieza un tramo hacia el último pedido. El resto de dividir el
// avance entre los ticks se reparte de a una unidad en los primeros: la referencia llega justo al
// pedido al final del tramo (si no, a velocidades bajas el error de truncar se nota en los pasos).
// Sin pedido nuevo, la referencia sigue a la misma velocidad hasta PASOS_TRAMOS_SIN_LAZO tramos y
// luego se detiene.
PASOS_INLINE void pasos_tramo(Pasos *p, int32_t ticks)
{
    p->resto = 0;
    if (p->nuevo) {
        const int32_t d = p->fin - p->ref;
        p->inc = d / ticks;
        p->resto = d % ticks; // mismo signo que d
        p->extra = p->resto < 0 ? -1 : 1;
        if (p->resto < 0) p->resto = -p->resto;
        p->nuevo = 0;
        p->sin_lazo = 0;
    } else if (++p->sin_lazo > PASOS_TRAMOS_SIN_LAZO) {
        p->inc = 0;
        p->sin_lazo = PASOS_TRAMOS_SIN_LAZO; // no desborda si el lazo no vuelve
    }
}

// Un tick: avanza la referencia y devuelve el sentido del paso que hace falta (+1, -1) o 0.
// La ISR lo da cuando puede y entonces llama a pasos_dado.
PASOS_INLINE int pasos_tick(Pasos *p)
{
    p->ref += p->inc;
    if (p->resto > 0) {
        p->ref += p->extra;
        p->resto--;
    }
    const int32_t err = p->ref - p->pos * PASOS_UNO;
    const int32_t medio = PASOS_UNO / 2;
    if (err > medio + (p->ultimo < 0 ? p->hist : 0)) return 1;
    if (err < -medio - (p->ultimo > 0 ? p->hist : 0)) return -1;
    return 0;
}

// La ISR dio un paso en el sentido s.
PASOS_INLINE void pasos_dado(Pasos *p, int s)
{
    p->pos += s;
    p->ultimo = (int8_t)s;
}

#endif /* PASOS_H */
