// Reloj de la ESP32 visto desde la Raspberry (pi/4_torreta/torreta.h).
//
// Reloj simulado (docs/LATENCIA_VARIABLE.md 4.5): la ESP32 adelanta 3,7 s y deriva 30 ppm respecto de la
// Raspberry; reportes de estado a 50 Hz con retardo uniforme de 0,25 a 2,5 ms (la mitad de un RTT
// de 0,5 a 5 ms).
#include "prueba.h"
#include "torreta.h"

static unsigned sem;

static double azar(void) // uniforme en [0, 1)
{
    sem = sem * 1103515245u + 12345u;
    return ((sem >> 8) & 0xffff) / 65536.0;
}

static double desfase_real = 3.7;
static double esp32(double t) // reloj de la ESP32 en el instante t de la Raspberry
{
    return (1.0 + 30e-6) * t + desfase_real;
}

// Agrega reportes durante [t0, t0 + dur) y devuelve el error (s) de la conversion al final.
// atasco: fraccion de reportes con 50 ms de retardo extra.
static double correr(Reloj *r, double t0, double dur, double atasco)
{
    double t = t0;
    for (; t < t0 + dur; t += 0.02) {
        double d = 0.25e-3 + 2.25e-3 * azar();
        if (azar() < atasco)
            d += 0.050;
        reloj_agregar(r, esp32(t), t + d);
    }
    return fabs(reloj_a_esp32(r, t) - esp32(t));
}
//---------------------------------------------------------------------------
// Tras 10 s, error < 0,5 ms: con el retardo minimo conocido y tambien sin el (el sesgo es ese
// retardo minimo).
static void desfase_y_deriva(void)
{
    Reloj r;
    sem = 1u;
    reloj_iniciar(&r, 2.0, 0.25e-3);
    CHECK(!r.valido);
    CHECK(correr(&r, 1000.0, 10.0, 0.0) < 0.5e-3);
    CHECK(r.valido);
    reloj_iniciar(&r, 2.0, 0.0);
    CHECK(correr(&r, 1000.0, 10.0, 0.0) < 0.5e-3);
}
//---------------------------------------------------------------------------
// Con un 10 % de reportes atascados 50 ms, error < 1 ms.
static void reportes_atascados(void)
{
    Reloj r;
    sem = 2u;
    reloj_iniciar(&r, 2.0, 0.25e-3);
    CHECK(correr(&r, 1000.0, 10.0, 0.1) < 1e-3);
}
//---------------------------------------------------------------------------
// La ESP32 se reinicia (su reloj vuelve cerca de 0): se olvidan las muestras viejas. Con el
// primer reporte el error es a lo mas su retardo; tras una ventana, < 0,5 ms.
static void reinicio_de_la_esp32(void)
{
    Reloj r;
    sem = 3u;
    desfase_real = 3.7;
    reloj_iniciar(&r, 2.0, 0.25e-3);
    correr(&r, 1000.0, 10.0, 0.0);
    desfase_real = -1010.0;
    CHECK(correr(&r, 1010.0, 0.01, 0.0) <= 2.5e-3);
    CHECK(correr(&r, 1010.02, 2.0, 0.0) < 0.5e-3);
    desfase_real = 3.7;
}
//---------------------------------------------------------------------------
// Entradas no finitas: se ignoran.
static void entradas_no_finitas(void)
{
    Reloj r;
    reloj_iniciar(&r, 2.0, 0.0);
    reloj_agregar(&r, NAN, 1.0);
    reloj_agregar(&r, 1.0, INFINITY);
    CHECK(!r.valido && r.n == 0);
    reloj_agregar(&r, 5.0, 1.0);
    CHECK_CERCA(reloj_a_esp32(&r, 2.0), 6.0, 1e-12);
}
//---------------------------------------------------------------------------
int main(void)
{
    PRUEBA(desfase_y_deriva);
    PRUEBA(reportes_atascados);
    PRUEBA(reinicio_de_la_esp32);
    PRUEBA(entradas_no_finitas);
    FIN_PRUEBAS();
}
