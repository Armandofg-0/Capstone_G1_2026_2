// Framework minimo de pruebas en C, sin dependencias.
//
// Cada ejecutable de prueba es un main() que llama a sus funciones de prueba y termina con
// FIN_PRUEBAS(), que devuelve la cantidad de fallas (CTest considera fallida toda prueba
// cuyo codigo de salida no sea 0). Solo se imprimen las fallas, con archivo y linea.
#ifndef PRUEBA_H
#define PRUEBA_H

#include <math.h>
#include <stdio.h>

static int prueba_fallas = 0;
static const char *prueba_actual = "";

#define PRUEBA(nombre) (prueba_actual = #nombre, nombre())

#define CHECK(cond)                                                                       \
    do {                                                                                  \
        if (!(cond)) {                                                                    \
            printf("%s:%d [%s] falla: %s\n", __FILE__, __LINE__, prueba_actual, #cond);   \
            prueba_fallas++;                                                              \
        }                                                                                 \
    } while (0)

// |a - b| <= tol. Un NaN en a o en b cuenta como falla.
#define CHECK_CERCA(a, b, tol)                                                            \
    do {                                                                                  \
        const double pa_ = (a), pb_ = (b);                                                \
        if (!(fabs(pa_ - pb_) <= (tol))) {                                                \
            printf("%s:%d [%s] falla: %s = %.17g, esperado %.17g (tol %g)\n", __FILE__,   \
                   __LINE__, prueba_actual, #a, pa_, pb_, (double)(tol));                 \
            prueba_fallas++;                                                              \
        }                                                                                 \
    } while (0)

#define FIN_PRUEBAS()                                                                     \
    do {                                                                                  \
        if (prueba_fallas)                                                                \
            printf("%d falla(s)\n", prueba_fallas);                                       \
        return prueba_fallas;                                                             \
    } while (0)

#endif /* PRUEBA_H */
