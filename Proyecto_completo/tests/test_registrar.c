// registrar_torreta (pi/5_dashboard/dashboard.h): lo que llena del EKF, del MPC y de la ESP32 en cada
// nivel, con una Torreta real (EKF y MPC) y una ESP32 quieta en q = 0 que reporta cada 10 ms.
// Blanco quieto, detectado en cada cuadro (50 fps).
#include <string.h>

#include "prueba.h"
#include "dashboard.h"

static Torreta tor;
static const double DESFASE = 3.0; // reloj de la Raspberry = reloj de la ESP32 + DESFASE (s)
static double z_blanco[2];          // pixel del blanco con q = 0
static int64_t t_esp;               // us, reloj de la ESP32

static void iniciar(void)
{
    MpcConfig cfg = torreta_config_mpc();
    cfg.geo = (Geometria){566.59, 572.71, 307.52, 213.82}; // los de parametros.ini
    ConfigEKF ce = ekf_config_por_defecto();
    CHECK(torreta_iniciar(&tor, &cfg, &ce));
    const double q0[2] = {0.0, 0.0}, psi[2] = {0.05, 0.02};
    geo_h(&cfg.geo, q0, psi, z_blanco);
    t_esp = 1000000;
}

// Un reporte de estado de la ESP32 (quieta en 0), que llega 1 ms despues.
static void reportar(uint8_t banderas)
{
    Estado e;
    memset(&e, 0, sizeof e);
    e.t_estado = t_esp;
    e.banderas = banderas;
    uint8_t b[PROTO_MAX];
    const int n = proto_estado_codificar(&e, b);
    torreta_recibir(&tor, b, n, t_esp * 1e-6 + DESFASE + 0.001);
}

// Un cuadro de 20 ms: dos reportes y la deteccion. Devuelve lo de torreta_cuadro y deja el largo.
static int cuadro(int *largo)
{
    reportar(0);
    t_esp += 10000;
    reportar(0);
    t_esp += 10000;
    uint8_t trama[PROTO_MAX];
    return torreta_cuadro(&tor, t_esp * 1e-6 + DESFASE - 0.015, z_blanco, 1.0, trama, largo);
}

static double ahora(void) { return t_esp * 1e-6 + DESFASE + 0.002; }

static void antes_del_primer_reporte(void)
{
    iniciar();
    uint8_t trama[PROTO_MAX];
    int largo;
    const int estado = torreta_cuadro(&tor, DESFASE, z_blanco, 1.0, trama, &largo);
    CHECK(estado == TORRETA_SIN_ESTADO);
    DatosCuadro d;
    datos_cuadro_vaciar(&d);
    registrar_torreta(&tor, 4, estado, largo, ahora(), &d);
    CHECK(d.estado_qp == TORRETA_SIN_ESTADO);
    CHECK(d.bytes_plan == 0 && d.n_horizonte == 0);
    CHECK(d.esp_ok == 0 && isnan(d.esp_q[0]));
    CHECK(d.ekf_activo == 0 && isnan(d.s_hat[0]));
    CHECK_CERCA(d.s_obj[0], 307.52, 0);
    CHECK_CERCA(d.centro[1], 213.82, 0);
    torreta_liberar(&tor);
}

static void lazo_en_nivel_3(void)
{
    iniciar();
    int estado = 0, largo = 0;
    for (int k = 0; k < 25; ++k)
        estado = cuadro(&largo);
    CHECK(estado == 0);
    DatosCuadro d;
    datos_cuadro_vaciar(&d);
    registrar_torreta(&tor, 3, estado, largo, ahora(), &d);
    // ESP32
    CHECK(d.esp_ok == 1 && d.banderas_esp32 == 0);
    CHECK_CERCA(d.esp_q[0], 0.0, 0);
    // EKF: la puerta sobre el blanco
    CHECK(d.ekf_activo == 1 && d.hay_z == 1 && d.aceptada == 1);
    CHECK(isfinite(d.nis) && d.nis >= 0);
    CHECK(d.dim_nis == 2);
    CHECK_CERCA(d.chi2_puerta, EKF_CHI2_2, 0);
    CHECK_CERCA(d.s_hat[0], z_blanco[0], 2.0);
    CHECK_CERCA(d.s_hat[1], z_blanco[1], 2.0);
    CHECK(d.S[0] > 0 && d.S[3] > 0 && isfinite(d.S[1]));
    CHECK(isfinite(d.phi_k) && d.fallos_ekf == 0);
    // MPC: el horizonte arranca en el blanco (la torreta no se movio) y va hacia s*
    CHECK(d.estado_qp == 0 && d.recuperando == 0);
    CHECK(d.bytes_plan == PROTO_MAX);
    CHECK(d.qp_iter > 0 && d.ms_mpc > 0 && isfinite(d.ms_qp));
    CHECK(d.n_horizonte == MPC_HORIZONTE + 1);
    for (int i = 0; i < d.n_horizonte; ++i)
        CHECK(isfinite(d.horizonte[i][0]) && isfinite(d.horizonte[i][1]));
    CHECK(fabs(d.horizonte[0][0] - z_blanco[0]) < 30.0);
    // Sin la prediccion al perder el blanco
    CHECK(isnan(d.s_vista[0]) && isnan(d.edad_vista));
    // Viaja en el JSON
    static char json[4096];
    CHECK(datos_cuadro_json(&d, json, sizeof json) > 0);
    CHECK(strstr(json, "\"recuperando\":0") != NULL);
    CHECK(strstr(json, "fov") == NULL);
    torreta_liberar(&tor);
}

static void niveles_bajos_no_llenan_lo_de_arriba(void)
{
    iniciar();
    int estado = 0, largo = 0;
    for (int k = 0; k < 10; ++k)
        estado = cuadro(&largo);
    DatosCuadro d;
    datos_cuadro_vaciar(&d);
    registrar_torreta(&tor, 2, estado, largo, ahora(), &d);
    CHECK(d.ekf_activo == 1 && isfinite(d.s_hat[0]));
    CHECK(d.n_horizonte == 0 && d.bytes_plan == 0 && isnan(d.ms_mpc));
    datos_cuadro_vaciar(&d);
    registrar_torreta(&tor, 0, estado, largo, ahora(), &d);
    CHECK(d.ekf_activo == 0 && isnan(d.s_hat[0]) && isnan(d.nis));
    CHECK(d.esp_ok == 1); // la ESP32 se ve en todos los niveles
    torreta_liberar(&tor);
}

static void esp32_vieja_y_banderas(void)
{
    iniciar();
    int largo = 0;
    const int estado = cuadro(&largo);
    reportar(ESTADO_SIN_ENC_PAN | EJ_FRENANDO);
    DatosCuadro d;
    datos_cuadro_vaciar(&d);
    registrar_torreta(&tor, 0, estado, largo, ahora(), &d);
    CHECK(d.esp_ok == 1);
    CHECK(d.banderas_esp32 == (ESTADO_SIN_ENC_PAN | EJ_FRENANDO));
    datos_cuadro_vaciar(&d);
    registrar_torreta(&tor, 0, estado, largo, ahora() + 1.0, &d);
    CHECK(d.esp_ok == 0);
    torreta_liberar(&tor);
}

int main(void)
{
    PRUEBA(antes_del_primer_reporte);
    PRUEBA(lazo_en_nivel_3);
    PRUEBA(niveles_bajos_no_llenan_lo_de_arriba);
    PRUEBA(esp32_vieja_y_banderas);
    FIN_PRUEBAS();
}
