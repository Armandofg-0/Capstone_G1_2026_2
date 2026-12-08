// CÓDIGO PARA PROBAR EL MOVIMIENTO DE LOS MOTORES (Revisar el informe)
// * Datos:
// - Drivers: 2 x DRV8825 (motor 1 = Pan, motor 2 = Tilt)
// - Cada eje oscila entre -AMPLITUD_DEG y +AMPLITUD_DEG con rampas de aceleración. 
// - La posición al encender se toma como el centro (0°).

//  * Relaciones usadas (ver sección "STEP" del informe):
//   - k = 200 * N * R / 360   [pasos/°]
//   - f_step = k * omega [pasos/s]
//   - a_step = k * alpha [pasos/s^2]

#include <Arduino.h>
#include <AccelStepper.h>

// ============================================================
// 1. PARÁMETROS DE MOVIMIENTO (en el eje, después de la polea)
// ============================================================

const float AMPLITUD_DEG = 60.0;   // oscila entre -AMPLITUD y +AMPLITUD [°]
const float VEL_DEG_S    = 30.0;   // velocidad angular en estado estacionario [°/s]
const float ACEL_DEG_S2  = 60.0;   // aceleración alpha en cada rampa [°/s^2]

// Microstep por paso completo (N): fijo a 1/8 en la PCB (no se configura por software).
const int MICROSTEPS = 8;

// Ancho del pulso STEP [us]. El DRV8825 exige >= 1,9 us.
const unsigned int STEP_PULSE_US = 3;

// ============================================================
// 2. PINES (ver tabla de conexiones del informe)
// ============================================================

// Motor 1 - Pan
const int M1_STEP_PIN  = 17;
const int M1_DIR_PIN   = 16;
const int M1_EN_PIN    = 18;
const int M1_FAULT_PIN = 23;   // nFAULT: drenador abierto, activo en bajo

// Motor 2 - Tilt
const int M2_STEP_PIN  = 26;
const int M2_DIR_PIN   = 25;
const int M2_EN_PIN    = 13;
const int M2_FAULT_PIN = 27;

// MODE0, MODE1 y MODE2 van cableados en la PCB a 1/8 de paso, no a un GPIO.

// SLEEP y RESET van cableados a 3,3 V en ambos drivers.

// ============================================================
// 3. MECÁNICA
// ============================================================

const float FULL_STEPS_PER_REV = 200.0;  // motor de 1,8° por paso

const float R_TILT = 4.0;   // polea 20 -> 80 dientes (motor 2)
const float R_PAN  = 3.2;   // polea 20 -> 64 dientes (motor 1)

// ============================================================
// 4. CONSTANTES DERIVADAS (NO EDITAR)
// ============================================================

// Pasos que hay que enviar por cada grado de giro del eje: k
const float K_TILT = FULL_STEPS_PER_REV * MICROSTEPS * R_TILT / 360.0;
const float K_PAN  = FULL_STEPS_PER_REV * MICROSTEPS * R_PAN  / 360.0;

// Posición de los extremos de la oscilación, en pasos (redondea a long int)
const long EXTREMO_TILT = lround(AMPLITUD_DEG * K_TILT);
const long EXTREMO_PAN  = lround(AMPLITUD_DEG * K_PAN);

// ============================================================
// 5. HANDLERS (objetos de la clase AccelStepper que manejan los drivers)
// ============================================================

// Modo DRIVER: la librería solo maneja los pines STEP y DIR.
AccelStepper motorPan (AccelStepper::DRIVER, M1_STEP_PIN, M1_DIR_PIN);
AccelStepper motorTilt(AccelStepper::DRIVER, M2_STEP_PIN, M2_DIR_PIN);

// ============================================================
// 6. FUNCIONES
// ============================================================
// configurarDriver: Deja el driver deshabilitado (EN = HIGH) y nFAULT como entrada.
// Las salidas se habilitan después, en setup().
// el flujo para cada pin lógico es: 
// habilitar la salida (pinMode) -> asignarle el nivel lógico deseado (digitalWrite)
void configurarDriver(int en, int fault)
{
  pinMode(en, OUTPUT);
  digitalWrite(en, HIGH); // salidas apagadas mientras se configura
  pinMode(fault, INPUT_PULLUP); // nFAULT es de drenador abierto
}
//----------------------------------------------------------------------------------------
// vigilarFalla: avisa por el monitor serie cuando el nFAULT de un driver cambia.
void vigilarFalla(const char *nombre, int fault, bool &previa)
{
  const bool falla = digitalRead(fault) == LOW;
  if (falla != previa) {
    Serial.printf("%s: %s\n", nombre, falla ? "nFAULT en bajo (sobrecorriente o sobretemperatura)" : "driver sin falla");
    previa = falla;
  }
}
//----------------------------------------------------------------------------------------
// configurarMotor: Convierte velocidad y aceleración del eje a pasos con k
// (f_step = k*omega, a_step = k*alpha), toma la posición actual como 0 y fija el primer objetivo de distancia.
void configurarMotor(AccelStepper &m, float k, long extremo)
{
  m.setMinPulseWidth(STEP_PULSE_US);
  m.setMaxSpeed(VEL_DEG_S * k);      // [pasos/s]
  m.setAcceleration(ACEL_DEG_S2 * k); // [pasos/s^2]
  m.setCurrentPosition(0); // la pose al encender es el centro
  m.moveTo(extremo);
}
//----------------------------------------------------------------------------------------
// oscilar: Al llegar a un extremo, cambia el objetivo al extremo opuesto.
// run() emite como máximo un step por llamada, así que esta función
// debe llamarse lo más seguido posible (desde loop(), sin delay()).
void oscilar(AccelStepper &m, long extremo)
{
  if (m.distanceToGo() == 0) // se llegó al setpoint de distancia
  // distancia positiva -> cambio a extremo negativo ("?")
  // distancia negativa -> cambio a extremo positivo (":")
    m.moveTo(m.currentPosition() > 0 ? -extremo : extremo);
  m.run(); // internamente maneja las condiciones para generar el step
}

// ============================================================
// 7. SETUP / LOOP
// ============================================================

void setup()
{
  // Para debug: Inicializa monitor serial y da tiempo para ello.
  Serial.begin(115200);
  delay(500);

  // Drivers: deshabilitados (el modo de paso va fijo en la PCB)
  configurarDriver(M1_EN_PIN, M1_FAULT_PIN);
  configurarDriver(M2_EN_PIN, M2_FAULT_PIN);

  // Perfil de movimiento de cada eje
  configurarMotor(motorTilt, K_TILT, EXTREMO_TILT);
  configurarMotor(motorPan,  K_PAN,  EXTREMO_PAN);

  // Habilita las salidas
  delay(10);
  digitalWrite(M1_EN_PIN, LOW);
  digitalWrite(M2_EN_PIN, LOW);

  Serial.printf("Oscilacion +-%.0f deg a %.0f deg/s\n", AMPLITUD_DEG, VEL_DEG_S);
  Serial.printf("Tilt: k = %.2f pasos/deg, extremo = %ld pasos\n", K_TILT, EXTREMO_TILT);
  Serial.printf("Pan:  k = %.2f pasos/deg, extremo = %ld pasos\n", K_PAN,  EXTREMO_PAN);
}

void loop()
{
  oscilar(motorTilt, EXTREMO_TILT);
  oscilar(motorPan,  EXTREMO_PAN);

  // Revisa nFAULT cada 50 ms (sin frenar las llamadas a run())
  static unsigned long t_falla = 0;
  static bool falla_pan = false, falla_tilt = false;
  if (millis() - t_falla >= 50) {
    t_falla = millis();
    vigilarFalla("Pan",  M1_FAULT_PIN, falla_pan);
    vigilarFalla("Tilt", M2_FAULT_PIN, falla_tilt);
  }
}
