#include <Arduino.h>
#include "Servo.h"

// ============================================================================
// PINES DE CONEXIÓN (ajustar según tu cableado físico)
// ============================================================================
const uint8_t PIN_SERVO_LEFT  = 5;   // D5 - Servo rueda izquierda (PWM)
const uint8_t PIN_SERVO_RIGHT = 6;   // D6 - Servo rueda derecha (PWM)
const uint8_t PIN_TRIG        = A0;  // A0 - HC-SR04 Trigger
const uint8_t PIN_ECHO        = A1;  // A1 - HC-SR04 Echo
const uint8_t PIN_LINE_LEFT   = 8;   // D8 - Sensor línea izquierdo (TCRT5000)
const uint8_t PIN_LINE_RIGHT  = 7;   // D7 - Sensor línea derecho (TCRT5000)
const uint8_t PIN_LED_R       = A2;   // D9 - LED Rojo (PWM) - cambiado de A2
const uint8_t PIN_LED_G       = A3;  // D10 - LED Verde (PWM) - cambiado de A3
const uint8_t PIN_LED_B       = A4;  // D11 - LED Azul (PWM) - cambiado de A4

// ============================================================================
// CONSTANTES DE SERVOS 360° (MG90S)
// - En reposo: 90°
// - Máx. adelante: 0°
// - Máx. atrás: 180°
// ============================================================================
const uint16_t SERVO_STOP  = 90;  // Pulso ~1.5ms -> motor parado
const uint16_t SERVO_FWD   = 0;   // Pulso ~1.0ms -> máx. velocidad adelante
const uint16_t SERVO_REV   = 180; // Pulso ~2.0ms -> máx. velocidad atrás
const int16_t  SPEED_MAX   = 180; // Nuevo rango: -180 a 180 (más intuitivo)

// ============================================================================
// CONSTANTES DE SENSORES
// ============================================================================
const uint32_t DISTANCE_TIMEOUT_US = 30000; // Timeout 30ms = ~5m máx.
const uint16_t DISTANCE_MAX_CM     = 200;   // Distancia máxima válida (cm)

// ============================================================================
// OBJETOS GLOBALES
// ============================================================================
Servo servoLeft;   // Control servo rueda izquierda
Servo servoRight;  // Control servo rueda derecha

// Estado de sensores (actualizado cada loop)
uint16_t currentDistance = DISTANCE_MAX_CM; // Distancia actual en cm
bool     lastLineLeft  = false;             // true si sensor izq detecta línea (negro)
bool     lastLineRight = false;             // true si sensor der detecta línea (negro)

// ============================================================================
// FUNCIÓN: moverRobot
// Recibe velocidad -180 a 180 para cada rueda:
//   > 0 : adelante  (0=lento, 180=rápido)
//   < 0 : atrás     (-1=lento, -180=rápido)
//   = 0 : parado
// Simplificada: mapea directamente [-180,180] -> [180,0] (izq) y [0,180] (der)
/**
 * @brief Controla la velocidad de ambos motores de rotación continua.
 * @param speedLeft  Velocidad rueda izquierda [-180, 180]. >0 adelante, <0 atrás, 0 parado.
 * @param speedRight Velocidad rueda derecha [-180, 180]. >0 adelante, <0 atrás, 0 parado.
 * Mapea el rango [-180,180] a ángulos de servo [180°,0°] (izq) y [0°,180°] (der).
 * La rueda derecha usa mapeo invertido por montaje en espejo.
 */
// ============================================================================
void moverRobot(int16_t speedLeft, int16_t speedRight) {
  // Limitar a rango válido [-180, 180]
  speedLeft  = constrain(speedLeft,  -SPEED_MAX, SPEED_MAX);
  speedRight = constrain(speedRight, -SPEED_MAX, SPEED_MAX);

  // Mapear velocidad a ángulo de servo:
  // Izquierda:  -180->180° (atrás), 0->90° (parado), 180->0° (adelante)
  // Derecha:    -180->0°   (atrás), 0->90° (parado), 180->180° (adelante)
  // La derecha va invertida porque los servos van montados en espejo
  servoLeft.write(map(speedLeft,  -SPEED_MAX, SPEED_MAX, SERVO_REV, SERVO_FWD));
  servoRight.write(map(speedRight, -SPEED_MAX, SPEED_MAX, SERVO_FWD, SERVO_REV));
}

// ============================================================================
// FUNCIÓN: setColor - Control LED RGB (PWM por hardware en D9, D10, D11)
/**
 * @brief Establece el color del LED RGB mediante PWM.
 * @param r Intensidad rojo [0-255]
 * @param g Intensidad verde [0-255]
 * @param b Intensidad azul [0-255]
 * Usa pines D9, D10, D11 que tienen PWM por hardware en ATmega328P.
 */
// ============================================================================
void setColor(bool r, bool g, bool b) {
  digitalWrite(PIN_LED_R, r);
  digitalWrite(PIN_LED_G, g);
  digitalWrite(PIN_LED_B, b);
}

// ============================================================================
// FUNCIÓN: readDistance - Lee distancia del HC-SR04 en cm
// Funcionamiento: pulso 10µs en TRIG -> mide tiempo ECHO alto -> cm = µs/58
/**
 * @brief Mide distancia frontal con sensor ultrasónico HC-SR04.
 * @return Distancia en cm [0-200], o DISTANCE_MAX_CM (200) si timeout/fuera de rango.
 * Genera pulso 10µs en TRIG, mide tiempo HIGH en ECHO, convierte: cm = µs / 58.
 */
// ============================================================================
uint16_t readDistance() {
  // Generar pulso de disparo (10µs HIGH)
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  // Medir tiempo de eco (timeout 30ms = ~5 metros)
  uint32_t duration = pulseIn(PIN_ECHO, HIGH, DISTANCE_TIMEOUT_US);

  // Si timeout (duration=0) -> fuera de rango
  if (duration == 0) return DISTANCE_MAX_CM;

  // Convertir a cm (velocidad sonido 340m/s -> 58µs/cm ida y vuelta)
  uint16_t distance = duration / 58;
  return min(distance, DISTANCE_MAX_CM);
}

// ============================================================================
// FUNCIÓN: readSensors - Actualiza variables globales de sensores
/**
 * @brief Actualiza el estado global de todos los sensores.
 * Lee distancia (HC-SR04) y sensores de línea (TCRT5000 izquierdo/derecho).
 * TCRT5000: HIGH = línea negra detectada, LOW = suelo blanco.
 */
// ============================================================================
void readSensors() {
  currentDistance = readDistance();                    // Distancia frontal
  lastLineLeft  = digitalRead(PIN_LINE_LEFT)  == HIGH; // true = línea detectada (negro)
  lastLineRight = digitalRead(PIN_LINE_RIGHT) == HIGH; // true = línea detectada (negro)
  // Nota: TCRT5000 da HIGH sobre superficie negra (línea), LOW sobre blanca
}

// ============================================================================
// FUNCIÓN: handleLineDetected - Evita salir del dohyo (ring)
// Estrategia: retrocede -> gira -> para
/**
 * @brief Ejecuta maniobra de evasión al detectar línea del dohyo.
 * Secuencia: retrocede 300ms -> gira según sensor activado 400ms -> para.
 * LED: Azul=retrocede, Magenta=gira, Apagado=fin.
 * Si ambos sensores: gira 180° en sitio. Si uno: gira hacia lado opuesto.
 */
// ============================================================================
void handleLineDetected() {
  // 1. Retroceder rápido para salir de la línea
  moverRobot(-SPEED_MAX, -SPEED_MAX);
  setColor(0, 0, 1); // Azul = retrocediendo
  delay(300);

  // 2. Girar según qué sensor detectó la línea
  if (lastLineLeft && lastLineRight) {
    // Ambos sensores: girar 180° en el sitio
    moverRobot(SPEED_MAX, -SPEED_MAX);
  } else if (lastLineLeft) {
    // Solo izquierdo: girar a la derecha
    moverRobot(SPEED_MAX, -SPEED_MAX / 2);
  } else {
    // Solo derecho: girar a la izquierda
    moverRobot(-SPEED_MAX / 2, SPEED_MAX);
  }
  setColor(1, 0, 1); // Magenta = girando
  delay(400);

  // 3. Parar y apagar LED
  moverRobot(0, 0);
  setColor(0, 0, 0);
}

// ============================================================================
// FUNCIÓN: runSumoLogic - Lógica principal de combate sumo
// Prioridad 1: Línea (no caer) -> Prioridad 2: Enemigo detectado -> Buscar
/**
 * @brief Máquina de estados principal: decide movimiento según sensores.
 * Prioridades:
 *   1. Línea detectada -> handleLineDetected() (evitar caída)
 *   2. Enemigo <30cm  -> ataque frontal máxima velocidad (LED rojo)
 *   3. Enemigo 30-60cm -> aproximación media velocidad (LED naranja)
 *   4. Sin enemigo -> buscar girando sobre sí mismo (LED verde)
 */
// ============================================================================
void runSumoLogic() {
  // PRIORIDAD MÁXIMA: Línea detectada -> evitar caída
  if (lastLineLeft || lastLineRight) {
    handleLineDetected();
    return;
  }

  // ENEMIGO CERCA (<30cm): Ataque frontal a toda velocidad
  if (currentDistance < 30) {
    moverRobot(SPEED_MAX, SPEED_MAX);
    setColor(1, 0, 0); // Rojo = atacando
  }
  // ENEMIGO MEDIO (30-60cm): Aproximación controlada
  else if (currentDistance < 60) {
    moverRobot(SPEED_MAX / 2, SPEED_MAX / 2);
    setColor(1, 1, 0); // Naranja = acercándose
  }
  // SIN ENEMIGO: Buscar girando sobre sí mismo
  else {
    moverRobot(SPEED_MAX / 3, -SPEED_MAX / 3);
    setColor(0, 1, 0); // Verde = buscando
  }
}

// ============================================================================
// SETUP - Inicialización única al encender
/**
 * @brief Inicializa pines, servos, LED y comunicación serie.
 * Configura entradas/salidas, adjunta servos a pines PWM,
 * establece estado inicial (parado, LED off), espera 1s para colocar robot.
 */
// ============================================================================
void setup() {
  // Configurar pines de sensores
  pinMode(PIN_TRIG,       OUTPUT); // HC-SR04 Trigger
  pinMode(PIN_ECHO,       INPUT);  // HC-SR04 Echo
  pinMode(PIN_LINE_LEFT,  INPUT);  // TCRT5000 izquierdo
  pinMode(PIN_LINE_RIGHT, INPUT);  // TCRT5000 derecho

  // Configurar pines LED RGB (PWM por hardware en D9,D10,D11)
  pinMode(PIN_LED_R, OUTPUT);
  pinMode(PIN_LED_G, OUTPUT);
  pinMode(PIN_LED_B, OUTPUT);

  // Adjuntar servos a pines PWM (D5, D6)
  servoLeft.attach(PIN_SERVO_LEFT);
  servoRight.attach(PIN_SERVO_RIGHT);

  // Estado inicial: parado, LED apagado
  moverRobot(0, 0);
  setColor(0, 0, 0);

  // Serial para debug (opcional)
  Serial.begin(9600);
  delay(1000); // Espera 1s para colocar robot en dohyo
}

// ============================================================================
// LOOP - Bucle principal infinito
/**
 * @brief Bucle principal: lee sensores y ejecuta lógica de combate.
 * Ciclo continuo: readSensors() -> runSumoLogic() -> repetir.
 * Frecuencia limitada por tiempo de lectura de sensores (~20-30ms).
 */
// ============================================================================
void loop() {
  readSensors();    // 1. Leer sensores
  // runSumoLogic();   // 2. Decidir acción y mover
  // Pequeño delay para estabilidad (opcional, ~1ms)
  
  Serial.println("Lectura de sensores ");
  Serial.print("dist: ");Serial.print(currentDistance);Serial.print("\t"); 
  Serial.print("line l: ");Serial.print(lastLineLeft);Serial.print("\t");
  Serial.print("line r: ");Serial.print(lastLineRight);Serial.println();
  delay(1000);
  // setColor(0, 0, 1);
}