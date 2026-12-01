/**
 * ============================================================================
 * Cursorial Spiky Lizard Robot — Simple Plug-and-Play ESP32 Arduino Code
 * ============================================================================
 * Zero external libraries needed! Opens directly in Arduino IDE.
 * Board: "ESP32 Dev Module" | Upload Speed: 921600 | Serial Monitor: 115200
 *
 * Wiring matches the KiCad schematic (lizard_circuit):
 *   - FL Hip Servo  (J6)  -> GPIO 16 (via 220R, +5V, GND)
 *   - FR Hip Servo  (J7)  -> GPIO 17 (via 220R, +5V, GND)
 *   - RL Hip Servo  (J8)  -> GPIO 18 (via 220R, +5V, GND)
 *   - RR Hip Servo  (J9)  -> GPIO 19 (via 220R, +5V, GND)
 *   - Neck Servo    (J10) -> GPIO 25 (optional head yaw)
 *   - Tail Servo    (J11) -> GPIO 26 (optional tail wave)
 *   - Blue Run LED  (D3)  -> GPIO 2
 *
 * Serial Monitor Commands (115200 baud):
 *   r = Run trot | s = Stop (Neutral) | f = Straight
 *   l = Turn Left | d = Turn Right | + / - = Faster / Slower
 * ============================================================================
 */
#include <Arduino.h>
#include <math.h>

// ESP32 GPIO pins (exact match to KiCad schematic U1 & R11-R16/R18)
static const uint8_t PIN_FL   = 16;
static const uint8_t PIN_FR   = 17;
static const uint8_t PIN_RL   = 18;
static const uint8_t PIN_RR   = 19;
static const uint8_t PIN_NECK = 25;
static const uint8_t PIN_TAIL = 26;
static const uint8_t PIN_LED  = 2;

static const uint8_t PINS[6]  = {PIN_FL, PIN_FR, PIN_RL, PIN_RR, PIN_NECK, PIN_TAIL};
static const int8_t  DIRS[6]  = {+1, +1, +1, +1, +1, +1}; // Flip to -1 if a horn is mirrored
static const float   TRIMS[6] = {0, 0, 0, 0, 0, 0};       // Fine center offset in degrees

// Safe SolidWorks mechanical limits (chassis chamber clearance is +/-32 deg)
static const float HIP_LIMIT_DEG  = 30.0f;
static const float TROT_SWEEP_DEG = 26.0f;

// Runtime gait settings
bool  isRunning  = true;
float cadenceHz  = 2.5f;   // 2.5 strides/sec (running trot)
float steerDeg   = 0.0f;   // -25 (left) .. +25 (right)
float tailAmpDeg = 16.0f;
unsigned long startMs = 0;

void attachServo(uint8_t ch, uint8_t pin) {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
  ledcAttachChannel(pin, 50, 16, ch);
#else
  ledcSetup(ch, 50, 16);
  ledcAttachPin(pin, ch);
#endif
}

void writeServoAngle(uint8_t idx, float relDeg, float limitDeg) {
  if (relDeg < -limitDeg) relDeg = -limitDeg;
  if (relDeg >  limitDeg) relDeg =  limitDeg;

  float servoDeg = 90.0f + DIRS[idx] * (relDeg + TRIMS[idx]);
  if (servoDeg < 0.0f)   servoDeg = 0.0f;
  if (servoDeg > 180.0f) servoDeg = 180.0f;

  // MG90S pulse: 500 us (0 deg) .. 1500 us (90 deg) .. 2500 us (180 deg) at 50 Hz (20,000 us)
  float us = 500.0f + (servoDeg / 180.0f) * 2000.0f;
  uint32_t duty = (uint32_t)((us / 20000.0f) * 65535.0f + 0.5f);

#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
  ledcWrite(PINS[idx], duty);
#else
  ledcWrite(idx, duty);
#endif
}

void centerAllServos() {
  for (uint8_t i = 0; i < 6; ++i) writeServoAngle(i, 0.0f, 30.0f);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  for (uint8_t ch = 0; ch < 6; ++ch) attachServo(ch, PINS[ch]);

  centerAllServos();
  delay(2000); // Hold neutral pose for 2 seconds after power-on
  startMs = millis();

  Serial.println("\n=== Spiky Lizard Simple Running Code Ready ===");
  Serial.println("Commands: r=Run | s=Stop | f=Forward | l=Left | d=Right | +=Faster | -=Slower");
}

void handleSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'r') { isRunning = true; startMs = millis(); Serial.println("Mode: RUN"); }
    else if (c == 's') { isRunning = false; centerAllServos(); Serial.println("Mode: STOP"); }
    else if (c == 'f') { steerDeg = 0.0f;   Serial.println("Steer: STRAIGHT"); }
    else if (c == 'l') { steerDeg = -18.0f; Serial.println("Steer: LEFT"); }
    else if (c == 'd') { steerDeg = +18.0f; Serial.println("Steer: RIGHT"); }
    else if (c == '+') { cadenceHz = fminf(3.8f, cadenceHz + 0.3f); Serial.printf("Cadence: %.1f Hz\n", cadenceHz); }
    else if (c == '-') { cadenceHz = fmaxf(0.8f, cadenceHz - 0.3f); Serial.printf("Cadence: %.1f Hz\n", cadenceHz); }
  }
}

void loop() {
  handleSerial();

  if (!isRunning) {
    digitalWrite(PIN_LED, LOW);
    delay(20);
    return;
  }

  float tSec = (millis() - startMs) * 0.001f;
  float ramp = fminf(1.0f, tSec / 0.30f); // Smooth 0.30 s start ramp
  float phase = 2.0f * PI * cadenceHz * tSec;

  // Differential turn scaling (matches gait_controller.py)
  float steerNorm = steerDeg / 25.0f;
  float ampL = TROT_SWEEP_DEG * ramp * (1.0f - 0.55f * steerNorm);
  float ampR = TROT_SWEEP_DEG * ramp * (1.0f + 0.55f * steerNorm);

  float strideA =  cosf(phase); // Pair A: FL + RR
  float strideB = -cosf(phase); // Pair B: FR + RL (180 deg offset)

  writeServoAngle(0, -ampL * strideA, HIP_LIMIT_DEG); // FL
  writeServoAngle(1, +ampR * strideB, HIP_LIMIT_DEG); // FR
  writeServoAngle(2, -ampL * strideB, HIP_LIMIT_DEG); // RL
  writeServoAngle(3, +ampR * strideA, HIP_LIMIT_DEG); // RR

  // Optional active neck scan and counter-balance tail S-wave
  float neckDeg = (steerDeg * 0.6f + 5.0f * sinf(phase)) * ramp;
  float tailDeg = (-tailAmpDeg * sinf(phase) - steerDeg * 0.35f) * ramp;
  writeServoAngle(4, neckDeg, 30.0f);
  writeServoAngle(5, tailDeg, 20.0f);

  digitalWrite(PIN_LED, (sinf(phase) > 0.0f) ? HIGH : LOW);
  delay(10); // 100 Hz smooth servo update
}
