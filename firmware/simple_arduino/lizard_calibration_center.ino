/**
 * ============================================================================
 * Cursorial Spiky Lizard Robot — Step 1 Servo Centering / Assembly Helper
 * ============================================================================
 * Upload this FIRST before attaching the hip couplers and legs to the MG90S
 * servo shafts! All 6 outputs hold 90 deg (1500 us neutral midpoint).
 * Keep legs detached until servos stop jittering, then press the couplers onto
 * the splines pointing straight sideways (perpendicular to the body).
 */
#include <Arduino.h>

static const uint8_t SERVO_PINS[6] = {16, 17, 18, 19, 25, 26};
static const uint8_t PIN_LED = 2;

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);

  for (uint8_t ch = 0; ch < 6; ++ch) {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcAttachChannel(SERVO_PINS[ch], 50, 16, ch);
    ledcWrite(SERVO_PINS[ch], (uint32_t)((1500.0f / 20000.0f) * 65535.0f + 0.5f));
#else
    ledcSetup(ch, 50, 16);
    ledcAttachPin(SERVO_PINS[ch], ch);
    ledcWrite(ch, (uint32_t)((1500.0f / 20000.0f) * 65535.0f + 0.5f));
#endif
  }

  Serial.println("ALL 6 SERVO CHANNELS LOCKED AT 90 DEG NEUTRAL (1500 us).");
  Serial.println("Attach hip couplers perpendicular to body, then flash lizard_simple_run.ino.");
}

void loop() {
  digitalWrite(PIN_LED, !digitalRead(PIN_LED));
  delay(500);
}
