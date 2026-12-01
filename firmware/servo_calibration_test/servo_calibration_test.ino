/**
 * ============================================================================
 * Cursorial Spiky Lizard Robot — Hardware Calibration & Horn Assembly Sketch
 * ============================================================================
 * Upload BEFORE attaching aluminum/plastic servo horns onto the MG90S splines!
 * 1. Centers all 6 channels (FL, FR, RL, RR, NECK, TAIL) to 90 deg (1500 us).
 * 2. Reads MPU-6050 IMU and 2S LiPo battery voltage on GPIO34.
 * 3. Serial Monitor (115200 baud) interactive test commands:
 *      c           -> Center all servos to 0 deg offset (1500 us)
 *      f / r / l / x / n / t <deg> -> Move individual servo within SolidWorks bounds
 *      walktest    -> Slow +/-26 deg diagonal-pair sweep to check leg-chamber clearance
 *      fulltest    -> Full +/-32 deg single-leg sweep (watch chamber walls)
 */
#include <Arduino.h>
#include <Wire.h>
#include "robot_config.h"

#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
inline void calAttach(uint8_t pin, uint8_t ch) { ledcAttachChannel(pin, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS, ch); }
inline void calWriteUs(uint8_t pin, uint8_t ch, float us) {
    (void)ch;
    const float u = (us < SERVO_MIN_US) ? SERVO_MIN_US : ((us > SERVO_MAX_US) ? SERVO_MAX_US : us);
    ledcWrite(pin, static_cast<uint32_t>((u / 20000.0f) * 65535.0f + 0.5f));
}
#else
inline void calAttach(uint8_t pin, uint8_t ch) { ledcSetup(ch, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS); ledcAttachPin(pin, ch); }
inline void calWriteUs(uint8_t pin, uint8_t ch, float us) {
    (void)pin;
    const float u = (us < SERVO_MIN_US) ? SERVO_MIN_US : ((us > SERVO_MAX_US) ? SERVO_MAX_US : us);
    ledcWrite(ch, static_cast<uint32_t>((u / 20000.0f) * 65535.0f + 0.5f));
}
#endif

struct CalChan { const char* name; uint8_t pin; uint8_t ch; float lim; };
static CalChan g_chans[6] = {
    {"FL",   PIN_PWM_FL,   LEDC_CH_FL,   HIP_MAX_DEG},
    {"FR",   PIN_PWM_FR,   LEDC_CH_FR,   HIP_MAX_DEG},
    {"RL",   PIN_PWM_RL,   LEDC_CH_RL,   HIP_MAX_DEG},
    {"RR",   PIN_PWM_RR,   LEDC_CH_RR,   HIP_MAX_DEG},
    {"NECK", PIN_PWM_NECK, LEDC_CH_NECK, NECK_MAX_DEG},
    {"TAIL", PIN_PWM_TAIL, LEDC_CH_TAIL, TAIL_MAX_DEG},
};

void moveDeg(int idx, float rel_deg) {
    float c = (rel_deg < -g_chans[idx].lim) ? -g_chans[idx].lim : ((rel_deg > g_chans[idx].lim) ? g_chans[idx].lim : rel_deg);
    float us = SERVO_CENTER_US + c * SERVO_US_PER_DEG;
    calWriteUs(g_chans[idx].pin, g_chans[idx].ch, us);
    Serial.printf("  [%s GPIO%d] rel=%.1f deg -> %.0f us\n", g_chans[idx].name, g_chans[idx].pin, c, us);
}

void centerAll() {
    Serial.println("[CAL] Centering all 6 channels to 90 deg (1500 us) for horn assembly...");
    for (int i = 0; i < 6; ++i) moveDeg(i, 0.0f);
}

float readVbat() {
    uint32_t sum = 0;
    for (int i = 0; i < 16; ++i) sum += analogReadMilliVolts(PIN_VBAT_ADC);
    return (static_cast<float>(sum) / 16000.0f) * VBAT_DIVIDER_RATIO;
}

bool checkImu(int16_t& ax, int16_t& ay, int16_t& az) {
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(MPU6050_I2C_ADDR, static_cast<uint8_t>(6), true) != 6) return false;
    ax = (Wire.read() << 8) | Wire.read();
    ay = (Wire.read() << 8) | Wire.read();
    az = (Wire.read() << 8) | Wire.read();
    return true;
}

void setup() {
    Serial.begin(115200);
    delay(200);
    pinMode(PIN_LED_RUN, OUTPUT);
    pinMode(PIN_LED_WARN, OUTPUT);
    pinMode(PIN_BUZZER, OUTPUT);
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_VBAT_ADC, ADC_11db);

    for (int i = 0; i < 6; ++i) calAttach(g_chans[i].pin, g_chans[i].ch);
    centerAll();

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(0x6B); Wire.write(0x01);
    bool imu_ok = (Wire.endTransmission(true) == 0);
    Serial.printf("[CAL] MPU-6050 @ 0x68: %s | 2S LiPo: %.2f V\n", imu_ok ? "FOUND" : "NOT FOUND", readVbat());
    Serial.println("[CAL] Commands: c | walktest | fulltest | f/r/l/x/n/t <deg>");
}

uint32_t last_print = 0;

void loop() {
    if (Serial.available()) {
        String s = Serial.readStringUntil('\n');
        s.trim();
        if (s == "c") {
            centerAll();
        } else if (s == "walktest") {
            Serial.println("[CAL] Running slow +/-26 deg diagonal sweep...");
            for (int d = -26; d <= 26; d += 2) {
                moveDeg(0, -d); moveDeg(3, +d); moveDeg(1, +d); moveDeg(2, -d);
                delay(45);
            }
            centerAll();
        } else if (s == "fulltest") {
            Serial.println("[CAL] Running full +/-32 deg individual leg clearance sweep...");
            for (int i = 0; i < 4; ++i) {
                for (int d = -32; d <= 32; d += 4) { moveDeg(i, d); delay(40); }
                moveDeg(i, 0.0f);
            }
        } else if (s.length() >= 3 && s.charAt(1) == ' ') {
            float val = s.substring(2).toFloat();
            char k = s.charAt(0);
            if (k == 'f') moveDeg(0, val);
            else if (k == 'r') moveDeg(1, val);
            else if (k == 'l') moveDeg(2, val);
            else if (k == 'x') moveDeg(3, val);
            else if (k == 'n') moveDeg(4, val);
            else if (k == 't') moveDeg(5, val);
        }
    }

    if (millis() - last_print >= 1500) {
        last_print = millis();
        int16_t ax = 0, ay = 0, az = 0;
        bool ok = checkImu(ax, ay, az);
        digitalWrite(PIN_LED_RUN, !digitalRead(PIN_LED_RUN));
        Serial.printf("[TELEM] Vbat=%.2fV | IMU=%s Acc=(%d,%d,%d)\n", readVbat(), ok ? "OK" : "ERR", ax, ay, az);
    }
}
