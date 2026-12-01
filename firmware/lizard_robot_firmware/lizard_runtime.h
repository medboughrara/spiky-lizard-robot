#pragma once
/**
 * ============================================================================
 * Cursorial Spiky Lizard Robot — Complete ESP32 Runtime Controller
 * ============================================================================
 * Features:
 *   - 50 Hz 16-bit hardware LEDC PWM for 4x Hip MG90S + Opt Neck & Tail servos
 *   - Core 2.x & 3.x ESP32 Arduino LEDC compatibility
 *   - Built-in MPU-6050 Wire I2C driver (boot gyro bias cal + 200 Hz filter)
 *   - Flip / over-tilt emergency cutoff (|roll| or |pitch| > 55 deg)
 *   - 2S LiPo battery ADC1 telemetry (GPIO34) with buzzer & safe-park at 6.8V
 *   - Wi-Fi AP ("SpikyLizard_AP") + Web Control Dashboard + /api/telemetry JSON
 *   - Interactive 115200 baud Serial CLI (run, stop, neutral, cadence, steer...)
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include "robot_config.h"
#include "gait_engine.h"

#ifdef ENABLE_PCA9685
#include <Adafruit_PWMServoDriver.h>
#endif

// Core 2.x vs 3.x LEDC compatibility helpers
inline void servoAttachPin(uint8_t pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcAttachChannel(pin, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS, ch);
#else
    ledcSetup(ch, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
    ledcAttachPin(pin, ch);
#endif
}

inline void servoWriteUs(uint8_t pin, uint8_t ch, float us) {
    const float us_clamped = clampFloat(us, SERVO_MIN_US, SERVO_MAX_US);
    const uint32_t max_duty = (1UL << SERVO_PWM_RES_BITS) - 1UL; // 65535
    const uint32_t duty = static_cast<uint32_t>((us_clamped / 20000.0f) * static_cast<float>(max_duty) + 0.5f);
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    (void)ch;
    ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(ch, duty);
#endif
}

struct ServoChannel {
    const char* name;
    uint8_t pin;
    uint8_t ledc_ch;
    float dir;
    float trim_deg;
    float limit_deg;
    float last_cmd_deg;
};

struct ImuState {
    bool present = false;
    float gyro_bias_x = 0.0f;
    float gyro_bias_y = 0.0f;
    float gyro_bias_z = 0.0f;
    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    float yaw_deg = 0.0f;
    float gyro_z_dps = 0.0f;
    float temp_c = 25.0f;
};

enum class RobotMode : uint8_t {
    NEUTRAL = 0,
    RUNNING = 1,
    ESTOPPED = 2,
    LOW_BAT = 3
};

class LizardRobotApp {
public:
    WebServer server{80};
    GaitCommand cmd{};
    ImuState imu{};
    RobotMode mode = RobotMode::NEUTRAL;

    float vbat_v = 7.40f;
    bool imu_fallen = false;
    bool low_bat_warn = false;

    uint32_t run_start_ms = 0;
    uint32_t last_ctrl_us = 0;
    uint32_t last_bat_ms = 0;
    uint32_t last_led_ms = 0;
    bool led_blink_state = false;

    ServoChannel servos[6] = {
        {"fl",   PIN_PWM_FL,   LEDC_CH_FL,   DIR_FL,   DEFAULT_TRIM_FL_DEG,   HIP_MAX_DEG,  0.0f},
        {"fr",   PIN_PWM_FR,   LEDC_CH_FR,   DIR_FR,   DEFAULT_TRIM_FR_DEG,   HIP_MAX_DEG,  0.0f},
        {"rl",   PIN_PWM_RL,   LEDC_CH_RL,   DIR_RL,   DEFAULT_TRIM_RL_DEG,   HIP_MAX_DEG,  0.0f},
        {"rr",   PIN_PWM_RR,   LEDC_CH_RR,   DIR_RR,   DEFAULT_TRIM_RR_DEG,   HIP_MAX_DEG,  0.0f},
        {"neck", PIN_PWM_NECK, LEDC_CH_NECK, DIR_NECK, DEFAULT_TRIM_NECK_DEG, NECK_MAX_DEG, 0.0f},
        {"tail", PIN_PWM_TAIL, LEDC_CH_TAIL, DIR_TAIL, DEFAULT_TRIM_TAIL_DEG, TAIL_MAX_DEG, 0.0f},
    };

#ifdef ENABLE_PCA9685
    Adafruit_PWMServoDriver pca{PCA9685_I2C_ADDR};
    bool pca_present = false;
#endif

    void beep(uint16_t ms, uint8_t count = 1) {
        for (uint8_t i = 0; i < count; ++i) {
            digitalWrite(PIN_BUZZER, HIGH);
            delay(ms);
            digitalWrite(PIN_BUZZER, LOW);
            if (i + 1 < count) delay(ms);
        }
    }

    void writeServoDeg(size_t idx, float rel_deg) {
        ServoChannel& s = servos[idx];
        const float clamped = clampFloat(rel_deg, -s.limit_deg, s.limit_deg);
        s.last_cmd_deg = clamped;
        const float mech_deg = 90.0f + s.dir * (clamped + s.trim_deg);
        const float pulse_us = SERVO_MIN_US + clampFloat(mech_deg, 0.0f, 180.0f) * SERVO_US_PER_DEG;
        servoWriteUs(s.pin, s.ledc_ch, pulse_us);
    }

    void setAllNeutral() {
        for (size_t i = 0; i < 6; ++i) {
            writeServoDeg(i, 0.0f);
        }
    }

    float readBatteryVoltage() {
        uint32_t mv_sum = 0;
        constexpr int kSamples = 16;
        for (int i = 0; i < kSamples; ++i) {
            mv_sum += analogReadMilliVolts(PIN_VBAT_ADC);
        }
        const float adc_v = (static_cast<float>(mv_sum) / static_cast<float>(kSamples)) / 1000.0f;
        return adc_v * VBAT_DIVIDER_RATIO * VBAT_ADC_CAL_FACTOR;
    }

    bool initImu() {
        Wire.beginTransmission(MPU6050_I2C_ADDR);
        Wire.write(0x6B); // PWR_MGMT_1
        Wire.write(0x01); // Wake up, PLL with X gyro ref
        if (Wire.endTransmission(true) != 0) {
            return false;
        }
        delay(20);
        // Sample rate divider: 1kHz / (1 + 4) = 200 Hz
        Wire.beginTransmission(MPU6050_I2C_ADDR);
        Wire.write(0x19); Wire.write(4);
        Wire.endTransmission(true);
        // DLPF ~44 Hz (CONFIG = 3)
        Wire.beginTransmission(MPU6050_I2C_ADDR);
        Wire.write(0x1A); Wire.write(3);
        Wire.endTransmission(true);
        // Gyro +/- 500 deg/s (FS_SEL = 1 -> 0x08)
        Wire.beginTransmission(MPU6050_I2C_ADDR);
        Wire.write(0x1B); Wire.write(0x08);
        Wire.endTransmission(true);
        // Accel +/- 8g (AFS_SEL = 2 -> 0x10)
        Wire.beginTransmission(MPU6050_I2C_ADDR);
        Wire.write(0x1C); Wire.write(0x10);
        Wire.endTransmission(true);
        // Enable Data Ready INT (active high) on INT pin
        Wire.beginTransmission(MPU6050_I2C_ADDR);
        Wire.write(0x38); Wire.write(0x01);
        Wire.endTransmission(true);
        return true;
    }

    bool readRawImu(float& ax_g, float& ay_g, float& az_g, float& gx_dps, float& gy_dps, float& gz_dps, float& temp_c) {
        Wire.beginTransmission(MPU6050_I2C_ADDR);
        Wire.write(0x3B);
        if (Wire.endTransmission(false) != 0) return false;
        if (Wire.requestFrom(MPU6050_I2C_ADDR, static_cast<uint8_t>(14), true) != 14) return false;

        auto rd16 = []() -> int16_t {
            int16_t hi = Wire.read();
            int16_t lo = Wire.read();
            return static_cast<int16_t>((hi << 8) | lo);
        };
        const int16_t ax = rd16(), ay = rd16(), az = rd16();
        const int16_t tp = rd16();
        const int16_t gx = rd16(), gy = rd16(), gz = rd16();

        ax_g   = static_cast<float>(ax) / 4096.0f; // +/-8g
        ay_g   = static_cast<float>(ay) / 4096.0f;
        az_g   = static_cast<float>(az) / 4096.0f;
        temp_c = static_cast<float>(tp) / 340.0f + 36.53f;
        gx_dps = static_cast<float>(gx) / 65.5f;   // +/-500 dps
        gy_dps = static_cast<float>(gy) / 65.5f;
        gz_dps = static_cast<float>(gz) / 65.5f;
        return true;
    }

    void calibrateGyroBias(uint16_t samples = 200) {
        if (!imu.present) return;
        float bx = 0.0f, by = 0.0f, bz = 0.0f;
        uint16_t ok = 0;
        for (uint16_t i = 0; i < samples; ++i) {
            float ax, ay, az, gx, gy, gz, tc;
            if (readRawImu(ax, ay, az, gx, gy, gz, tc)) {
                bx += gx; by += gy; bz += gz;
                ++ok;
            }
            delay(4);
        }
        if (ok > 0) {
            imu.gyro_bias_x = bx / ok;
            imu.gyro_bias_y = by / ok;
            imu.gyro_bias_z = bz / ok;
        }
    }

    void updateImu(float dt_sec) {
        if (!imu.present) return;
        float ax, ay, az, gx, gy, gz, tc;
        if (!readRawImu(ax, ay, az, gx, gy, gz, tc)) return;
        gx -= imu.gyro_bias_x;
        gy -= imu.gyro_bias_y;
        gz -= imu.gyro_bias_z;
        imu.gyro_z_dps = gz;
        imu.temp_c = tc;

        const float acc_roll  = radToDeg(atan2f(ay, az));
        const float acc_pitch = radToDeg(atan2f(-ax, sqrtf(ay * ay + az * az)));
        constexpr float alpha = 0.98f;
        imu.roll_deg  = alpha * (imu.roll_deg  + gx * dt_sec) + (1.0f - alpha) * acc_roll;
        imu.pitch_deg = alpha * (imu.pitch_deg + gy * dt_sec) + (1.0f - alpha) * acc_pitch;
        imu.yaw_deg  += gz * dt_sec;

        if (fabsf(imu.roll_deg) > FALL_TILT_LIMIT_DEG || fabsf(imu.pitch_deg) > FALL_TILT_LIMIT_DEG) {
            if (!imu_fallen && mode == RobotMode::RUNNING) {
                imu_fallen = true;
                mode = RobotMode::ESTOPPED;
                setAllNeutral();
                beep(120, 2);
                Serial.println("[SAFETY] Excessive tilt detected -> E-STOP to neutral!");
            }
        }
    }

    void setupWebServer() {
        WiFi.mode(WIFI_AP);
        WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);

        server.on("/", HTTP_GET, [this]() {
            static const char kHtml[] PROGMEM = R"HTML(
<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Spiky Lizard Robot Control</title>
<style>
body{font-family:system-ui,sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:16px;max-width:540px}
h1{font-size:1.2rem;margin:0 0 8px;color:#38bdf8}.card{background:#1e293b;border-radius:10px;padding:14px;margin:10px 0}
button{padding:10px 14px;margin:4px;border:0;border-radius:8px;font-weight:700;cursor:pointer}
.run{background:#10b981;color:#052e16}.stop{background:#ef4444;color:#fff}.neu{background:#f59e0b;color:#111}
label{display:flex;justify-content:space-between;margin-top:8px;font-size:.9rem}input[type=range]{width:100%}
pre{background:#020617;padding:10px;border-radius:8px;font-size:.82rem;overflow:auto}
</style></head><body>
<h1>Cursorial Spiky Lizard Robot (ESP32)</h1>
<div class="card">
  <button class="run" onclick="cmd('run')">RUN TROT</button>
  <button class="neu" onclick="cmd('neutral')">NEUTRAL</button>
  <button class="stop" onclick="cmd('stop')">E-STOP</button>
  <label>Cadence (Hz) <span id="vc">2.5</span></label>
  <input id="cad" type="range" min="0.5" max="4.0" step="0.1" value="2.5" oninput="vc.textContent=this.value;setp()">
  <label>Steer Yaw (deg) <span id="vs">0</span></label>
  <input id="str" type="range" min="-25" max="25" step="1" value="0" oninput="vs.textContent=this.value;setp()">
  <label>Tail Wave (deg) <span id="vt">16</span></label>
  <input id="tal" type="range" min="0" max="20" step="1" value="16" oninput="vt.textContent=this.value;setp()">
</div>
<div class="card"><pre id="tel">Loading telemetry...</pre></div>
<script>
function cmd(m){fetch('/api/cmd?mode='+m);}
function setp(){fetch('/api/cmd?cadence='+cad.value+'&steer='+str.value+'&tail='+tal.value);}
setInterval(async()=>{try{const r=await fetch('/api/telemetry');const j=await r.json();
tel.textContent=JSON.stringify(j,null,2);}catch(e){}},350);
</script></body></html>)HTML";
            server.send_P(200, "text/html", kHtml);
        });

        server.on("/api/cmd", HTTP_GET, [this]() {
            if (server.hasArg("mode")) {
                const String m = server.arg("mode");
                if (m == "run" && mode != RobotMode::LOW_BAT) {
                    imu_fallen = false;
                    mode = RobotMode::RUNNING;
                    run_start_ms = millis();
                } else if (m == "stop") {
                    mode = RobotMode::ESTOPPED;
                    setAllNeutral();
                } else if (m == "neutral" && mode != RobotMode::LOW_BAT) {
                    imu_fallen = false;
                    mode = RobotMode::NEUTRAL;
                    setAllNeutral();
                }
            }
            if (server.hasArg("cadence")) cmd.cadence_hz = clampFloat(server.arg("cadence").toFloat(), 0.25f, 4.0f);
            if (server.hasArg("steer"))   cmd.steer_deg = clampFloat(server.arg("steer").toFloat(), -STEER_MAX_DEG, STEER_MAX_DEG);
            if (server.hasArg("tail"))    cmd.tail_amp_deg = clampFloat(server.arg("tail").toFloat(), 0.0f, TAIL_MAX_DEG);
            server.send(200, "application/json", "{\"ok\":true}");
        });

        server.on("/api/telemetry", HTTP_GET, [this]() {
            char buf[320];
            const char* mstr = (mode == RobotMode::RUNNING) ? "RUNNING" :
                               (mode == RobotMode::NEUTRAL) ? "NEUTRAL" :
                               (mode == RobotMode::LOW_BAT) ? "LOW_BAT" : "ESTOPPED";
            snprintf(buf, sizeof(buf),
                "{\"mode\":\"%s\",\"vbat\":%.2f,\"imu_ok\":%s,\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
                "\"cadence\":%.2f,\"steer\":%.1f,\"tail\":%.1f,\"hips\":[%.1f,%.1f,%.1f,%.1f]}",
                mstr, vbat_v, imu.present ? "true" : "false", imu.roll_deg, imu.pitch_deg, imu.yaw_deg,
                cmd.cadence_hz, cmd.steer_deg, cmd.tail_amp_deg,
                servos[0].last_cmd_deg, servos[1].last_cmd_deg, servos[2].last_cmd_deg, servos[3].last_cmd_deg);
            server.send(200, "application/json", buf);
        });

        server.begin();
    }

    void printStatus() {
        Serial.printf("[STATUS] Mode=%d | Vbat=%.2fV | IMU=%s R=%.1f P=%.1f Y=%.1f | Cad=%.2fHz Steer=%.1f Tail=%.1f | Hips=(%.1f, %.1f, %.1f, %.1f)\n",
            static_cast<int>(mode), vbat_v, imu.present ? "OK" : "NONE",
            imu.roll_deg, imu.pitch_deg, imu.yaw_deg,
            cmd.cadence_hz, cmd.steer_deg, cmd.tail_amp_deg,
            servos[0].last_cmd_deg, servos[1].last_cmd_deg, servos[2].last_cmd_deg, servos[3].last_cmd_deg);
    }

    void handleSerialCli() {
        if (!Serial.available()) return;
        String line = Serial.readStringUntil('\n');
        line.trim();
        if (line.length() == 0) return;

        if (line == "run") {
            if (mode == RobotMode::LOW_BAT) {
                Serial.println("[ERR] Battery below cutoff (6.8V). Recharge 2S LiPo!");
            } else {
                imu_fallen = false;
                mode = RobotMode::RUNNING;
                run_start_ms = millis();
                Serial.println("[OK] Running trot STARTED.");
            }
        } else if (line == "stop") {
            mode = RobotMode::ESTOPPED;
            setAllNeutral();
            Serial.println("[OK] Emergency STOP -> Neutral.");
        } else if (line == "neutral") {
            if (mode != RobotMode::LOW_BAT) {
                imu_fallen = false;
                mode = RobotMode::NEUTRAL;
                setAllNeutral();
                Serial.println("[OK] Parked at NEUTRAL.");
            }
        } else if (line.startsWith("cadence ")) {
            cmd.cadence_hz = clampFloat(line.substring(8).toFloat(), 0.25f, 4.0f);
            Serial.printf("[OK] Cadence=%.2f Hz\n", cmd.cadence_hz);
        } else if (line.startsWith("steer ")) {
            cmd.steer_deg = clampFloat(line.substring(6).toFloat(), -STEER_MAX_DEG, STEER_MAX_DEG);
            Serial.printf("[OK] Steer=%.1f deg\n", cmd.steer_deg);
        } else if (line.startsWith("tail ")) {
            cmd.tail_amp_deg = clampFloat(line.substring(5).toFloat(), 0.0f, TAIL_MAX_DEG);
            Serial.printf("[OK] TailAmp=%.1f deg\n", cmd.tail_amp_deg);
        } else if (line.startsWith("cal ")) {
            char side[12] = {0};
            float off = 0.0f;
            if (sscanf(line.c_str() + 4, "%10s %f", side, &off) == 2) {
                for (size_t i = 0; i < 6; ++i) {
                    if (strcmp(servos[i].name, side) == 0) {
                        servos[i].trim_deg = clampFloat(off, -15.0f, 15.0f);
                        if (mode == RobotMode::NEUTRAL) writeServoDeg(i, 0.0f);
                        Serial.printf("[OK] Trim %s = %.2f deg\n", side, servos[i].trim_deg);
                    }
                }
            }
        } else if (line == "sweep") {
            Serial.println("[SWEEP] Sweeping FL/FR/RL/RR +/-26 deg slowly...");
            for (int deg = -26; deg <= 26; deg += 2) {
                for (size_t i = 0; i < 4; ++i) writeServoDeg(i, static_cast<float>(deg));
                delay(25);
            }
            setAllNeutral();
            Serial.println("[SWEEP] Done.");
        } else if (line == "status") {
            printStatus();
        } else {
            Serial.println("Commands: run | stop | neutral | cadence <hz> | steer <deg> | tail <deg> | cal <fl|fr|rl|rr|neck|tail> <deg> | sweep | status");
        }
    }

    void begin() {
        Serial.begin(115200);
        delay(100);
        Serial.println("\n=== Cursorial Spiky Lizard Robot Booting (lizard_robot_v2) ===");

        pinMode(PIN_LED_RUN, OUTPUT);
        pinMode(PIN_LED_WARN, OUTPUT);
        pinMode(PIN_BUZZER, OUTPUT);
        pinMode(PIN_IMU_INT, INPUT);
        pinMode(PIN_TOF_XSHUT, OUTPUT);
        digitalWrite(PIN_LED_RUN, LOW);
        digitalWrite(PIN_LED_WARN, HIGH);
        digitalWrite(PIN_BUZZER, LOW);
        digitalWrite(PIN_TOF_XSHUT, LOW);

        analogReadResolution(12);
        analogSetPinAttenuation(PIN_VBAT_ADC, ADC_11db);

        for (size_t i = 0; i < 6; ++i) {
            servoAttachPin(servos[i].pin, servos[i].ledc_ch);
        }
        setAllNeutral();

        Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
        imu.present = initImu();
        if (imu.present) {
            Serial.println("[IMU] MPU-6050 detected at 0x68. Calibrating gyro bias (hold still)...");
            calibrateGyroBias(200);
            Serial.printf("[IMU] Bias XYZ = (%.2f, %.2f, %.2f) dps\n", imu.gyro_bias_x, imu.gyro_bias_y, imu.gyro_bias_z);
        } else {
            Serial.println("[IMU] Warning: MPU-6050 not responding on I2C (running open-loop gait).");
        }

#ifdef ENABLE_PCA9685
        pca.begin();
        pca.setPWMFreq(SERVO_PWM_FREQ_HZ);
        pca_present = true;
        Serial.println("[EXP] PCA9685 enabled on I2C 0x40.");
#endif

        vbat_v = readBatteryVoltage();
        Serial.printf("[PWR] Initial 2S LiPo Vbat = %.2f V\n", vbat_v);
        if (vbat_v > 4.5f && vbat_v < VBAT_CUTOFF_V) {
            mode = RobotMode::LOW_BAT;
            beep(150, 3);
            Serial.println("[PWR] CRITICAL LOW BATTERY -> Running disabled.");
        } else {
            digitalWrite(PIN_LED_WARN, LOW);
            beep(60, 1);
        }

        setupWebServer();
        Serial.printf("[WIFI] AP '%s' active -> Open http://%s\n", WIFI_AP_SSID, WiFi.softAPIP().toString().c_str());
        last_ctrl_us = micros();
    }

    void tick() {
        server.handleClient();
        handleSerialCli();

        const uint32_t now_us = micros();
        constexpr uint32_t kCtrlPeriodUs = 1000000UL / CONTROL_HZ; // 5000 us (200 Hz)
        if (static_cast<uint32_t>(now_us - last_ctrl_us) >= kCtrlPeriodUs) {
            const float dt_sec = static_cast<float>(now_us - last_ctrl_us) * 1e-6f;
            last_ctrl_us = now_us;

            updateImu(dt_sec);

            if (mode == RobotMode::RUNNING) {
                const float t_sec = static_cast<float>(millis() - run_start_ms) * 0.001f;
                const LizardJointTargets q = computeRunningTrotTargets(t_sec, cmd, imu.gyro_z_dps, true);
                writeServoDeg(0, radToDeg(q.fl_hip_yaw_rad));
                writeServoDeg(1, radToDeg(q.fr_hip_yaw_rad));
                writeServoDeg(2, radToDeg(q.rl_hip_yaw_rad));
                writeServoDeg(3, radToDeg(q.rr_hip_yaw_rad));
                writeServoDeg(4, radToDeg(q.neck_rad));
                writeServoDeg(5, radToDeg(q.tail_rad[0]));
            }
        }

        const uint32_t now_ms = millis();
        if (now_ms - last_bat_ms >= 500) {
            last_bat_ms = now_ms;
            vbat_v = 0.8f * vbat_v + 0.2f * readBatteryVoltage();
            if (vbat_v > 4.5f && vbat_v < VBAT_CUTOFF_V) {
                mode = RobotMode::LOW_BAT;
                setAllNeutral();
                low_bat_warn = true;
            } else if (vbat_v > 4.5f && vbat_v < VBAT_WARN_V) {
                low_bat_warn = true;
            } else {
                low_bat_warn = false;
            }
        }

        if (now_ms - last_led_ms >= 200) {
            last_led_ms = now_ms;
            led_blink_state = !led_blink_state;
            digitalWrite(PIN_LED_RUN, (mode == RobotMode::RUNNING) ? (led_blink_state ? HIGH : LOW) : LOW);
            digitalWrite(PIN_LED_WARN, (low_bat_warn || imu_fallen || mode == RobotMode::ESTOPPED) ? (led_blink_state ? HIGH : LOW) : LOW);
        }
    }
};
