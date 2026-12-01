#pragma once
/**
 * ============================================================================
 * Cursorial Spiky Lizard Robot (lizard_robot_v2) — Hardware Configuration
 * ============================================================================
 * Single Source of Truth matching:
 *   - KiCad Schematic: lizard_robot_v2/electronics/lizard_robot_circuit/
 *   - SolidWorks CAD:  lizard_robot_v2/final_spiky_lizard.SLDASM
 *   - Simulation Gait: lizard_robot_v2/gait_controller.py
 *
 * CRITICAL HARDWARE SAFETY NOTES:
 *   1. No servo PWM or active-high buzzer on ESP32 strapping pins
 *      (GPIO0, GPIO2 PWM avoid, GPIO5, GPIO12, GPIO15).
 *   2. Battery ADC uses GPIO34 (ADC1_CH6) because ADC2 is disabled during Wi-Fi.
 *   3. All hip targets are clamped inside SolidWorks interference-free bounds
 *      (+/- 32.0 deg mechanical limit; +/- 26.0 deg nominal running trot).
 */

#include <Arduino.h>

// ----------------------------------------------------------------------------
// 1. ESP32-WROOM-32E GPIO PIN MAPPING (Matches KiCad U1 Net Labels 1:1)
// ----------------------------------------------------------------------------
#define PIN_PWM_FL       16   // U1 Pin 27 -> R11 (220R) -> J6  (FL Hip MG90S)
#define PIN_PWM_FR       17   // U1 Pin 28 -> R12 (220R) -> J7  (FR Hip MG90S)
#define PIN_PWM_RL       18   // U1 Pin 30 -> R13 (220R) -> J8  (RL Hip MG90S)
#define PIN_PWM_RR       19   // U1 Pin 31 -> R14 (220R) -> J9  (RR Hip MG90S)
#define PIN_PWM_NECK     25   // U1 Pin 10 -> R15 (220R) -> J10 (Opt Neck Servo)
#define PIN_PWM_TAIL     26   // U1 Pin 11 -> R16 (220R) -> J11 (Opt Tail Base Servo)

#define PIN_I2C_SDA      21   // U1 Pin 33 -> 4.7k pullup -> U4 MPU-6050, J4, J5
#define PIN_I2C_SCL      22   // U1 Pin 36 -> 4.7k pullup -> U4 MPU-6050, J4, J5
#define PIN_IMU_INT      27   // U1 Pin 12 <- U4 MPU-6050 INT
#define PIN_TOF_XSHUT    32   // U1 Pin 8  -> J5 VL53L0X XSHUT

#define PIN_UART2_TX     14   // U1 Pin 13 -> J3 RC/Telemetry UART2 TX
#define PIN_UART2_RX     13   // U1 Pin 16 <- J3 RC/Telemetry UART2 RX

#define PIN_LED_RUN       2   // U1 Pin 24 -> R18 (330R) -> D3 Blue Run LED
#define PIN_LED_WARN      4   // U1 Pin 26 -> R19 (330R) -> D4 Red Warn LED
#define PIN_BUZZER       23   // U1 Pin 37 -> R20 (1k) -> Q1 MMBT2222A -> BZ1
#define PIN_VBAT_ADC     34   // U1 Pin 6  (ADC1_CH6) <- R1(20k)/R2(10k) Divider

// ----------------------------------------------------------------------------
// 2. LEDC HARDWARE PWM & MG90S SERVO TIMING PARAMETERS
// ----------------------------------------------------------------------------
static constexpr uint8_t  LEDC_CH_FL          = 0;
static constexpr uint8_t  LEDC_CH_FR          = 1;
static constexpr uint8_t  LEDC_CH_RL          = 2;
static constexpr uint8_t  LEDC_CH_RR          = 3;
static constexpr uint8_t  LEDC_CH_NECK        = 4;
static constexpr uint8_t  LEDC_CH_TAIL        = 5;

static constexpr uint32_t SERVO_PWM_FREQ_HZ   = 50;      // 20,000 us period
static constexpr uint8_t  SERVO_PWM_RES_BITS  = 16;      // 65536 steps (~0.305 us/step)
static constexpr float    SERVO_MIN_US        = 500.0f;  // 0 deg mechanical stop
static constexpr float    SERVO_CENTER_US     = 1500.0f; // 90 deg neutral stop
static constexpr float    SERVO_MAX_US        = 2500.0f; // 180 deg mechanical stop
static constexpr float    SERVO_US_PER_DEG    = 2000.0f / 180.0f; // 11.111 us/deg

// ----------------------------------------------------------------------------
// 3. SOLIDWORKS CAD ORIENTATION, SAFETY LIMITS & CALIBRATION TRIMS
// ----------------------------------------------------------------------------
// Hard SolidWorks interference-free bounds (final_spiky_lizard.SLDASM)
static constexpr float HIP_MAX_DEG            = 32.0f;
static constexpr float GAIT_THETA_MAX_DEG     = 26.0f;
static constexpr float NECK_MAX_DEG           = 30.0f;
static constexpr float TAIL_MAX_DEG           = 20.0f;
static constexpr float STEER_MAX_DEG          = 25.0f;

// Servo horn orientation signs relative to CAD (+Z output shaft direction).
// Rear servos (mg90s_servo-3,4) are rotated 180 deg around Y in CAD, keeping
// output shaft axis +Z upward. Flip sign (-1.0f) for any mechanically inverted horn.
static constexpr float DIR_FL                 = +1.0f;
static constexpr float DIR_FR                 = +1.0f;
static constexpr float DIR_RL                 = +1.0f;
static constexpr float DIR_RR                 = +1.0f;
static constexpr float DIR_NECK               = +1.0f;
static constexpr float DIR_TAIL               = +1.0f;

// Runtime default zero-point trim offsets (deg)
static constexpr float DEFAULT_TRIM_FL_DEG    = 0.0f;
static constexpr float DEFAULT_TRIM_FR_DEG    = 0.0f;
static constexpr float DEFAULT_TRIM_RL_DEG    = 0.0f;
static constexpr float DEFAULT_TRIM_RR_DEG    = 0.0f;
static constexpr float DEFAULT_TRIM_NECK_DEG  = 0.0f;
static constexpr float DEFAULT_TRIM_TAIL_DEG  = 0.0f;

// ----------------------------------------------------------------------------
// 4. POWER & BATTERY TELEMETRY CONSTANTS (2S LiPo 7.4V Nominal)
// ----------------------------------------------------------------------------
static constexpr float R1_OHM                 = 20000.0f;
static constexpr float R2_OHM                 = 10000.0f;
static constexpr float VBAT_DIVIDER_RATIO     = (R1_OHM + R2_OHM) / R2_OHM; // 3.0x
static constexpr float VBAT_ADC_CAL_FACTOR    = 1.000f;
static constexpr float VBAT_FULL_V            = 8.40f;
static constexpr float VBAT_WARN_V            = 7.00f;
static constexpr float VBAT_CUTOFF_V          = 6.80f;

// ----------------------------------------------------------------------------
// 5. IMU (MPU-6050) & SAFETY THRESHOLDS
// ----------------------------------------------------------------------------
static constexpr uint8_t MPU6050_I2C_ADDR     = 0x68;    // AD0 tied to GND in U4
static constexpr uint32_t I2C_CLOCK_HZ        = 400000;  // 400 kHz Fast Mode
static constexpr float FALL_TILT_LIMIT_DEG    = 55.0f;   // Auto-stop if flipped

// Optional I2C PCA9685 16-ch PWM driver connected to J4 (SDA=21, SCL=22)
// Uncomment to enable full 21-DOF servo actuation (hip_lift, ankle_yaw/roll, 4x tail):
// #define ENABLE_PCA9685
#ifdef ENABLE_PCA9685
static constexpr uint8_t PCA9685_I2C_ADDR     = 0x40;
#endif

// ----------------------------------------------------------------------------
// 6. WIFI ACCESS POINT & LOOP RATES
// ----------------------------------------------------------------------------
static constexpr const char* WIFI_AP_SSID     = "SpikyLizard_AP";
static constexpr const char* WIFI_AP_PASS     = "lizard1234";
static constexpr uint16_t    CONTROL_HZ       = 200;     // Matches 200 Hz sim dt=0.005s
static constexpr uint16_t    IMU_HZ           = 200;
