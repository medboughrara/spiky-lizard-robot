/**
 * Cursorial Spiky Lizard Robot (lizard_robot_v2) — Arduino IDE Entry Sketch
 * Open this file in Arduino IDE 2.x (Board: "ESP32 Dev Module", 115200 baud)
 * or build via PlatformIO using lizard_robot_v2/firmware/platformio.ini.
 */
#include "robot_config.h"
#include "gait_engine.h"
#include "lizard_runtime.h"

LizardRobotApp g_robot;

void setup() {
    g_robot.begin();
}

void loop() {
    g_robot.tick();
}
