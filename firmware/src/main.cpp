#include <Arduino.h>
#include "lizard_runtime.h"

LizardRobotApp g_robot;

void setup() {
    g_robot.begin();
}

void loop() {
    g_robot.tick();
}
