#include "SteerController.h"

SteerController steerController;

void setup() {
    Serial.begin(115200);
    steerController.init();
}

void loop() {
    steerController.onLoop();
}
