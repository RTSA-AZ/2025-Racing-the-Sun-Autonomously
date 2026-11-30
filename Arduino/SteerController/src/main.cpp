#include "SteerController.h"

SteerController steerController;

void setup() {
    Serial.begin(115200);
    Serial.println(F("SteerController: starting initialization"));
    steerController.init();
    Serial.println(F("SteerController: initialization complete"));
}

void loop() {
    steerController.onLoop();
}
