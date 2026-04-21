#include "ManualHandler.h"
#include "Arduino.h"
#include ""

ManualHandler::ManualHandler() {
    pedal = 0;
}

//Driving/Braking Topic
int ManualHandler::findPedalFiltered() {
    return filterPedal(analogRead(A0)); //Default to off
}

int ManualHandler::filterPedal(int pedalRaw) {
    return map(pedalRaw, PEDAL_LOW_RANGE, PEDAL_HIGH_RANGE, 0, 1000);
}

//Mode Handling Topic
void ManualHandler::onChange() {
    Serial.println("Changed to Manual Handler");

    Serial1.write(OFF_DRIVE);
    setBrakeActuatorTarget(DISENGAGE_BRAKE);
    
    uint8_t disabledPins[4] = {CLUTCH_PIN, GREEN_LIGHT_PIN, RED_LIGHT_PIN, HORN_PIN};
    for (uint8_t pin : disabledPins) {
        digitalWrite(pin, LOW);
    }

    delay(2000);
    Serial.println("Manual Handler Outputs Updated.");
}

void ManualHandler::handle() {
    //Steering Topic
    //@see SteerController

    //Driving/Braking Topic
    //(braking is handled by pedal)
    pedal = findPedalFiltered();
    Serial.println(pedal);
    int 
    updateMotors()
}