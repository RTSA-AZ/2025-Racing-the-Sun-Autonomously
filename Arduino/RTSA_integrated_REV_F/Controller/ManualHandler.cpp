#include "ManualHandler.h"
#include "Arduino.h"
#include "ControllerUtils.h"
#include "HandlerConstants.h"

void ManualHandler::reset() {
    pedal = findPedal();
    drive = SERVO_AWAIT;
    lastMotorUpdate = millis();
}

//Driving/Braking Topic
int ManualHandler::findPedal() {
    return analogRead(PEDAL_PIN);
}

//Mode Handling Topic
void ManualHandler::onChange() {
    Serial.println("Changed to Manual Handler");

    reset();
    updateMotors(SERVO_OFF, drive, millis());
    hardware.setBrakeActuatorTarget(DISENGAGE_BRAKE);
    
    uint8_t disabledPins[3] = {GREEN_LIGHT_PIN, RED_LIGHT_PIN, HORN_PIN};
    for (uint8_t pin : disabledPins) {
        digitalWrite(pin, LOW);
    }

    Serial.println("Manual Handler Outputs Updated.");
}


void ManualHandler::handle() {
    if (emergencyStopped) return;

    unsigned long now = millis();

    pedal = findPedal();
    int pedalNormalized = mapToClamped(pedal, PEDAL_LOW_RANGE, PEDAL_HIGH_RANGE, ZERO, NORMALIZED_POS);
    drive = mapToClamped(pedalNormalized, ZERO, NORMALIZED_POS, SERVO_AWAIT, SERVO_HIGH);

    //Send low signal to steering motor when in manual mode to prevent steering motor from trying to turn
    updateMotors(SERVO_OFF, drive, now);  
}