#include "ManualHandler.h"
#include "Arduino.h"
#include "ControllerUtils.h"
#include "ControllerConstants.h"

void ManualHandler::init () {
    setupPins();
    pedal = 0;
    lastMotorUpdate = millis();
}

void ManualHandler::reset() {
    pedal = findPedalFiltered();
    drive = SERVO_AWAIT;
    lastMotorUpdate = millis();
}

//Driving/Braking Topic
int ManualHandler::findPedalFiltered() {
    return normalizePedal(analogRead(PEDAL_PIN)); //Default to off
}

int ManualHandler::normalizePedal(int pedalRaw) {
    return clamp(map(pedalRaw, PEDAL_LOW_RANGE, PEDAL_HIGH_RANGE, ZERO, NORMALIZED_POS), ZERO, NORMALIZED_POS);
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
    unsigned long now = millis();
    //TODO: (Waiting for e-stop button) 
    //E-Stop and Loop Leave condition (send safe outputs/updateMotors both SERVO_OFF)

    //Steering Topic
    //@see SteerController (steering should not be sent to motor)

    //Driving/Braking Topic
    pedal = findPedalFiltered();

    //TODO: Moving backwards (invert normalized pedal) - requires another input boolean check
    drive = unsigned1000ToMicroSeconds(pedal, SERVO_AWAIT, SERVO_HIGH);

    //Send low signal to steering motor when in manual mode to prevent steering motor from trying to turn
    updateMotors(SERVO_OFF, drive, now);  
}