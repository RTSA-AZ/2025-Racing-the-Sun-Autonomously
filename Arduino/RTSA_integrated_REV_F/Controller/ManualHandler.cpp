#include "ManualHandler.h"
#include "Arduino.h"
#include "ControllerUtils.h"

ManualHandler::ManualHandler() {
    pedal = 0;
    lastMotorUpdate = millis();
}

void ManualHandler::init () {
    pedal = 0;
    lastMotorUpdate = millis();
}

void ManualHandler::reset() {
    pedal = findPedalFiltered();
    lastMotorUpdate = millis();
}

//Driving/Braking Topic
int ManualHandler::findPedalFiltered() {
    return normalizePedal(analogRead(PEDAL_PIN)); //Default to off
}

/** Normalizes the pedal value by clamping the value after it has been mapped from 0-1000
* @param {number} pedalRaw - The raw pedal value (ranging from 170-640).
* @returns {number} A normalized pedal value between 0-1000.
*/
int ManualHandler::normalizePedal(int pedalRaw) {
    return clamp(map(pedalRaw, PEDAL_LOW_RANGE, PEDAL_HIGH_RANGE, ZERO, NORMALIZED_POS), ZERO, NORMALIZED_POS);
}

//Mode Handling Topic
void ManualHandler::onChange() {
    Serial.println("Changed to Manual Handler");

    reset();
    updateMotors(SERVO_OFF, SERVO_OFF, millis());
    setBrakeActuatorTarget(DISENGAGE_BRAKE);
    
    uint8_t disabledPins[4] = {CLUTCH_PIN, GREEN_LIGHT_PIN, RED_LIGHT_PIN, HORN_PIN};
    for (uint8_t pin : disabledPins) {
        digitalWrite(pin, LOW);
    }

    delay(2000);
    Serial.println("Manual Handler Outputs Updated.");
}

void ManualHandler::handle() {
    unsigned long now = millis();
    //TODO: E-Stop and Loop Leave condition (send safe outputs/updateMotors both SERVO_OFF)

    //Steering Topic
    //@see SteerController (steering should not be sent to motor)

    //Driving/Braking Topic
    pedal = findPedalFiltered();
    Serial.println(pedal);
    unsigned long normalizedPedal = normalizePedal(pedal);
    //TODO: Moving backwards (invert normalized pedal) - requires another input boolean check
    drive = signed1000ToMicroSeconds(normalizedPedal, SERVO_AWAIT, SERVO_HIGH);
    //TODO: Braking (manual pedal)

    //Send low signal to steering motor when in manual mode to prevent steering motor from trying to turn
    
    updateMotors(SERVO_OFF, drive, now);  
}