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

int ManualHandler::normalizePedal(int pedalRaw) {
    return mapToClamped(pedalRaw, PEDAL_LOW_RANGE, PEDAL_HIGH_RANGE, ZERO, NORMALIZED_POS);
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
    //TODO: (Waiting for e-stop button) 
    //E-Stop and Loop Leave condition (send safe outputs/updateMotors both SERVO_OFF)

    //Steering Topic
    //@see SteerController (steering should not be sent to front motor in Manual Mode)

    //Driving/Braking Topic
    pedal = findPedal();
    int pedalNormalized = normalizePedal(pedal);

    //TODO: Moving backwards (invert normalized pedal) - requires another input boolean check
    //map normalized pedal value to servo range (SERVO_AWAIT to SERVO_HIGH) and clamp to that range
    drive = mapToClamped(pedalNormalized, ZERO, NORMALIZED_POS, SERVO_AWAIT, SERVO_HIGH);

    //Send low signal to steering motor when in manual mode to prevent steering motor from trying to turn
    updateMotors(SERVO_OFF, drive, now);  
}