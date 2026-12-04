#include "ManualHandler.h"
#include "Arduino.h"
#include "ControllerUtils.h"
#include "HandlerConstants.h"

void ManualHandler::reset() {
    //Signals
    pedal = findPedal();
    drive = SERVO_AWAIT;

    //Motor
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

    Serial.println("Manual Handler Outputs Updated.");
}


void ManualHandler::handle() {
    unsigned long now = millis();
    if (emergencyStopped) return onEmergencyStop(now);
    //Light Color
    hardware.setLightColor(LightColor::OFF);

    pedal = findPedal();
    drive = mapToClamped(pedal, PEDAL_LOW_RANGE, PEDAL_HIGH_RANGE, SERVO_AWAIT, SERVO_HIGH);
   
    hardware.setLCDText(
        (String("Drive: ") + String(drive)).c_str(),
        (String("Turn: ") + String(SERVO_OFF)).c_str()
    );
    //Send low signal to steering motor when in manual mode to prevent steering motor from trying to turn
    updateMotors(SERVO_OFF, drive, now);  
}