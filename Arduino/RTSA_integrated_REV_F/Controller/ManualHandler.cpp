#include "ManualHandler.h"
#include "Arduino.h"

ManualHandler::ManualHandler() {
    pedalVal = 0;
    targetDrive = OFF_DRIVE;
    currentDrive = OFF_DRIVE;
}

//Driving/Braking Topic
int ManualHandler::findPedalVal() {
    return analogRead(A0); //Default to off
}

int ManualHandler::updateTargetDrive(int pedalVal) {
    if (pedalVal < PEDAL_LOW_RANGE) return OFF_DRIVE;
    if (pedalVal < PEDAL_MED_RANGE) return MED_DRIVE;
    if (pedalVal < PEDAL_HIGH_RANGE) return HIGH_DRIVE;

    return OFF_DRIVE; //Default to off
}

int ManualHandler::updateCurrentDrive(int currentDrive, int targetDrive) { //Ramps speed up/down by drive step size
    if (currentDrive < targetDrive) return currentDrive += DRIVE_STEP_SIZE;
    else if (currentDrive > targetDrive) return currentDrive -= DRIVE_STEP_SIZE;
    return currentDrive;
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
    pedalVal = this->findPedalVal();
    Serial.println(this->pedalVal);
    targetDrive = this->updateTargetDrive(this->pedalVal);
    currentDrive = this->updateCurrentDrive(this->currentDrive, this->targetDrive);

    updateMotors(this->currentDrive);

    if (this->currentDrive > OFF_DRIVE) this->driveForward(this->currentDrive);
}