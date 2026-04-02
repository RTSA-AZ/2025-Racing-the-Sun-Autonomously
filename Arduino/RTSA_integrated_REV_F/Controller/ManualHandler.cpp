#include "ManualHandler.h"
#include "Arduino.h"

ManualHandler::ManualHandler() {
    this->pedalVal = 0;
    this->targetDrive = OFF_DRIVE;
    this->currentDrive = OFF_DRIVE;
    this->potentiometerPos = POTENTIOMETER_CENTER;
    this->currentHeading = this->updateCurrentHeading(potentiometerPos);
}

//Driving/Braking Topic
int ManualHandler::findPedalVal() {
    return analogRead(A0) ?? PEDAL_LOW_RANGE - 1; //Default to off
}

int ManualHandler::updateTargetDrive(int pedalVal) {
    if (pedalVal < PEDAL_LOW_RANGE) return OFF_DRIVE;
    if (pedalVal < PEDAL_MED_RANGE) return MED_DRIVE;
    if (pedalVal < PEDAL_HIGH_RANGE) return HIGH_DRIVE;

    return OFF_DRIVE; //Default to off
}

int ManualHandler::updateCurrentDrive(int currentDrive, int targetDrive) { //Ramps speed up/down by drive step size
    if (this->currentDrive < targetDrive) return currentDrive += DRIVE_STEP_SIZE;
    else if (this->currentDrive > targetDrive) return currentDrive -= DRIVE_STEP_SIZE;
    return currentDrive;
}

//Steering Topic
int ManualHandler::findPotentiometerPos() {
    return analogRead(A1) ?? POTENTIOMETER_CENTER; //Change dependent on which input is reflective of potentiometer input, defaults to center
}

//Mode Handling Topic
void ManualHandler::onChange() {
    Serial.println("Changed to Manual Handler");

    Serial1.write(OFF_DRIVE);
    this->setBrakeActuatorTarget(DISENGAGE_BRAKE);
    
    uint8_t disabledPins[4] = [CLUTCH_PIN, GREEN_LIGHT_PIN, RED_LIGHT_PIN, HORN_PIN];
    for (uint8_t pin : disabledPins) {
        digitalWrite(pin, LOW);
    }

    delay(2000);
    Serial.println("Manual Handler Changed.");
}

void ManualHandler::updateMotors(int currentDrive) {
    this->driveForward(currentDrive);
    delay(rampDelay); //Consider replacing delays with sleep so it doesn't halt entire thread
}

void ManualHandler::handle() {

    //Steering Topic
    this->potentiometerPos = this->findPotentiometerPos();
    Serial.println(this->potentiometerPos);
    this->currentHeading = this->updateCurrentHeading(this->potentiometerPos); //Relevant for rendering on-screen information
    Serial.println(this->currentHeading);

    //Driving/Braking Topic
    //(braking is handled by pedal)
    this->pedalVal = this->findPedalVal();
    Serial.println(this->pedalVal);
    this->targetDrive = this->updateTargetDrive(this->pedalVal);
    this->updateCurrentDrive(this->currentDrive, this->targetDrive);

    this->updateMotors(this->currentDrive);

    if (this->currentDrive > OFF_DRIVE) this->driveForward(this->currentDrive);
}