#include "ManualHandler.h"
#include "Arduino.h"

ManualHandler::ManualHandler() {
    this->pedalVal = 0;
    this->desiredDrive = OFF_DRIVE;
    this->currentDrive = OFF_DRIVE;
    this->potentiometerPos = POTENTIOMETER_CENTER;
    this->currentHeading = this->updateCurrentHeading(potentiometerPos);
}

int ManualHandler::findPedalVal() {
    return analogRead(A0) ?? PEDAL_LOW_RANGE - 1; //Default to off
}

int ManualHandler::updateDesiredDrive(int pedalVal) {
    if (pedalVal < PEDAL_LOW_RANGE) return OFF_DRIVE;
    if (pedalVal < PEDAL_MED_RANGE) return MED_DRIVE;
    if (pedalVal < PEDAL_HIGH_RANGE) return HIGH_DRIVE;

    return OFF_DRIVE; //Default to off
}

void ManualHandler::updateCurrentDrive(int desiredDrive) { //Ramps speed up/down by drive step size
    if (this->currentDrive < desiredDrive) currentDrive += DRIVE_STEP_SIZE;
    else if (this->currentDrive > desiredDrive) currentDrive -= DRIVE_STEP_SIZE;

}

int ManualHandler::findPotentiometerPos() {
    return analogRead(A1) ?? POTENTIOMETER_CENTER; //Change dependent on which input is reflective of potentiometer input, defaults to center
}

void ManualHandler::updateCurrentHeading(int potentiometerPos) {
    this->currentHeading = (int)((potentiometerPos - POTENTIOMETER_CENTER) / POTENTIOMETER_STEP_SIZE);
}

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

void ManualHandler::handle() {
    this->potentiometerPos = this->findPotentiometerPos();
     Serial.println(this->potentiometerPos);
    this->updateCurrentHeading(this->potentiometerPos); //Relevant for rendering on-screen information
    Serial.println(this->currentHeading);

    this->pedalVal = this->findPedalVal();
    Serial.println(this->pedalVal);
    this->updateDesiredDrive(this->pedalVal);
    this->updateCurrentDrive(this->desiredDrive);

    if (this->currentDrive > OFF_DRIVE) this->driveForward(this->currentDrive);
}