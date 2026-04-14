#include "RemoteHandler.h"
#include "ControllerUtils.h"
#include "Arduino.h"

//Shutdown/Emergency Stop Topic
//SD/EStop: Finding Signals from Pulsing In Values
int RemoteHandler::findEmergencyStopSignal() {
    return pulseIn(EMERGENCY_STOP, HIGH);
}

//SD/EStop: Determining Signal Strength
//TODO: updateSignal delay/timeout before checking again (maybe not necessary?)
bool RemoteHandler::updateSignal(int throttle) { 
    if (throttle < NO_THROTTLE_SIGNAL) return false;
    return true;
}
//TODO: impl
bool RemoteHandler::shouldStop(int emergencyStopSignal, int throttle) {
    return false;
}

//Driving/Braking Topic
//D/B: Finding Signal from Pulsing in from Throttle
unsigned long RemoteHandler::findThrottle() {
    return pulseIn(THROTTLE, HIGH);
}

int RemoteHandler::updateTargetDrive(bool signal, unsigned long throttle, int currentDrive) {
    if (!signal) return currentDrive;
    if (throttle < NO_DRIVE_THROTTLE_SIGNAL) return OFF_DRIVE;
    if (throttle < LOW_DRIVE_THROTTLE_SIGNAL) return LOW_DRIVE;
    if (throttle < MED_DRIVE_THROTTLE_SIGNAL) return MED_DRIVE;
    return HIGH_DRIVE; //TODO: Check shutdown condition
}

int RemoteHandler::updateCurrentDrive(int currentDrive, int targetDrive) {
    if (currentDrive < targetDrive) return currentDrive += DRIVE_STEP_SIZE;
    else if (currentDrive > targetDrive) return currentDrive -= DRIVE_STEP_SIZE;
    return currentDrive;
}

//Steering Topic
//S: Finding Signal from Pulsing in from Steering
unsigned long RemoteHandler::findSteering() {
    return pulseIn(STEERING, HIGH);
}

int RemoteHandler::updateTargetHeading(unsigned long steering) {
    int clamped = clamp((int) steering, STEER_LEFT_MAX, STEER_RIGHT_MAX);
    
    return (int) ((clamped - STEER_CENTER) / STEER_DZ_RADIUS);
}

bool RemoteHandler::updateTargetTurnDir(int currentHeading, int targetHeading) {
    if ((currentHeading - targetHeading) > targetHeading) return RIGHT;
    return LEFT;
}

bool RemoteHandler::updateCurrentTurnDir(bool targetTurnDir, bool currentTurnDir, int currentTurnSpeed) {
    if (currentTurnSpeed != NO_TURN_SPEED) return currentTurnDir; //Turn motor must be stopped to initiate a new turn

    return targetTurnDir;
}

int RemoteHandler::updateTargetTurnSpeed(int currentHeading, int targetHeading, bool targetTurnDir, bool currentTurnDir, int currentTurnSpeed, int potentiometerPos) {
    if (
        (targetTurnDir != currentTurnDir && currentTurnSpeed > 0) ||
        (targetTurnDir == LEFT && potentiometerPos >= POTENTIOMETER_LEFT_THRES) ||
        (targetTurnDir == RIGHT && potentiometerPos <= POTENTIOMETER_RIGHT_THRES)
    ) return NO_TURN_SPEED;

    int headingDiff = currentHeading - targetHeading;
    if (headingDiff == 0) return NO_TURN_SPEED;
    if (
        headingDiff > FAST_TURN_HEADING_THRES ||
        headingDiff < -1 * FAST_TURN_HEADING_THRES
    ) return FAST_TURN_SPEED;

    return SLOW_TURN_SPEED;
}

int RemoteHandler::updateCurrentTurnSpeed(int currentTurnSpeed, int targetTurnSpeed) {
    switch(targetTurnSpeed) {
        case NO_TURN_SPEED:  
            return currentTurnSpeed > 0 ? currentTurnSpeed -= TURN_STEP_SIZE : currentTurnSpeed;
        case SLOW_TURN_SPEED:
        case FAST_TURN_SPEED:
            return currentTurnSpeed < targetTurnSpeed ? currentTurnSpeed += TURN_STEP_SIZE : currentTurnSpeed;
        default:
            return currentTurnSpeed -= TURN_STEP_SIZE;
    }
}

void RemoteHandler::updateMotors() {
    analogWrite(STEERING_PWM, this->currentTurnSpeed);
    digitalWrite(STEERING_DIRECTION, this->currentTurnDir);
    this->driveForward(this->currentDrive);
    delay(RAMP_DELAY);
}

void RemoteHandler::onChange() {
    Serial.println("Changed to Remote Handler");
    this->currentTurnSpeed = NO_TURN_SPEED;
    this->currentTurnDir = LEFT;
    this->currentDrive = OFF_DRIVE;
    this->updateMotors();

    digitalWrite(CLUTCH_PIN, HIGH);
    digitalWrite(GREEN_LIGHT_PIN, HIGH);
    digitalWrite(RED_LIGHT_PIN, LOW);

    delay(2000);

    Serial.println("Remote Handler Outputs Updated.")
}

void RemoteHandler::handle() {
    //Signals
    this->emergencyStopSignal = this->findEmergencyStopSignal();
    this->steering = this->findSteering(); 
    this->throttle = this->findThrottle();
    this->potentiometerPos = findPotentiometerPos();
    //update vars:
    this->time = millis();

    //Steering Topic
    this->currentHeading = this->updateCurrentHeading(this->potentiometerPos);
    this->targetHeading = this->updateTargetHeading(this->steering);

    this->targetTurnDir = this->updateTargetTurnDir(this->currentHeading, this->targetHeading);
    this->currentTurnDir = this->updateCurrentTurnDir(this->targetTurnDir, this->currentTurnDir, this->currentTurnSpeed);

    this->targetTurnSpeed = this->updateTargetTurnSpeed(this->currentHeading, this->targetHeading, this->targetTurnDir, this->currentTurnDir, this->currentTurnSpeed, this->potentiometerPos);
    this->currentTurnSpeed = this->updateCurrentTurnSpeed(this->currentTurnSpeed, this->targetTurnSpeed);

    //Driving Topic
    this->targetDrive = this->updateTargetDrive(this->signal, this->throttle, this->currentDrive);
    this->currentDrive = this->updateCurrentDrive(this->currentDrive, this->targetDrive);
    
    this->updateMotors();
}

