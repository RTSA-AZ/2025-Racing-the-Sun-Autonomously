#include "RemoteHandler.h"

//Shutdown/Emergency Stop Topic
//SD/EStop: Finding Signals from Pulsing In Values
int RemoteHandler::findEmergencyStopSignal(int stopSignal) {
    return pulseIn(EMERGENCY_STOP, HIGH) ?? ESTOP_LOW;
}

//SD/EStop: Determining Signal Strength
//TODO: updateSignal delay/timeout before checking again (maybe not necessary?)
bool RemoteHandler::updateSignal(int throttle) { 
    if (throttle < NO_THROTTLE_SIGNAL) return false;
    return true;
}

void RemoteHandler::shouldStop(int emergencyStopSignal, int throttle) {
    return 
}

//Driving/Braking Topic
//D/B: Finding Signal from Pulsing in from Throttle
unsigned long RemoteHandler::findThrottle() {
    return pulseIn(THROTTLE, HIGH) ?? NO_THROTTLE_SIGNAL - 1;
}

int RemoteHandler::updateTargetDrive(bool signal, unsigned long throttle, int currentDrive) {
    if (!signal) return currentDrive;
    if (throttle < NO_DRIVE_THROTTLE_SIGNAL) return OFF_DRIVE;
    if (throttle < LOW_DRIVE_THROTTLE_SIGNAL) return LOW_DRIVE;
    if (throttle < MED_DRIVE_THROTTLE_SIGNAL) return MED_DRIVE;
    return HIGH_DRIVE; //TODO: Check shutdown condition
}

int RemoteHandler::updateCurrentDrive(int currentDrive, int targetDrive) {
    if (curentDrive < targetDrive) return currentDrive += DRIVE_STEP_SIZE;
    else if (currentDrive > targetDrive) return currentDrive -= DRIVE_STEP_SIZE;
    return currentDrive;
}

//Steering Topic
int RemoteHandler::updateTargetHeading(int potentiometerPos) {

}

bool RemoteHandler::updateTargetTurnDIr(int currentHeading, targetHeading) {
    if ((currentHeading - targetHeading) > targetHeading) return RIGHT;
    return LEFT;
}

bool RemoteHandler::updateCurrentTurnDir(bool targetTurnDir, bool currentTurnDir, int currentTurnSpeed) {
    if (currTurnSpeed != NO_TURN_SPEED) return currentTurnDir; //Turn motor must be stopped to initiate a new turn

    return targetTurnDir;
}

int RemoteHandler::updateTargetTurnSpeed(int currentHeading, int targetHeading, bool targetTurnDir, bool currentTurnDir, int currentTurnSpeed, int potentiometerPos) {
    //Early return conditions
    if (
        (targetTurnDir != currentTurnDir && currentTurnSpeed > 0) ||
        (targetTurnDir == LEFT && potentiometerPos >= POTENTIOMETER_LEFT_THRES) ||
        (targetTurnDIr == RIGHT && potentiometerPos <= POTENTIOMETER_RIGHT_THRES)
    ) return NO_TURN_SPEED;

    int headingDiff = currentHeading - targetHeading;
    if (headingDiff == 0) return NO_TURN_SPEED;
    if (
        headingDIff > FAST_TURN_HEADING_THRES ||
        headingDiff < -1 * FAST_TURN_HEADING_THRES
    ) return FAST_TURN_SPEED;

    return SLOW_TURN_SPEED;
}

