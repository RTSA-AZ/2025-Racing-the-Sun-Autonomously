#include "RemoteHandler.h"
#include "ControllerUtils.h"
#include "Arduino.h"
#include "Servo.h"

void RemoteHandler::init() {
    steerOutgoing.attach(STEER_SIGNAL_OUT);

    //Signals
    throttle = 0;
    steering = 0;
    emergencyStopSignal = ESTOP_LOW;
    signal = false;

    //Driving Topic
    lastMotorUpdate = millis();
    lastSignal = 0;
    targetDrive = OFF_DRIVE;
    currentDrive = OFF_DRIVE;
}

void RemoteHandler::reset() {
    //Signals
    throttle = findThrottle();
    steering = findSteering();
    emergencyStopSignal = findEmergencyStopSignal();
    signal = checkSignal(throttle, emergencyStopSignal, steering);
    lastSignal = signal ? millis() : 0;

    //Driving Topic
    lastMotorUpdate = millis();
    targetDrive = updateTargetDrive(signal, throttle, currentDrive);
    currentDrive = OFF_DRIVE;
}

void RemoteHandler::sendSafeOutputs() {
    targetDrive = OFF_DRIVE;
    currentDrive = OFF_DRIVE;

    sendSteer(STEERING_SIGNAL_LOW);
    driveForward(OFF_DRIVE);
}

//Shutdown/Emergency Stop Topic
//SD/EStop: Finding Signals from Pulsing In Values
int RemoteHandler::findEmergencyStopSignal() {
    return pulseIn(EMERGENCY_STOP, HIGH);
}

//SD/EStop: Determining Signal Strength
bool RemoteHandler::checkSignal(unsigned long throttle, unsigned emergencyStopSignal, unsigned long steering) { 
    if (throttle <= NO_THROTTLE_SIGNAL || emergencyStopSignal >= ESTOP_MED ||  steering == 0) return false;
    return true;
}

//Driving/Braking Topic
//D/B: Finding Signal from Pulsing in from Throttle
unsigned long RemoteHandler::findThrottle() {
    return pulseIn(THROTTLE, HIGH);
}

int RemoteHandler::updateTargetDrive(bool signal, unsigned long throttle, int currentDrive) {
    if (!signal || throttle < NO_DRIVE_THROTTLE_SIGNAL) return OFF_DRIVE;
    if (throttle < LOW_DRIVE_THROTTLE_SIGNAL) return LOW_DRIVE;
    if (throttle < MED_DRIVE_THROTTLE_SIGNAL) return MED_DRIVE;
    return HIGH_DRIVE; 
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

void RemoteHandler::sendSteer(unsigned long steering) {
    unsigned long toSend = signal ? steering : STEERING_SIGNAL_LOW;

    steerOutgoing.writeMicroseconds(toSend);
}

void RemoteHandler::onChange() {
    Serial.println("Changed to Remote Handler");

    unsigned long now = millis();
    reset();
    updateMotor(now);

    digitalWrite(GREEN_LIGHT_PIN, HIGH);
    digitalWrite(RED_LIGHT_PIN, LOW);

    Serial.println("Remote Handler Outputs Updated.");
}

void RemoteHandler::handle() {
    if (emergencyStopped) {
        sendSafeOutputs();
        setBrakeActuatorTarget(ENGAGE_BRAKE);
        return;
    }

    unsigned long now = millis();
    //Signals
    emergencyStopSignal = findEmergencyStopSignal();
    steering = findSteering(); 
    throttle = findThrottle();
    signal = checkSignal(throttle, emergencyStopSignal, steering);

    if (!signal) {
        if ((lastSignal != 0 && now - lastSignal > TIMEOUT_MS) || emergencyStopSignal >= ESTOP_MED) {
            emergencyStopped = true;
            sendSafeOutputs();
            setBrakeActuatorTarget(ENGAGE_BRAKE);
        }
       
        return;
    }

    lastSignal = now;
    //Steering Topic
    //@see SteerController
    sendSteer(steering);

    //Driving Topic
    targetDrive = updateTargetDrive(signal, throttle, currentDrive);
    currentDrive = updateCurrentDrive(currentDrive, targetDrive);
    
    updateMotor(now);
}

