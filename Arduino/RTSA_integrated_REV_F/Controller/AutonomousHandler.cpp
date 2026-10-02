#include "ControllerUtils.h"
#include "AutonomousHandler.h"
#include "Arduino.h"

void AutonomousHandler::init(long now) {
    lastMotorUpdate = now;
}

void AutonomousHandler::onChange() {
    reset();
}

void AutonomousHandler::reset() {
    index = 0;
    memset(receivedCharacters, 0, sizeof(receivedCharacters)); 
    Serial.println("Autonomous Handler Outputs Updated.");
}

bool AutonomousHandler::readSteeringFromSerial(int &steeringValue) {
    while (Serial.available()) {
        char read_char = Serial.read();
        
        if (!recvInProg) {
            if(read_char != START_MARKER) continue;
            recvInProg = true;
            continue;
        }

        if (read_char == END_MARKER) {
            receivedCharacters[index] = '\0'; 
            
            //set steering here
            steeringValue = atoi(receivedCharacters);

            recvInProg = false;
            index = 0;

            return true;
        }

        if (index > MAX_CHARACTERS - 1) continue;

        receivedCharacters[index++] = read_char;
    }

    return false;
}


void AutonomousHandler::sendSafeOutputs() {
    hardware.sendSteer(SERVO_OFF);
    hardware.sendDrive(SERVO_AWAIT);
    hardware.setBrakeActuatorTarget(ENGAGE_BRAKE);
}

void AutonomousHandler::handle() {
    if (emergencyStopped) return sendSafeOutputs();

    int newSteering;

    if (readSteeringFromSerial(newSteering)) {
        steering = newSteering;
        unsigned long steerPwm = mapToClamped(steering, -400, 400, SERVO_LOW, SERVO_HIGH);
        //1550 for testing purposes
        unsigned long drivePwm = 1550; //1100 = backwards all the way, 1500 = off/not moving, 1900 = forward all the way
        unsigned long now = millis();
        updateMotors(steerPwm, drivePwm, now);

    }
}


