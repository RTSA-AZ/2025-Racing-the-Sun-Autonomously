#include "ControllerUtils.h"
#include "AutonomousHandler.h"
#include "Arduino.h"

void AutonomousHandler::init() {
    isNewData = false;

}

void AutonomousHandler::onChange() {
    reset();
}

void AutonomousHandler::reset() {
    isNewData = false;
    receivedCharacters.clear();
}

int AutonomousHandler::readSteeringFromSerial() {
    static bool recvInProg = false;
    static uint8_t index = 0;
    char read_char;

    while (Serial.available() && !isNewData) {
        read_char = Serial.read();
        
        if (!recvInProg && read_char == START_MARKER) {
            recvInProg = true;
            continue;
        }

        if (read_char == END_MARKER) {
            receivedCharacters[index] = '\0'; 
            recvInProg = false;
            index = 0;
            isNewData = true;
            continue;
        }

        if (index > MAX_CHARACTERS - 1) continue;

        receivedCharacters[index] = read_char;
        index++;

    }

    return atoi(receivedCharacters);
}


void AutonomousHandler::sendSafeOutputs() {
    hardware.sendSteer(SERVO_OFF);
    hardware.sendDrive(SERVO_AWAIT);
    hardware.setBrakeActuatorTarget(ENGAGE_BRAKE);
}

void AutonomousHandler::handle() {
    if (emergencyStopped) return sendSafeOutputs();

    steering = readSteeringFromSerial();
                                                //whatever range you are writing from the jetson
    unsigned long steerPwm = mapToClamped(steering, -400, 400, SERVO_LOW, SERVO_HIGH);
    //1550 for testing purposes
    unsigned long drivePwm = 1550; //1100 = backwards all the way, 1500 = off/not moving, 1900 = forward all the way
    unsigned long now = millis();
    updateMotors(steerPwm, drivePwm, now);
}


