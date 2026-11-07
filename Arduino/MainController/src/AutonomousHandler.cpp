#include "ControllerUtils.h"
#include "AutonomousHandler.h"
#include "HandlerConstants.h"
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

int AutonomousHandler::findPedalTemp() {
    return analogRead(PEDAL_PIN);
}

void AutonomousHandler::handle() {
    if (emergencyStopped) return sendSafeOutputs();
    unsigned long now = millis();

    int newSteering;
    if (!readSteeringFromSerial(newSteering)) return;

    steering = newSteering;
    if (newSteering > 9000) return sendSafeOutputs();

    //steering reversed in autonomous mode for some reason, so use -steering
    int steerError = -steering * STEER_CORRECTION;
    int correctedSteering = Ksteer * steerError;
    unsigned long steerPwm = mapToClamped(correctedSteering, -400, 400, SERVO_LOW, SERVO_HIGH);

    int pedalVal = findPedalTemp();
    unsigned long drivePwm = mapToClamped(pedalVal, PEDAL_LOW_RANGE, PEDAL_HIGH_RANGE, SERVO_AWAIT, SERVO_HIGH);
    hardware.updateLCD(
        String("USB: ") + String(steering),
        String("Corrected Steer: ") + String(steerPwm) + String("us")
    );
    updateMotors(steerPwm, drivePwm, now);
}


