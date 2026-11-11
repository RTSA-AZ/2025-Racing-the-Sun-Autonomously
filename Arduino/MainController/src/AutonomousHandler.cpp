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
    jetsonSteer = ZERO;
    recvInProg = false;
    receiveOverflow = false;
    Serial.println("Autonomous Handler Outputs Updated.");
}

bool AutonomousHandler::readSteeringFromSerial(int &steeringValue) {
    while (Serial.available()) {
        char read_char = Serial.read();
        
        // A new start marker also resynchronizes a partial or oversized frame.
        if (read_char == START_MARKER) {
            recvInProg = true;
            receiveOverflow = false;
            index = 0;
            continue;
        }

        if (!recvInProg) continue;

        if (read_char == END_MARKER) {
            recvInProg = false;
            //never parse a prefix of a message whose remaining characters did not fit.
            if (receiveOverflow) {
                receiveOverflow = false;
                index = 0;
                continue;
            }
            receivedCharacters[index] = '\0'; 
            
            //set steering here
            steeringValue = atoi(receivedCharacters);

            recvInProg = false;
            index = 0;

            return true;
        }

        if (receiveOverflow) continue;
        //reserve the last byte for the null terminator
        if (index < MAX_CHARACTERS - 1) {
            receivedCharacters[index++] = read_char;
        } else {
            receiveOverflow = true;
        }
    }

    return false;
}


void AutonomousHandler::sendSafeOutputs() {
    hardware.publishSteer(SERVO_OFF);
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
    if (readSteeringFromSerial(newSteering)) jetsonSteer = newSteering;
    //Compared to other handlers, the steering value is -400..400 with 0 being the center, the raw value read from the Jetson
    if (jetsonSteer > AUTONOMOUS_STEERING_OFF) return sendSafeOutputs();

    //steering reversed in autonomous mode for some reason, so use -steering
    int steerNorm = mapToClamped(-jetsonSteer, AUTONOMOUS_STEERING_LOW, AUTONOMOUS_STEERING_HIGH, NORMALIZED_NEG, NORMALIZED_POS);
    int correctedSteering = clamp(K_STEER * steerNorm, NORMALIZED_NEG, NORMALIZED_POS);
    unsigned long steerPwm = mapToClamped(correctedSteering, NORMALIZED_NEG, NORMALIZED_POS, SERVO_LOW, SERVO_HIGH);

    int pedalVal = findPedalTemp();
    unsigned long drivePwm = mapToClamped(pedalVal, PEDAL_LOW_RANGE, PEDAL_HIGH_RANGE, SERVO_AWAIT, SERVO_HIGH);
    // hardware.updateLCD(
    //     String("Auto: ") + String(jetsonSteer) + String(" - Jetson"),
    //     String("CSteer: ") + String(steerPwm) + String("us")
    // );
    updateMotors(steerPwm, drivePwm, now);
}


