//Manages hardware for the rear (wheels motor) Arduino
#pragma once
#include <Arduino.h>
#include <Servo.h>

class HardwareManager {
private:
    Servo steerOutServo;
    Servo driveOutServo;
    Servo brakeOutServo;

    void checkServoAttachments();
public:
    bool initialized = false;
    
    void begin();
    void sendSteer(unsigned long pwm);
    void sendDrive(unsigned long pwm);
    void setBrakeActuatorTarget(unsigned long pwm);
};