//Manages hardware for the rear (wheels motor) Arduino
#pragma once
#include <stdint.h>
#include "Arduino.h"
#include "Servo.h"

class HardwareManager {
private:
   static constexpr uint8_t STEER_OUT_PIN = 6,
                            DRIVE_OUT_PIN = 7,
                            BRAKE_OUT_PIN = 9;
    //Signal Constants
    static constexpr unsigned long SERVO_OFF = 800,
                                SERVO_LOW = 1100,
                                SERVO_AWAIT = 1500,
                                SERVO_HIGH = 1900;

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
}