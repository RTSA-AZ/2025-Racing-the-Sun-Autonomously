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
    /**
     * @brief Attaches servos to their relevant pins (6, 7, 8).
     */
    void checkServoAttachments();
public:
    bool initialized = false;
    
    /**
     * @brief Initialization function for when setup() is called.
     */
    void begin();

    /** 
     * @brief Sends a PWM signal to the driving motor controller via writeMicroseconds (Servo.h).
     * @param drivePwm The PWM signal to be sent to the motor controller. 
     * @note This should range from 1100-1900 for normal operation, and anything below 1100 to disengage the motor.
     */
    void sendDrive(unsigned long pwm);

    /** @brief Sends a PWM signal to the steering motor from the back motor controler via writeMicroseconds (Servo.h).
     * @param steerPwm The PWM signal to be sent to the steering motor. 
     * @note This should range from 1100-1900 for normal operation, and anything below 1100 to disengage the motor.
     */
    void sendSteer(unsigned long pwm);

    /**
     * @brief Sets actuator target from 0 (deactivated) to 300 (fully extended) based on input PWM.
     * @see https://www.pololu.com/docs/0J38/3.b for input setup docs (requires setup and plugging into jrk controller)
     */ 
    void setBrakeActuatorTarget(unsigned long pwm);
}