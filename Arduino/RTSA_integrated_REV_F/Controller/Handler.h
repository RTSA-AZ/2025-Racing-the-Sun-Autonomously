#pragma once
#include <stdint.h>
#include "ControllerUtils.h"
#include "HardwareManager.h"
#include "Arduino.h"

class Handler {
protected:
    //Analog Pins
    static constexpr uint8_t PEDAL_PIN = A0;

    //Digital Pins
    //Remote Control
    static constexpr uint8_t THROTTLE_CMD_PIN = 2,
                            STEERING_CMD_PIN = 3,
                            ACTUATOR_CMD_PIN = 4,
                            CH4_CMD_PIN = 5; //will hold mode information for now, keeping track of here until it's implemented in actual controller
    //@see HardwareManager for Servo out pins

    //Misc
    static constexpr uint8_t GREEN_LIGHT_PIN = 49,
                            RED_LIGHT_PIN = 51,
                            HORN_PIN = 53;                  
    //Signal Constants
    static constexpr unsigned long SERVO_OFF = 800,
                                SERVO_LOW = 1100,
                                SERVO_AWAIT = 1500,
                                SERVO_HIGH = 1900;

    //Normalization Constants
    static constexpr int NORMALIZED_NEG = -1000,
                        NORMALIZED_POS = 1000,
                        ZERO = 0;

    //Driving Motor Controller PWM Drive Constants
    static constexpr int RAMP_DELAY = 20;

    //Brake Actuator Constants
    static constexpr uint16_t DISENGAGE_BRAKE = SERVO_LOW,
                            ENGAGE_BRAKE = SERVO_HIGH;

    //General
    HardwareManager& hardware;
    unsigned long lastMotorUpdate = 0;

    //Driving, Braking, Steering
    /** 
     * @brief Sets up pins and servos to be used by the handler. Should be called in setup() of .ino.
     */
    virtual void setupPins();

    /**
     * @brief  Sends PWM signals to the steering and driving controllers/motors.
     * @param steerPwm The PWM signal to be sent to the steering motor.
     * @param drivePwm The PWM signal to be sent to the driving motor controller.
     * @param time The current time in milliseconds. Often called via millis() (Arduino.h).
     * @note Will not update the motors if the function has been called before the RAMP_DELAY has passed.
     */
    virtual void updateMotors(unsigned long steerPwm, unsigned long drivePwm, unsigned long time);
public:
    bool emergencyStopped = false;
    unsigned long drive = SERVO_AWAIT;

    explicit Handler(HardwareManager& hardwareRef) : hardware(hardwareRef) {}
    virtual ~Handler() = default;
    //Signal Handling
    /** 
     * @brief Clears emergency-stop, releases brakes, and resets the handler. Should be called outside the system via a .ino.
     */
    virtual void clearEStop();
    
    //Mode Handling Topic
    virtual void onChange() = 0; //Called when changing to the given handler, e.g. setting pins, horn, etc.
    virtual void handle() = 0; //Main handle loop, each handler calls this to do the majority of its tasks
    virtual void reset() = 0;
    virtual void init() = 0;
};
