#pragma once
#include <Arduino.h>
#include "ControllerUtils.h"
#include "HardwareManager.h"

class Handler {
protected:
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
