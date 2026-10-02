#pragma once
#include <Arduino.h>
#include "ControllerUtils.h"
#include "HardwareManager.h"
#include "HandlerConstants.h"

class Handler {
protected:
    //General
    HardwareManager& hardware;
    unsigned long lastMotorUpdate = millis();

    //Driving, Braking, Steering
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
    /**
     * @brief Called when changing to the given handler, e.g. setting pins, horn, etc.
     * @note This is called from the main loop when the mode changes, and should be used to reset any state or set outputs for the new mode.
     */
    virtual void onChange() = 0;
    /**
     * @brief Main handle loop, each handler calls this to do the majority of its tasks.
     * @note This is called from the main loop when the mode is active, and should used to read inputs, update kart state and send outputs to motors/actuators.
     * @note This should be called frequently, and should not block for long periods of time. (called on every loop)
     */
    virtual void handle() = 0;
    /**
     * @brief Resets the handler to its initial state, e.g. setting pins, horn, etc.
     * @note This is called from the main loop when the mode changes, and should be used to reset any state or set outputs for the new mode.
     */
    virtual void reset() = 0;
    /**
     * @brief Initializes the lastMotorUpdate variable to the given time.
     * @param now The current time in milliseconds. Often called via millis() (Arduino.h).
     * @note This should be called for each handler in setup() for the .ino, to ensure that the first call to updateMotors() does not block due to RAMP_DELAY.
     */
    virtual void init(long now);

    virtual void activateEStop();
    virtual int findEmergyencyStopSignal();
};
