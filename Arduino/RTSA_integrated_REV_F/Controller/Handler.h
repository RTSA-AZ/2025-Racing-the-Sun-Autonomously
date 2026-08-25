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
    virtual void setupPins();
    virtual void updateMotors(unsigned long steerPwm, unsigned long drivePwm, unsigned long time);
public:
    bool emergencyStopped = false;
    unsigned long drive = SERVO_AWAIT;

    explicit Handler(HardwareManager& hardwareRef) : hardware(hardwareRef) {}
    virtual ~Handler() = default;
    //Signal Handling
    virtual void clearEStop();
    
    //Mode Handling Topic
    virtual void onChange() = 0; //Called when changing to the given handler, e.g. setting pins, horn, etc.
    virtual void handle() = 0; //Main handle loop, each handler calls this to do the majority of its tasks
    virtual void reset() = 0;
    virtual void init() = 0;
};
