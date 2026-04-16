#include <cstdint>
#include "Arduino.h"
#include "Servo.h"

class Handler {
protected:
    //Analog Pins
    static constexpr uint8_t PEDAL_PIN = A0;
    //Digital Pins
    //Remote Control
    static constexpr uint8_t EMERGENCY_STOP = 2,
                            STEERING = 3,
                            THROTTLE = 4,
                            STEER_SIGNAL_OUT = 6;
    //Misc
    static constexpr uint8_t GREEN_LIGHT_PIN = 49,
                            RED_LIGHT_PIN = 51,
                            HORN_PIN = 53;                  
    //Driving Motor
    static constexpr uint8_t SYREN_ADDR = 128,
                            DEVICE_NUMBER = 0x0B;
    //Driving Motor Controller Drive Constants
    static constexpr int OFF_DRIVE = 0,
                        LOW_DRIVE = 60,
                        MED_DRIVE = 100,
                        HIGH_DRIVE = 120;
    static constexpr int DRIVE_STEP_SIZE = 5,
                        RAMP_DELAY = 20;

    //Brake Actuator Constants
    static constexpr uint16_t DISENGAGE_BRAKE = 0,
                            ENGAGE_BRAKE = 300;

    //General
    unsigned long lastMotorUpdate = millis();

    //Driving/Braking Topic
    virtual void driveForward(uint8_t speed); //will need to be changed likely to accomodate changed motor drivers
    virtual void sendSyRenCommand(uint8_t cmd, uint8_t data);
    virtual void updateMotor(unsigned long time);

    virtual void setBrakeActuatorTarget(uint16_t target); //will need to be modified to accomodate changes in braking system
    
public:
    bool emergencyStopped = false;


    //Steering Topic
    int currentHeading = 0;

    virtual ~Handler() = default;
    //Signal Handling
    virtual void clearEStop();
    
    //Mode Handling Topic
    virtual void onChange() = 0; //Called when changing to the given handler, e.g. setting pins, horn, etc.
    virtual void handle() = 0; //Main handle loop, each handler calls this to do the majority of its tasks
    virtual void sendSteer(unsigned long steering) = 0;
    virtual void reset() = 0;
    virtual void init() = 0;
};
