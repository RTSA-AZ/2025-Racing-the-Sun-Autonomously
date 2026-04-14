#include <cstdint>
#include "Arduino.h"

class Handler {
    protected:
    // static constexpr uint8_t CLUTCH_PIN = 47,
    //                         RED_LIGHT_PIN = 51, //I believe we only had 1 pin for the light, so this will probably need to be changed.
    //                         GREEN_LIGHT_PIN = 49,
    //                         HORN_PIN = 53,
    //                         EMERGENCY_STOP = 2,
    //                         THROTTLE = 4,
    //                         STEERING = 3,
    //                         STEERING_PWM = 9,
    //                         STEERING_DIRECTION = 8,
    //                         SYREN_ADDR = 128; //Motor controller address
    //Analog Pins
    static constexpr uint8_t PEDAL_PIN = A0,
                            POTENTIOMETER_PIN = A1,
                            STEERING_PWM = 9;
    //Digital Pins
    //Remote Control
    static constexpr uint8_t EMERGENCY_STOP = 2,
                            STEERING = 3,
                            THROTTLE = 4,
                            STEERING_DIRECTION = 8,
                            CLUTCH_PIN = 47;
    //Misc
    static constexpr uint8_t GREEN_LIGHT_PIN = 49,
                            RED_LIGHT_PIN = 51,
                            HORN_PIN = 53;
                            
    //Driving Motor
    static constexpr uint8_t SYREN_ADDR = 128;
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

    //Heading Topic Potentiometer Constants         
    static constexpr int POTENTIOMETER_CENTER = 480,
                        POTENTIOMETER_LEFT_THRES = 800,
                        POTENTIOMETER_RIGHT_THRES = 200,
                        POTENTIOMETER_STEP_SIZE = 10;
    //General
    unsigned long time = millis();

    //Steering Topic
    int potentiometerPos = -1;

    //Steering Topic
    int findPotentiometerPos(); //"Find" keyword for reading from analog
    virtual int updateCurrentHeading(int potentiometerPos); //returns step of wheel potentiometer

    //Driving/Braking Topic
    virtual void driveForward(uint8_t speed); //will need to be changed likely to accomodate changed motor drivers
    virtual void sendSyRenCommand(uint8_t cmd, uint8_t data);
    virtual void updateMotors() = 0;

    virtual void setBrakeActuatorTarget(uint16_t target); //will need to be modified to accomodate changes in braking system
    
    public:
    //Steering Topic
    int currentHeading = 0;

    virtual ~Handler() = default;
    //Mode Handling Topic
    virtual void onChange() = 0; //Called when changing to the given handler, e.g. setting pins, horn, etc.
    virtual void handle() = 0; //Main handle loop, each handler calls this to do the majority of its tasks
};