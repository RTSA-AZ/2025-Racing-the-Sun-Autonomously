#include <stdint.h>
#include "ControllerUtils.h"
#include "Arduino.h"
#include "Servo.h"

class Handler {
protected:
    //Analog Pins
    static constexpr uint8_t PEDAL_PIN = A1;

    //Digital Pins
    //Remote Control
    static constexpr uint8_t THROTTLE_CMD_PIN = 2,
                            STEERING_CMD_PIN = 3,
                            ACTUATOR_CMD_PIN = 4,
                            CH4_CMD_PIN = 5; //will hold mode information for now, keeping track of here until it's implemented in actual controller

    //Sending to Back Motor/Steering Arduino
    static constexpr uint8_t STEER_OUT_PIN = 6,
                            DRIVE_OUT_PIN = 7,
                            BRAKE_OUT_PIN = 9;

    //Misc
    static constexpr uint8_t GREEN_LIGHT_PIN = 49,
                            RED_LIGHT_PIN = 51,
                            HORN_PIN = 53;                  
    //Signal Constants
    static constexpr unsigned long SERVO_OFF = 800,
                                SERVO_LOW = 1100,qq
                                SERVO_AWAIT = 1500,
                                SERVO_HIGH = 1900;

    //Normalization Constants
    static constexpr unsigned long NORMALIZED_NEG = -1000,
                                NORMALIZED_POS = 1000,
                                ZERO = 0;

    //Driving Motor Controller PWM Drive Constants
    static constexpr int RAMP_DELAY = 20;

    //Brake Actuator Constants
    static constexpr uint16_t DISENGAGE_BRAKE = SERVO_LOW, //These PWM signals map to 0-100 on the actuator.
                            ENGAGE_BRAKE = SERVO_HIGH;

    //General
    unsigned long lastMotorUpdate = millis();

    //Driving/Braking Topic
    //TODO: Move Servos to a separate manager file/object
    //so that each handler doesn't initialize a new set of servos each time
    Servo steerOutServo;
    Servo driveOutServo;
    Servo brakeOutServo;

    //Driving, Braking, Steering
    virtual void setupPinsServos();
    virtual void checkServoAttachments();
    virtual void updateMotors(unsigned long steerPwm, unsigned long drivePwm, unsigned long time);
    virtual void sendSteer(unsigned long steering);
    virtual void sendDrive(unsigned long drive);
    virtual void setBrakeActuatorTarget(unsigned long brake);
    
public:
    bool emergencyStopped = false;
    unsigned long drive = SERVO_AWAIT;

    virtual ~Handler() = default;
    //Signal Handling
    virtual void clearEStop();
    
    //Mode Handling Topic
    virtual void onChange() = 0; //Called when changing to the given handler, e.g. setting pins, horn, etc.
    virtual void handle() = 0; //Main handle loop, each handler calls this to do the majority of its tasks
    virtual void reset() = 0;
    virtual void init() = 0;
};
