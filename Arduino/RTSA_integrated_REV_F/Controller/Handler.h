
//Interface for all Handlers

#include <cstdint>

class Handler {
    protected:
    static constexpr uint8_t SYREN_ADDR = 128;
    static constexpr uint16_t DISENGAGE_BRAKE = 0,
                            ENGAGE_BRAKE = 300;
                          
    static constexpr uint8_t CLUTCH_PIN = 47,
                            RED_LIGHT_PIN = 51, //I believe we only had 1 pin for the light, so this will probably need to be changed.
                            GREEN_LIGHT_PIN = 49,
                            HORN_PIN = 53;

    virtual void driveForward(uint8_t speed); //will need to be changed likely to accomodate changed motor drivers
    virtual void sendSyRenCommand(uint8_t cmd, uint8_t data);
    virtual void setBrakeActuatorTarget(uint16_t target); //will need to be modified to accomodate changes in braking system

    virtual void onChange() = 0; //Called when changing to the given handler, e.g. setting pins, horn, etc.

    public:
    virtual ~Handler() = default;
    virtual void handle() = 0; //Main handle loop, each handler calls this to do the majority of its tasks
};