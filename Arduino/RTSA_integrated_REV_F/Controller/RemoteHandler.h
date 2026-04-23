#include "Handler.h"
#include "Arduino.h"

class RemoteHandler : public Handler {

private:
    // Throttle/Signal Constants   
    static constexpr int TIMEOUT_MS = 3000;

    //Signal Hold Constants - Keeping old Value
    static constexpr int RC_HOLD_THRES = 10;

    //E-Stop/Signal Checks
    unsigned long lastSignal = 0;
    bool signal = false;
    int emergencyStopSignal = SERVO_LOW;

    // Driving/Braking Topic
    // RC "throttle" control value
    unsigned long throttle = SERVO_OFF;
    unsigned long throttleFiltered = SERVO_OFF;

    // Steering Topic
    // RC "steering" control value
    unsigned long steering = SERVO_OFF;
    unsigned long steeringFiltered = SERVO_AWAIT;

    // Shutdown/Emergency Stop Topic
    bool checkSignal(unsigned long throttle, unsigned emergencyStopSignal, unsigned long steering); 
    int findEmergencyStopSignal();   
    void sendSafeOutputs();

    // Driving/Braking Topic
    unsigned long findThrottle(); 

    // Steering Topic
    unsigned long findSteering();

public:
    explicit RemoteHandler(HardwareManager& hardwareRef) : Handler(hardwareRef) {}

    void onChange() override;
    void handle() override;
    void reset() override;
    void init() override;
};
