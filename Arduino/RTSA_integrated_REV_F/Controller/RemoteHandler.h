#include "Handler.h"
#include "Arduino.h"

class RemoteHandler : public Handler {

private:
    // Throttle/Signal Constants
    //TODO: Should be switched to make the origin 1490 and moving backwards equal to reverse                         NO_DRIVE_THROTTLE_SIGNAL = 1275,
    static constexpr int STEERING_SIGNAL_LOW = 1000, 
                         NO_THROTTLE_SIGNAL = 978,
                         NO_DRIVE_THROTTLE_SIGNAL = 1200,
                         LOW_DRIVE_THROTTLE_SIGNAL = 1400,
                         MED_DRIVE_THROTTLE_SIGNAL = 1700,
                         HIGH_DRIVE_THROTTLE_SIGNAL = 1900;
    static constexpr int TIMEOUT_MS = 3000;

    // Emergency Stop Signal Constants -- via RC Controller
    static constexpr int ESTOP_LOW = 1100,
                        ESTOP_MED = 1500,
                        ESTOP_HIGH = 1900;

    //E-Stop/Signal Checks
    unsigned long lastSignal = 0;
    bool signal = false;
    int emergencyStopSignal = ESTOP_LOW;

    // Driving/Braking Topic
    // RC "throttle" control value
    unsigned long throttle = 0;

    // Steering Topic
    // RC "steering" control value
    unsigned long steering = 0;
    Servo steerOutgoing;

    // Shutdown/Emergency Stop Topic
    bool checkSignal(unsigned long throttle, unsigned emergencyStopSignal, unsigned long steering); 
    int findEmergencyStopSignal();   
    void reset() override;
    void sendSafeOutputs();

    // Driving/Braking Topic
    unsigned long findThrottle(); 
    int updateTargetDrive(bool signal, unsigned long throttle, int currentDrive);
    int updateCurrentDrive(int currentDrive, int targetDrive);

    // Steering Topic
    unsigned long findSteering();

public:
    int targetDrive = OFF_DRIVE;
    int currentDrive = OFF_DRIVE;

    void onChange() override;
    void handle() override;
    void sendSteer(unsigned long steering) override;
    void init() override;
};
