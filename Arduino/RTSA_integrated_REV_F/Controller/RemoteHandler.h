#include "Handler.h"
#include "Arduino.h"

class RemoteHandler : public Handler {

private:
    // Throttle/Signal Constants
    static constexpr int NO_THROTTLE_SIGNAL = 1050,
                         NO_DRIVE_THROTTLE_SIGNAL = 1275,
                         LOW_DRIVE_THROTTLE_SIGNAL = 1400,
                         MED_DRIVE_THROTTLE_SIGNAL = 1700,
                         HIGH_DRIVE_THROTTLE_SIGNAL = 1920;
    static constexpr int TIMEOUT_MS = 3000;

    // Emergency Stop Signal Constants -- via RC Controller
    static constexpr int ESTOP_HIGH = 1500,
                         ESTOP_LOW = 0,
                         THROTTLE_LOW = 10;

    // Steering Constants
    // Heading based on steering throttle/pot pos
    static constexpr int NUM_TURN_STEPS = (POTENTIOMETER_LEFT_THRES - POTENTIOMETER_RIGHT_THRES) / POTENTIOMETER_STEP_SIZE,
                         STEER_CENTER = 1490,
                         STEER_DZ_RADIUS = 10,
                         STEER_LEFT_MAX = STEER_CENTER + STEER_DZ_RADIUS * (NUM_TURN_STEPS / 2),
                         STEER_RIGHT_MAX = STEER_CENTER - STEER_DZ_RADIUS * (NUM_TURN_STEPS / 2);
    // turn speed of steering motor (into motor controller)
    static constexpr int NO_TURN_SPEED = 0,
                         SLOW_TURN_SPEED = 40,
                         FAST_TURN_SPEED = 130,
                         FAST_TURN_HEADING_THRES = 10,
                         TURN_STEP_SIZE = 10;
    static constexpr bool LEFT = LOW,
                          RIGHT = HIGH;

    // Shutdown/Emergency Stop Topic
    bool shutdown = false;
    bool emergencyStop = false;
    bool signal = false;
    int emergencyStopSignal = 1800;

    // Driving/Braking Topic
    // RC "throttle" control value
    unsigned long throttle = 0;

    // Steering Topic
    // RC "steering" control value
    unsigned long steering = 0;
    // Controller values
    int targetHeading = this->updateTargetHeading(STEER_CENTER);
    bool targetTurnDir = LEFT;
    int targetTurnSpeed = NO_TURN_SPEED;

    // Shutdown/Emergency Stop Topic
    bool updateSignal(int throttle); //
    int findEmergencyStopSignal();   //
    bool shouldStop(int emergencyStopSignal, int throttle);

    // Driving/Braking Topic
    unsigned long findThrottle(); //
    int updateTargetDrive(bool signal, unsigned long throttle, int currentDrive);
    int updateCurrentDrive(int currentDrive, int targetDrive);
    void updateMotors() override;

    // Steering Topic
    unsigned long findSteering();
    int updateTargetHeading(unsigned long steering);
    bool updateTargetTurnDir(int currentHeading, int targetHeading);                                                                                       //
    bool updateCurrentTurnDir(bool targetTurnDir, bool currentTurnDir, int currentTurnSpeed);                                                              //
    int updateTargetTurnSpeed(int currentHeading, int targetHeading, bool targetTurnDir, bool currentTurnDir, int currentTurnSpeed, int potentiometerPos); //
    int updateCurrentTurnSpeed(int currentTurnSpeed, int targetTurnSpeed);

public:
    int targetDrive = OFF_DRIVE;
    int currentDrive = OFF_DRIVE;
    bool currentTurnDir = LEFT;
    int currentTurnSpeed = NO_TURN_SPEED;

    void onChange() override;
    void handle() override;
};