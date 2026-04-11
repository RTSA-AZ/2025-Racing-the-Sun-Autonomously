#include "Handler.h"
#include "Arduino.h"


class RemoteHandler : public Handler {

    private:
        //Throttle/Signal Constants
        static constexpr int NO_THROTTLE_SIGNAL = 1050,
                            NO_DRIVE_THROTTLE_SIGNAL = 1275,
                            LOW_DRIVE_THROTTLE_SIGNAL = 1400,
                            MED_DRIVE_THROTTLE_SIGNAL = 1700,
                            HIGH_DRIVE_THROTTLE_SIGNAL = 1920;
        static constexpr int TIMEOUT_MS = 3000;

        //Emergency Stop Signal Constants -- via RC Controller
        static constexpr int ESTOP_HIGH = 1500,
                            ESTOP_LOW = 0,
                            THROTTLE_LOW = 10;

        //Steering Constants
        //turn speed of steering motor (into motor controller)
        static constexpr int NO_TURN_SPEED = 0,
                            SLOW_TURN_SPEED = 40,
                            FAST_TURN_SPEED = 130,
                            FAST_TURN_HEADING_THRES = 10;            
        static constexpr bool LEFT = LOW,
                            RIGHT = HIGH;

        //Shutdown/Emergency Stop Topic
        bool shutdown = false;
        int emergencyStop = false;
        bool signal = false;
        int emergencyStopSignal = 1800;

        //Driving/Braking Topic
        //RC "throttle" control value
        unsigned long throttle = 0;

        //Steering Topic
        //RC "steering" control value
        unsigned long steering = 0;
        //Controller values
        bool targetTurnDir = LEFT;
        int targetTurnSpeed = 0;

        //Shutdown/Emergency Stop Topic
        bool updateSignal(int throttle);//
        int findEmergencyStopSignal(int stopSignal);//
        bool shouldStop(int emergencyStopSignal, int throttle);

        //Driving/Braking Topic
        unsigned long findThrottle();//
        int updateTargetDrive(unsigned long throttle, int currentDrive) override;//
        int updateCurrentDrive(int currentDrive, int targetDrive) override;//maybe should move this to top for checking shutdown
        //
        //Steering Topic
        int updateTargetHeading(unsigned long steering);
        bool updateTargetTurnDir(int currentHeading, int targetHeading); //
        bool updateCurrentTurnDir(bool targetTurnDir, bool currentTurnDir, int currentTurnSpeed);//
        int updateTargetTurnSpeed(int currentHeading, int targetHeading, bool targetTurnDir, bool currentTurnDir, int currentTurnSpeed, int potentiometerPos);//
        int updateCurrentTurnSpeed();

    public:
        bool currTurnDir = LEFT;
        int currTurnSpeed = 0;

        void onChange() override;
        void handle() override;
}