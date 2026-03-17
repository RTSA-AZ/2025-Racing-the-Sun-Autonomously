#include "Handler.h"
#include "Arduino.h"

class RemoteHandler : public Handler {

    private:
        //throttle signal constants
        static constexpr int NO_SIGNAL = 1050,
                            NO_DRIVE = 1275,
                            LOW_DRIVE = 1400,
                            MED_DRIVE = 1700,
                            HIGH_DRIVE = 1920;

        static constexpr int TIMEOUT_MS = 3000;
        static constexpr bool LEFT = LOW,
                            RIGHT = HIGH;

        //shutdown/estop checks
        bool shutdown = false;
        bool emergencyStop = false;
        bool signal = false;

        //driving
        unsigned long throttle = 0;
        int desiredDrive;
        int currentDrive;

        //steering
        unsigned long steering = 0;
        bool targTurnDir =

    public:
        void onChange() override;
        void handle() override;
}