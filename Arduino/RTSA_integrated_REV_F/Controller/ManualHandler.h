#include "Handler.h"

class ManualHandler : public Handler {
    private:
        static constexpr int PEDAL_LOW_RANGE = 376,
                            PEDAL_MED_RANGE = 800,
                            PEDAL_HIGH_RANGE = 1024;
        static constexpr int DRIVE_STEP_SIZE = 5,
                            RAMP_DELAY = 20;

        //Driving Vars
        int pedalVal;
        int desiredDrive;
        int currentDrive;

        //Drive Topics
        int findPedalVal();
        int updateDesiredDrive(int pedalVal); //Pedal val is an input from pins
        void updateCurrentDrive(int desiredDrive);

    public:
        void onChange() override;
        void handle() override;

        ManualHandler();
};