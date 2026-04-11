#include "Handler.h"

class ManualHandler : public Handler {
    private:
        static constexpr int PEDAL_LOW_RANGE = 376,
                            PEDAL_MED_RANGE = 800,
                            PEDAL_HIGH_RANGE = 1024;

        //Driving Braking Topic
        int pedalVal = 0;
        int findPedalVal(); //Pedal val is an input from pins
        
        int updateTargetDrive(int pedalVal) override;
        int updateCurrentDrive(int currentDrive, int targetDrive) override;

        void updateMotors() override;
    public:
        void onChange() override;
        void handle() override;

        ManualHandler();
};