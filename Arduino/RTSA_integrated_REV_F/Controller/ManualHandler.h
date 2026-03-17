#include "Handler.h"

class ManualHandler : public Handler {
    private:
        static constexpr int OFF_DRIVE = 0,
                            MED_DRIVE = 100,
                            HIGH_DRIVE = 120;
        static constexpr int PEDAL_LOW_RANGE = 376,
                            PEDAL_MED_RANGE = 800,
                            PEDAL_HIGH_RANGE = 1024;
        static constexpr int DRIVE_STEP_SIZE = 5,
                            RAMP_DELAY = 20;

        static constexpr int POTENTIOMETER_CENTER = 480,
                            POTENTIOMETER_STEP_SIZE = 10;


        //driving
        int pedalVal;
        int desiredDrive;
        int currentDrive;

        //steering
        int potentiometerPos;
        int currentHeading; //Step different of current potentiometer pos

        //Drive Topics
        int findPedalVal();
        int updateDesiredDrive(int pedalVal); //Pedal val is an input from pins
        void updateCurrentDrive(int desiredDrive);
        //Heading Topics
        int findPotentiometerPos(); //"Find" keyword for reading from analog
        void updateCurrentHeading(int potentiometerPos);

    public:
        void onChange() override;
        void handle() override;

        ManualHandler();
};