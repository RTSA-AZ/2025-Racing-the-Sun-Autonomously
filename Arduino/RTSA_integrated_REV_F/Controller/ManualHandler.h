#include "Handler.h"

class ManualHandler : public Handler
{
private:
    static constexpr int PEDAL_LOW_RANGE = 376,
                         PEDAL_MED_RANGE = 800,
                         PEDAL_HIGH_RANGE = 1024;

    // Driving Braking Topic
    int pedalVal = 0;
    int findPedalVal(); // Pedal val is an input from pins

    int updateTargetDrive(int pedalVal);
    int updateCurrentDrive(int currentDrive, int targetDrive);

    void updateMotors() override;

public:
    // Driving/Braking Topic
    int targetDrive = OFF_DRIVE;
    int currentDrive = OFF_DRIVE;

    void onChange() override;
    void handle() override;

    ManualHandler();
};