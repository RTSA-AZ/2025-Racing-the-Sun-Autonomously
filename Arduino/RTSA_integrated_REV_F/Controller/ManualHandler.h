#include "Handler.h"

class ManualHandler : public Handler
{
private:
    static constexpr int PEDAL_LOW_RANGE = 170,
                        PEDAL_HIGH_RANGE = 640;

    // Driving Braking Topic
    int pedal = 0;
    int findPedalFiltered(); 
    int normalizePedal(int pedalRaw);

public:
    explicit ManualHandler(HardwareManager& hardwareRef) : Handler(hardwareRef) {}

    void onChange() override;
    void handle() override;
    void reset() override;
    void init() override;
    
};