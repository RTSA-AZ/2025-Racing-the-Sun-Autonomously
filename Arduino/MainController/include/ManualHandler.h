#include "Handler.h"

class ManualHandler : public Handler
{
private:
    static constexpr int PEDAL_LOW_RANGE = 170,
                        PEDAL_HIGH_RANGE = 640;

    int pedal = 0;

    /** 
     * @brief Finds the pedal value from its pin.
     * @returns The pedal value.
     */
    int findPedal(); 

public:
    explicit ManualHandler(HardwareManager& hardwareRef) : Handler(hardwareRef) {}

    void onChange() override;
    void handle() override;
    void reset() override;
};