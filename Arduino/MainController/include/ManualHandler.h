#include "Handler.h"

class ManualHandler : public Handler
{
private:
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