#include "Handler.h"

class ManualHandler : public Handler
{
private:
    static constexpr int PEDAL_LOW_RANGE = 170,
                        PEDAL_HIGH_RANGE = 640;

    // Driving Braking Topic
    int pedal = 0;

    /** 
     * @brief Finds the pedal value from its pin, then normalizes it.
     * @returns The normalized pedal value.
     */
    int findPedalFiltered(); 

    /** @brief Normalizes the pedal value by clamping the value after it has been mapped from 0-1000
      * @param pedalRaw - The raw pedal value (ranging from 170-640).
      * @returns A normalized pedal value between 0-1000.
      */
    int normalizePedal(int pedalRaw);

public:
    explicit ManualHandler(HardwareManager& hardwareRef) : Handler(hardwareRef) {}

    void onChange() override;
    void handle() override;
    void reset() override;
    void init() override;
    
};