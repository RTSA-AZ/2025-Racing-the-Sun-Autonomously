#include "Handler.h"
#include "Arduino.h"
#include "HandlerConstants.h"

class AutonomousHandler : public Handler {

    private:
        static constexpr int MAX_CHARACTERS = 16;
        static constexpr char START_MARKER = '<';
        static constexpr char END_MARKER = '>';
        static constexpr float K_STEER = 1.0f;

        bool recvInProg = false;
        uint8_t index = 0;
        bool receiveOverflow = false;


        char receivedCharacters[MAX_CHARACTERS];
        int jetsonSteer = ZERO;

        /**
         * @brief Reads a serial steering command from the serial buffer sent from the Jetson using the format "<###>"
         * @returns Whether the full steering command was read (determined by ">" being read).
         */
        bool readSteeringFromSerial(int &steeringValue);
        
        /**
         * @brief Returns the raw pedal value read from the pedal pin.
         * @returns The raw pedal value read
         * @note Currently temporarily used to replace manually determining speed/using a constant speed for safety purposes.
         */
        int findPedalTemp();
        void sendSafeOutputs();
    public:
        explicit AutonomousHandler(HardwareManager& hardwareRef) : Handler(hardwareRef) {}

        void onChange() override;
        void handle() override;
        void reset() override;
        void init(long now) override;
    };