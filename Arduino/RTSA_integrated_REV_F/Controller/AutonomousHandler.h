#include "Handler.h"
#include "Arduino.h"
#include "ControllerConstants.h"

class AutonomousHandler : public Handler {

    private:
        static constexpr int MAX_CHARACTERS = 16;
        static constexpr char START_MARKER = '<';
        static constexpr char END_MARKER = '>';

        bool isNewData = false;
        char receivedCharacters[MAX_CHARACTERS];
        int steering = SERVO_OFF;

        int readSteeringFromSerial();
        void sendSafeOutputs();
    public:
        explicit AutonomousHandler(HardwareManager& hardwareRef) : Handler(hardwareRef) {}

        void onChange() override;
        void handle() override;
        void reset() override;
        void init() override;
    }