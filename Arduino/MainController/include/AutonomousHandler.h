#include "Handler.h"
#include "Arduino.h"
#include "HandlerConstants.h"

class AutonomousHandler : public Handler {

    private:
        static constexpr int MAX_CHARACTERS = 16;
        static constexpr char START_MARKER = '<';
        static constexpr char END_MARKER = '>';
        static constexpr float STEER_CORRECTION = 2.5f;

        bool recvInProg = false;
        uint8_t index = 0;

        float Ksteer = 1.0f;

        char receivedCharacters[MAX_CHARACTERS];
        int steering = SERVO_OFF;

        bool readSteeringFromSerial(int &steeringValue);
        int findPedalTemp();
        void sendSafeOutputs();
    public:
        explicit AutonomousHandler(HardwareManager& hardwareRef) : Handler(hardwareRef) {}

        void onChange() override;
        void handle() override;
        void reset() override;
        void init(long now) override;
    };