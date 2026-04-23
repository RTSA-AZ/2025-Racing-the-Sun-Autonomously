#include <stdint.h>
#include "Arduino.h"

class SteerController {
private:
    //Pins
    static constexpr uint8_t POTENTIOMETER_PIN = A0;

    static constexpr uint8_t STEERING_DIR_PIN = 8,
                            STEERING_PWM_PIN = 10,
                            CLUTCH_PIN = 12,
                            STEERING_INPUT_RAW_PIN = 2; //Modify based on where PWM is being read from

    static constexpr unsigned long DELAY = 10,
                                SIGNAL_TIMEOUT_MS = 2000;

    //Signal Ranges
    static constexpr int RC_RAW_LOW = 1090,
                        RC_RAW_HIGH = 1900,
                        POT_RAW_LOW = 160, //full to right
                        POT_RAW_HIGH = 870, //full to left
                        PID_RAW_LOW = 0,
                        PID_RAW_HIGH = 1000,
                        SERVO_OFF = 1500;

    //Normalized/Converted Value Ranges
    static constexpr int NORMALIZED_NEG = -1000.0f,
                        NORMALIZED_POS = 1000.0f,
                        PWM_9_BIT_LOW = 0,
                        PWM_9_BIT_HIGH = 255;               

    //PID
    static constexpr int ERROR_THRES = 25,
                        POT_HOLD_THRESHOLD = 2,
                        PID_DEADBAND = 110;
    static constexpr float KP = 2,
                            KI = 0.01,
                            KD = 0.3,
                            POT_ALPHA = 0.3,
                            PID_FILTER_ALPHA = 0.1f,
                            PID_FILTER_BETA = 0.9f;
    
    bool signal = false;
    unsigned long lastTime = 0;
    unsigned long lastValidSignalTime = 0;
    bool lastClutchState = false;

    int potRaw = 0;
    float potFiltered = 0.0;
    int potStable = 0;
    float potNormalized = 0.0;

    float lastError = 0.0;
    float integral = 0.0;

    int findPotRaw();
    int findSteerRaw();
    int filterPot(int newPot, float filteredPot);
    float filterPid(float newPid, float oldPid);

    void reset();
    void handleNoSignal();
    void updateClutchState(bool state);
    bool checkSignal(int steerRaw); //can maybe change this based on input
    float calculatePID(float target, float actual, float dt);
    void updateMotor(float pidTarget);

public:
    int steerRaw = -1;
    float steerNormalized = 0.0;
    float pidFiltered = 0.0;

    void init();
    void onLoop();
};