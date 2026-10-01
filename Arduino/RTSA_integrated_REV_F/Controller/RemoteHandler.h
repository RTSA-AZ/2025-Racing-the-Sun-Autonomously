#include "Handler.h"
#include "Arduino.h"

class RemoteHandler : public Handler {

private:
    // Throttle/Signal Constants   
    static constexpr int TIMEOUT_MS = 3000;

    //Signal Hold Constants - Keeping old Value
    static constexpr int RC_HOLD_THRES = 10;

    //E-Stop/Signal Checks
    unsigned long lastSignal = 0;
    bool signal = false;
    int emergencyStopSignal = SERVO_LOW;

    // Driving/Braking Topic
    // RC "throttle" control value
    unsigned long throttle = SERVO_OFF;
    unsigned long throttleFiltered = SERVO_AWAIT;

    // Steering Topic
    // RC "steering" control value 
    unsigned long steering = SERVO_OFF;
    unsigned long steeringFiltered = SERVO_AWAIT;

    // Shutdown/Emergency Stop Topic
    /** 
     * @brief Determines if the remote handler has signal from the RC controller by checking acceptable ranges.
     * @param throttle - The RC PWM throttle value from the receiver.
     * @param emergencyStopSignal - The RC PWM emergency value from the receiver.
     * @param steering - the RC PWM steering value from the receiver.
     * @returns Whether acceptable signals are currently being received via the receiver.
     */
    bool checkSignal(unsigned long throttle, unsigned emergencyStopSignal, unsigned long steering); 
    
    /**
     * @brief Finds the emergency stop signal from the RC controller by reading the PWM value from the receiver.
     * @returns The PWM value of the emergency stop signal.
     */
    int findEmergencyStopSignal();   

    /** 
     * @brief Sends safe outputs to the driving/steering motors and brake, including engaging the brake actuator
     * @note This is called when an emergency stop is detected, or when the handler is not receiving valid signals.
     */
    void sendSafeOutputs();

    // Driving/Braking Topic
    /** 
     * @brief Finds the raw PWM throttle signal from the RC controller by reading the PWM value from the receiver.
     * @returns The PWM value of the throttle signal.
     */
    unsigned long findThrottle(); 

    // Steering Topic
    /** 
     * @brief Finds the raw PWM steering signal from the RC controller by reading the PWM value from the receiver.
     * @returns The PWM value of the steering signal.
     */
    unsigned long findSteering();

    unsigned long filterSteering(int newSteering, int oldSteering);

public:
    explicit RemoteHandler(HardwareManager& hardwareRef) : Handler(hardwareRef) {}

    void onChange() override;
    void handle() override;
    void reset() override;
};
