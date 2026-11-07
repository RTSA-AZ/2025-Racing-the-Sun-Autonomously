#include "Handler.h"
#include "Arduino.h"
#include "HandlerConstants.h"

class RemoteHandler : public Handler {

private:
    // Throttle/Signal Constants   
    static constexpr int TIMEOUT_MS = 3000;

    //Signal Hold Constants - Keeping old Value
    static constexpr int RC_HOLD_THRES = 10;

    static RemoteHandler* instance;

    //E-Stop/Signal Checks
    unsigned long lastSignal = 0;
    bool signal = false;

    // Driving/Braking Topic
    // RC "throttle" control value
    volatile int riseTimeThrottle = 0;
    volatile int throttlePulse = SERVO_OFF;
    int throttle = SERVO_OFF;
    int throttleFiltered = SERVO_AWAIT;

    // Steering Topic
    // RC "steering" control value 
    volatile int riseTimeSteering = 0;
    volatile int steerPulse = SERVO_OFF;
    int steering = SERVO_OFF;
    int steeringFiltered = SERVO_AWAIT;

    /** 
     * @brief Determines if the remote handler has signal from the RC controller by checking acceptable ranges.
     * @param throttle - The RC PWM throttle value from the receiver.
     * @param steering - the RC PWM steering value from the receiver.
     * @returns Whether acceptable signals are currently being received via the receiver.
     */
    bool checkSignal(int throttle, int steering);  

    /** 
     * @brief Sends safe outputs to the driving/steering motors and brake, including engaging the brake actuator
     * @note This is called when an emergency stop is detected, or when the handler is not receiving valid signals.
     */
    void sendSafeOutputs();

    /**
      * @brief Interrupt Service Routine callback for reading the steering PWM signal from the RC controller.
      * @note This is called when the steering PWM pin changes state (HIGH/LOW) and calculates the pulse width of the signal.
      */
    static void steerISR();

    /**
      * @brief Interrupt Service Routine callback for reading the steering PWM signal from the RC controller.
      * @note This is called when the steering PWM pin changes state (HIGH/LOW) and calculates the pulse width of the signal.
      */
    static void throttleISR();

    /** 
     * @brief Gets the current steering value.
     * @returns The current steering value.
     */
    int getSteering();

    /** 
     * @brief Gets the current throttle value.
     * @returns The current throttle value.
     */
    int getThrottle();

    /**
     * @brief Converts a PWM (1100-1900) steering value into its quadratic value.
     * @returns The quadratic value, using 1500 as the "center"
     */
    int convertToQuadratic(int steerValue);

    /** 
     * @brief Filters the steering value using a deadband to smooth out noise.
     * @param newSteering The new steering value.
     * @param oldSteering The previous steering value.
     * @returns The filtered steering value.
     */
    int filterSteering(int newSteering, int oldSteering);

public:
    explicit RemoteHandler(HardwareManager& hardwareRef) : Handler(hardwareRef) {}

    void init(long now) override;
    void activateEStop() override;
    void onChange() override;
    void handle() override;
    void reset() override;
};
