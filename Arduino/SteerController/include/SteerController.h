#include <stdint.h>
#include "Arduino.h"
#include "SteeringConstants.h"
#include "HandlerConstants.h"

class SteerController {
private:   
    unsigned long lastTime = 0;
    bool lastClutchState = false;
    
    int potRecentReadings[3] = {0, 0, 0};
    int potStable = 0;
    float potNormalized = 0.0;

    float lastError = 0.0;
    float integral = 0.0;
    float pidFiltered = 0.0;

    volatile unsigned long riseTimeSteer = 0;
    volatile int steerPulseWidth = 0;
    int steerRaw = -1;
    float steerNormalized = 0.0;
    unsigned long lastValidSignalTime = 0;

    static SteerController* instance;
    
    static void steerISR();
    int findPotRaw();
    int getSteerRaw();
    /** 
     * @brief Filters potentiometer using weighted (Alpha/Beta) old and new values.
     * @param newPot The new raw potentiometer value being read.
     * @param filteredPot The old filtered potentiometer value considered stable.
     * @returns The last stable potentiometer value, or the filtered value if it was above the readin threshold.
     */
    int filterPot(int newPot, int oldPot);

    /** 
     * @brief Filters PID using weighted (Alpha/Beta) old and new values.
     * @param newPid The new calculated value of PID.
     * @param oldPid The previous accepted value of PID.
     * @returns The filtered PID value.
     */
    float filterPid(float newPid, float oldPid);
    void reset();
    
    /** 
     * @brief Resets PID built values and turns off the clutch/steering motor.
     */
    void handleNoSignal();

    /** @brief Blocking, stately clutch updates to prevent attempting to set the clutch to on if already on.
     * @param state The state to attempt to set the clutch to (LOW/HIGH).
     * @note Attempted fix to an issue where the clutch would repeatedly turn on/off despite only sending a HIGH signal repeatedly.
     */
    void updateClutchState(bool state);

    /**
     * @brief Determines if the steering controller has signal from the RC controller by checking an acceptable range.
     * @param steerRaw The raw RC PWM signal from the back motor Arduino.
     * @returns Whether an acceptable signal is curently being received via the back motor Arduino.
     */
    bool checkSignal(int steerRaw); 

    /** 
     * @brief Calculates PID (Proportion-Integral-Derivative) for more accurate steering tuning.
     * @param target The target/"wanted" normalized value the potentiometer should be at.
     * @param actual The current normalized value of the potentiometer.
     * @param dt The last time that PID was calculated (used in derivative calculation).
     */
    float calculatePID(float target, float actual, float dt);

    /** 
     * @brief Updates the motor based on the next PID target, unless it falls within the deadband region.
     * @param pidTarget - The target potentiometer to move the wheel to.
     * @note If the target is less than the deadband, the motor is disengaged (to prevent small motor movements that may disconnect wires due to vibrations).
     */
    void updateMotorToPIDTarget(float pidTarget);

    /**
     * @brief Disables the steering motor by disengaging the clutch and sending a LOW PWM signal to the motor.
     */
    void disableSteeringMotor(bool clutch = true);

public:
    void init();
    void onLoop();
};