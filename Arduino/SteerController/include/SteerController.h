#include <stdint.h>
#include "Arduino.h"
#include "SteeringConstants.h"
#include "HandlerConstants.h"

enum class SteerType {
    POWER,
    REMOTE
};

class SteerController {
private:   
    unsigned long lastTime = 0;

    SoftwareWire pwrSteerEncoder = SoftwareWire(SDA, SCL); //A4, A5. may need to be changed to D4/D5
    SteerType controllerType = SteerType::POWER;

    float powerSteerTarget = 0.0f;

    int potRecentReadings[3] = {0, 0, 0};
    int potStable = 0;

    float lastError = 0.0;
    float integral = 0.0;
    float pidFiltered = 0.0;

    volatile unsigned long riseTimeSteer = 0;
    volatile int steerPulseWidth = 0;

    unsigned long lastValidSignalTime = 0;

    static SteerController* instance;
    
    /**
     * @brief Interrupt Service Routine for reading HIGH steering signal received from STEERING_INPUT_RAW_PIN into steerPulseWidth.
     */
    static void steerISR();

    /**
     * @brief Returns the raw analog potentiometer reading from the potentiometer pin.
     * @returns The raw analog potentiometer reading (0-1024).
     */
    int findPotRaw();

    /**
     * @brief Returns the value of the volatile steerPulseWidth int after calling noInterrupts()
     * @returns The raw value of the volatile steerPulseWidth PWM value (1100-1900 as normal range)
     */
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

    /**
     * @brief Returns the normalized target for power steering via finding the wheel rate * dt and adding it to the current steer target.
     * @param currentSteerTarget The current target for power steering. This should always be the member variable powerSteeringTarget
     * @param dt The time that has passed since the last loop read. Multiplied by the wheel rate to determine the next wheel target value.
     * @returns The normalized powerSteerTarget (-1000 - 1000) with the dt * steerRate value added to it.
     */
    float powerSteer(float currentSteerTarget, float dt);

    /**
     * @brief Returns the normalized target for RC steering by mapping the raw steering value to -1000 - 1000
     * @returns The normalized, clamped target value for RC steering (1100 - 1900 to -1000 - 1000)
     */ 
    float RCSteerTarget(int steerRaw);

    /**
     * @brief Determines if the steering controller has signal from the RC controller by checking an acceptable range.
     * @param steerRaw The raw RC PWM signal from the back motor Arduino.
     * @returns Whether an acceptable signal is curently being received via the back motor Arduino.
     */
    bool checkSignal(int steerRaw); 

    /**
     * @brief Returns the value stored within a register's buffer of a given SoftwareWire object.
     * @param wire The SoftwareWire object reference to read from
     * @param wireAddr The address of the wire to read registers of
     * @param registerAddr The address of the register to read the buffer's value from
     * @returns The integer value that is stored within the register's buffer, or -1 if it could not be read/no value was present.
     */
    int readRegister(SoftwareWire& wire, uint8_t wireAddr, uint8_t registerAddr);

    /**
     * @brief Returns a 360 degree angle representation of an angle from the high and low bytes read from a MT6701 magnetic encoder.
     * @param highByte The high byte read from the magnetic encoder register.
     * @param lowByte The low byte read from the magnetic encoder register.
     * @returns The 360-degree representation of the bytes' angle.
     * @note Multiplies the shifted 14-bit representation by 360.0 (degrees) / 16384.0 (2^14, or int representation of max # bits)
     */
    float encoderByteToAngle(uint8_t highByteAddr, uint8_t lowByteAddr);

    /**
     * @brief Returns the normalized rate at which the steering wheel should turn based a relative angle measured from a magnetic encoder.
     * @param relativeAngle The angle (-180 <= 180) relative to the steering wheel's center.
     * @returns The normalized rate at which to change the steering wheel's position (-1.0 - 1.0 based on relative angle)
     * @note The relative angle should be wrapped if it is not within (-180, 180).
     * @note Quadratic steering is used. The constant K_WHEEL_RATE is used to modify the return value's magnitude. 
     */
    float calcSteerRate(float relativeAngle);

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
     * @brief Disables the steering motor by sending a LOW PWM signal to the motor.
     */
    void disableSteeringMotor();
    
    void reset();
public:
    void init();
    void onLoop();
};