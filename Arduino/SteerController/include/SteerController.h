#pragma once
#include "stdint.h"
#include "SoftwareWire.h"
#include "Arduino.h"
#include "SteeringConstants.h"
#include "HandlerConstants.h"
#include "Wire.h"

enum class SteerType {
    POWER,
    REMOTE
};

template<size_t N>
struct I2CPacket {
    bool valid = false;
    uint8_t data[N] = {};
};

typedef I2CPacket<2> MT6701Packet;
typedef I2CPacket<3> I2CSteerPacket;

class SteerController {
private:   
    unsigned long lastTime = 0;

    SoftwareWire softwareWire = SoftwareWire(4, 5);  
    SteerType controllerType = SteerType::POWER;

    float powerSteerTarget = 0.0f;

    float lastError = 0.0;
    float integral = 0.0;
    float pidFiltered = 0.0;

    unsigned long lastValidSignalTime = 0;

    /**
     * @brief Returns the normalized target for power steering via finding the wheel rate * dt and adding it to the current steer target.
     * @param currentSteerTarget The current target for power steering. This should always be the member variable powerSteeringTarget
     * @param dt The time that has passed since the last loop read. Multiplied by the wheel rate to determine the next wheel target value.
     * @returns The normalized powerSteerTarget (-1000 - 1000) with the dt * steerRate value added to it.
     */
    float powerSteer(float currentSteerTarget, float dt);

    int frontWheelPosition();

    I2CSteerPacket getSteerPacket();
    int getSteerRaw(uint8_t highByte, uint8_t lowByte);

    /**
     * @brief Returns the normalized target for RC steering by mapping the raw steering value to -1000 - 1000
     * @returns The normalized, clamped target value for RC steering (1100 - 1900 to -1000 - 1000)
     */ 
    float RCSteerTarget(int steerRaw);

    template<size_t N, typename Bus>
    I2CPacket<N> readI2CBus(Bus& bus, uint8_t addr, int regAddr);

    /**
     * @brief Determines if the steering controller has signal from the RC controller by checking an acceptable range.
     * @param steerRaw The raw RC PWM signal from the back motor Arduino.
     * @returns Whether an acceptable signal is curently being received via the back motor Arduino.
     */
    bool checkSignal(int steerRaw); 

    int rawMT6701Value(uint8_t highByte, uint8_t lowByte);

    /**
     * @brief Returns a 360 degree angle representation of an angle from the high and low bytes read from a MT6701 magnetic encoder.
     * @param highByte The high byte read from the magnetic encoder register.
     * @param lowByte The low byte read from the magnetic encoder register.
     * @returns The 360-degree representation of the bytes' angle.
     * @note Multiplies the shifted 14-bit representation by 360.0 (degrees) / 16384.0 (2^14, or int representation of max # bits)
     */
    float MT6701ByteToAngle(uint8_t highByteAddr, uint8_t lowByteAddr);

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
    float calculatePID(float target, float actual, float dt, float Kp, float Ki, float Kd);

    bool pastSteerLimit(int frontWheelPosRaw, float pidValue);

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
