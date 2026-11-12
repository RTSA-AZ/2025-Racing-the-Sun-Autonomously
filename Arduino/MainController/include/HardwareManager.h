//Manages hardware for the rear (wheels motor) Arduino
#pragma once
#include <Arduino.h>
#include <Servo.h>
#include "HandlerConstants.h"
#include "SoftwareWire.h"

class HardwareManager {
private:
    static constexpr uint8_t STEER_I2C_ADDR = 0x12;
    static constexpr uint8_t LCD_I2C_ADDR = 0x27;

    static volatile uint8_t txSteerLow;
    static volatile uint8_t txSteerHigh;
    static volatile uint8_t txSteerSequence;

    Servo driveOutServo;
    Servo brakeOutServo;

    int lastLCDUpdateMS = 0;
    int lastLightUpdateMS = 0;

    static HardwareManager* instance;
    // RC "throttle" control value
    volatile unsigned long riseTimeThrottle = 0;
    volatile int throttlePulse = SERVO_OFF;

    // RC "steering" control value 
    volatile unsigned long riseTimeSteering = 0;
    volatile int steerPulse = SERVO_OFF;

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
     * @brief Attaches servos to their relevant pins (6, 7, 8).
     */
    void attachServos();

    static void steerI2CSR();
public:
    bool initialized = false;
    
    /**
     * @brief Initialization function for when setup() is called.
     * @note This should be called before any other functions in this class are called.
     * @note This will set the pin modes and servos for all I/O on the kart.
     */
    void init();

    /** 
     * @brief Sends a PWM signal to the driving motor controller via writeMicroseconds (Servo.h).
     * @param drivePwm The PWM signal to be sent to the motor controller. 
     * @note This should range from 1100-1900 for normal operation, and anything below 1100 to disengage the motor.
     */
    void sendDrive(unsigned long pwm);

    /** @brief Sends a PWM signal to the steering motor from the back motor controler via writeMicroseconds (Servo.h).
     * @param microseconds The PWM signal to be sent to the steering motor. 
     * @note This should range from 1100-1900 for normal operation, and anything below 1100 to disengage the motor.
     */
    void publishSteer(int microseconds);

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
     * @brief Sets actuator target from 0 (deactivated) to 300 (fully extended) based on input PWM.
     * @see https://www.pololu.com/docs/0J38/3.b for input setup docs (requires setup and plugging into jrk controller)
     */ 
    void setBrakeActuatorTarget(unsigned long pwm);

    /**
     * @brief Sets the color of the back-mounted 360 degree light attached to the RTSA2 vehicle.
     * @param color The LighColor enum to set the light color to (ORANGE, GREEN, OFF)
     */
    void setLightColor(LightColor color);

    template<size_t N>
    void blinkLightColors(const LightColor (&colors)[N], unsigned long now, unsigned long intervalMS = LIGHT_UPDATE_MS);

    /**
     * @brief Updates the LCD screen (16 chars x 2 lines) with the input lines' information.
     * @param line1 The string to write to the first line of the LCD screen.
     * @param line2 The string to write to the second line of the LCD screen.
     */
    // void updateLCD(const String& line1, const String& line2);
};