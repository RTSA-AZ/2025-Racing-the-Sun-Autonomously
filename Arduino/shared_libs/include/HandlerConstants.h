#pragma once
#include <Arduino.h>
//Definitions for Pins used on Arduino for back motor control
//E.g. the actual "pin" read on the Arduino (inputs/outputs)
//Manual
static constexpr uint8_t PEDAL_PIN = A0;
//RC
static constexpr uint8_t THROTTLE_CMD_PIN = 2;
static constexpr uint8_t STEERING_CMD_PIN = 3;
static constexpr uint8_t ACTUATOR_CMD_PIN = 4;
static constexpr uint8_t MODE_CMD_PIN = 5;
//Misc
static constexpr uint8_t YELLOW_LIGHT_PIN = 10;
static constexpr uint8_t GREEN_LIGHT_PIN = 11;
static constexpr uint8_t HORN_PIN = 53;

//Output Pins for senduing PWM signal to Steering, Driving Motors and Brake Actuator
static constexpr uint8_t MANUAL_ESTOP_PIN = 6;
static constexpr uint8_t DRIVE_OUT_PIN = 7;
static constexpr uint8_t BRAKE_OUT_PIN = 9;
//PWM Values used when reading/writing to Servos
//Primary form of communication between most I/O on the
//back motor controller
static constexpr unsigned long RC_PULSE_TIMEOUT_US = 25000;
static constexpr int PEDAL_LOW_RANGE = 170;
static constexpr int PEDAL_HIGH_RANGE = 640;
static constexpr int AUTONOMOUS_STEERING_LOW = -400;
static constexpr int AUTONOMOUS_STEERING_HIGH = 400;
static constexpr int AUTONOMOUS_STEERING_OFF = 9000; //Raw steering value sent from Jetson to indicate that an object is detected and the vehicle should stop.
static constexpr int SERVO_OFF = 800;
static constexpr int SERVO_BOUND_THRES = 100;
static constexpr int SERVO_LOW = 1100;
static constexpr int SERVO_AWAIT = 1500;
static constexpr int SERVO_HIGH = 1900;
//Brake actuator (maybe removed later)
//Brake Actuator Constants
static constexpr uint16_t DISENGAGE_BRAKE = SERVO_LOW;
static constexpr uint16_t ENGAGE_BRAKE = SERVO_HIGH;
// Raw steering value sent from Jetson to indicate that an object is detected and the vehicle should stop.
//static constexpr int AUTONOMOUS_STEERING_OFF = 9000; 


static constexpr int RC_CENTER_THRESHOLD = 15;
static constexpr int RC_HOLD_THRES = 10;
static constexpr int RC_STEER_CENTER = 1472; //modify based on steering calibration 
//Normalized values (-1000, 1000) for different device write amounts
static constexpr int NORMALIZED_NEG = -1000;
static constexpr int ZERO = 0;
static constexpr int NORMALIZED_POS = 1000;

static constexpr int RAMP_DELAY = 20;

static constexpr int LCD_UPDATE_MS = 200;
static constexpr int LIGHT_UPDATE_MS = 1000;

enum LightColor {
    GREEN,
    YELLOW,
    OFF
};

enum ControlMode {
  MODE_MANUAL,
  MODE_REMOTE,
  MODE_AUTONOMOUS
};

static constexpr LightColor ESTOP_BLINK_COLORS[2] = {LightColor::GREEN, LightColor::YELLOW};