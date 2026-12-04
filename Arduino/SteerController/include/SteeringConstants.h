#pragma once
#include <Arduino.h>
#include "HandlerConstants.h"

//Digital Pins
static constexpr uint8_t STEERING_DIR_PIN = 8;
static constexpr uint8_t STEERING_PWM_PIN = 10;
static constexpr uint8_t CLUTCH_PIN = 12;
static constexpr uint8_t STEER_I2C_ADDR = 0x12;

//Encoder Addresses
static constexpr uint8_t MAG_ENC_HB_ADDR = 0x03;
static constexpr uint8_t MAG_ENC_LB_ADDR = 0x04;
static constexpr uint8_t MAG_ENC_ADDR = 0x06;

//Encoder Constants
static constexpr unsigned long ENCODER_READ_MS = 7;
static constexpr uint8_t MAG_ENC_LB_SR = 2; // low byte shift left
static constexpr uint8_t MAG_ENC_HB_SL = 6; // high byte shift right
static constexpr uint8_t BITS_14 = 14;
static constexpr float WHEEL_DEADBAND_DEG_LOW = 0.8f;
static constexpr float WHEEL_DEADBAND_DEG_HIGH = 4.6f;
static constexpr float K_WHEEL_RATE = 1000.0f;
static constexpr float K_WHEEL_RATE_CENTER = 0.7f;
static constexpr float K_WHEEL_RATE_EDGE = 1.0f - K_WHEEL_RATE_CENTER;

static constexpr unsigned long STEER_SIGNAL_TIMEOUT_MS = 200;

//Steering Position Potentiometer Range
static constexpr int WHEEL_POS_RAW_LOW = 1900; //full to right
static constexpr int WHEEL_POS_RAW_HIGH = 14850; //full to left
static constexpr int WHEEL_POS_MID = (WHEEL_POS_RAW_LOW + WHEEL_POS_RAW_HIGH) / 2;
static constexpr float PWR_STEER_CENTER_DEG = 257.37;

//Steering Position Potentiometer Filtering
static constexpr int POT_HOLD_THRESHOLD = 5;
static constexpr float POT_ALPHA = 0.3f; 

//Steering Motor Range
static constexpr int PWM_8_BIT_LOW = 0;
static constexpr int PWM_8_BIT_HIGH = 255;

//PID FIltering
static constexpr int MOTOR_DISENGAGE_THRES = 100;
static constexpr int MOTOR_ENGAGE_THRES = 140;
static constexpr float PID_FILTER_ALPHA = 0.3f;
static constexpr float PID_FILTER_BETA = 1.0f - PID_FILTER_ALPHA;

//PID Constants
static constexpr float KP = 5.0f;
static constexpr float KI = 0.0f;
static constexpr float KD = 0.05f;
static constexpr int PID_RAW_LOW = ZERO;
static constexpr int PID_RAW_HIGH = NORMALIZED_POS;
static constexpr int ERROR_THRES = 0;

