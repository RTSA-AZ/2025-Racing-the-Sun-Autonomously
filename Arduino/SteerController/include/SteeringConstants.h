#pragma once
#include <Arduino.h>
#include "HandlerConstants.h"

//Analog Pins
static constexpr uint8_t POTENTIOMETER_PIN = A0;

//Digital Pins
static constexpr uint8_t STEERING_INPUT_RAW_PIN = 2;
static constexpr uint8_t STEERING_DIR_PIN = 8;
static constexpr uint8_t STEERING_PWM_PIN = 10;
static constexpr uint8_t CLUTCH_PIN = 12;

//Encoder Addresses
static constexpr uint8_t MAG_ENC_HIGH_BYTE_ADDR = 0x03;
static constexpr uint8_t MAG_ENC_LOW_BYTE_ADDR = 0x04;
static constexpr uint8_t MAG_ENC_ADDR = 0x06;

//Encoder Constants
static constexpr unsigned long ENCODER_READ_MS = 5;
static constexpr uint8_t MAG_ENC_LB_SR = 2; // low byte shift left
static constexpr uint8_t MAG_ENC_HB_SL = 6; // high byte shift right
static constexpr uint8_t BITS_14 = 14;
static constexpr float WHEEL_DEADBAND_DEG = 2.0f;
static constexpr float WHEEL_LIMIT_DEG = 13.0f;
static constexpr float K_WHEEL_RATE = 20000.0f;

static constexpr unsigned long STEER_SIGNAL_TIMEOUT_MS = 200;

//Steering Position Potentiometer Range
static constexpr int POT_RAW_LOW = 137; //full to right
static constexpr int POT_RAW_HIGH = 824; //full to left
static constexpr float WHEEL_CENTER_DEG = 257.37;

//Steering Position Potentiometer Filtering
static constexpr int POT_HOLD_THRESHOLD = 5;
static constexpr float POT_ALPHA = 0.3f; 

//Steering Motor Range
static constexpr int PWM_9_BIT_LOW = 0;
static constexpr int PWM_9_BIT_HIGH = 255;

//PID FIltering
static constexpr int PID_DEADBAND = 110;
static constexpr float PID_FILTER_ALPHA = 0.1f;
static constexpr float PID_FILTER_BETA = 0.9f;

//PID Constants
static constexpr float KP = 10.0f;
static constexpr float KI = 0.1f;
static constexpr float KD = 0.5f;
static constexpr int PID_RAW_LOW = ZERO;
static constexpr int PID_RAW_HIGH = NORMALIZED_POS;
static constexpr int ERROR_THRES = 25;

