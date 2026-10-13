#pragma once
#include <Arduino.h>
#include "HandlerConstants.h"

static constexpr uint8_t POTENTIOMETER_PIN = A0;

static constexpr uint8_t STEERING_DIR_PIN = 8;
static constexpr uint8_t STEERING_PWM_PIN = 10;
static constexpr uint8_t CLUTCH_PIN = 12;
static constexpr uint8_t STEERING_INPUT_RAW_PIN = 2;

static constexpr unsigned long STEER_MOTOR_DELAY = 10;
static constexpr unsigned long STEER_SIGNAL_TIMEOUT_MS = 2000;

static constexpr int POT_RAW_LOW = 180; //full to right
static constexpr int POT_RAW_HIGH = 890; //full to left
static constexpr int POT_HOLD_THRESHOLD = 3;
static constexpr float POT_ALPHA = 0.3f; //filtering potentiometer

static constexpr int PWM_9_BIT_LOW = 0;
static constexpr int PWM_9_BIT_HIGH = 255;

static constexpr int PID_RAW_LOW = ZERO;
static constexpr int PID_RAW_HIGH = NORMALIZED_POS;
static constexpr int ERROR_THRES = 25;

//PID FIltering
static constexpr int PID_DEADBAND = 110;
static constexpr float PID_FILTER_ALPHA = 0.1f;
static constexpr float PID_FILTER_BETA = 0.9f;

//PID Constants
static constexpr float KP = 2.0f;
static constexpr float KI = 0.01f;
static constexpr float KD = 0.3f;

