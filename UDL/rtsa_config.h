#ifndef RTSA_CONFIG_H
#define RTSA_CONFIG_H

#include <Arduino.h>

/**
 * @file rtsa_config.h
 * @brief Configuration constants and parameters for Racing The Sun Autonomously (RTSA) system
 * 
 * This file contains all system-wide constants, pin definitions, and parameters
 * organized for compatibility with ROS parameter system.
 */

namespace rtsa {

// ==============================================================================
// PIN DEFINITIONS
// ==============================================================================
namespace pins {
  const int THROTTLE_PIN = 2;    // Throttle input pin (INPUT_PULLUP)
  const int STEERING_PIN = 3;    // Steering input pin (currently unused)
  const int ESTOP_PIN = 4;       // Emergency stop input pin (INPUT_PULLUP)
  const int MOTOR1_PIN = 9;      // Sabertooth motor 1 output pin
  const int MOTOR2_PIN = 10;     // Sabertooth motor 2 output pin
  
  // Mode selection pins (2-bit mode selection)
  const int MODE_PIN_0 = 5;      // Mode selection bit 0
  const int MODE_PIN_1 = 6;      // Mode selection bit 1
  
  // Calibration and clutch control
  const int CALIBRATION_PIN = 7; // Calibration mode override pin
  const int CLUTCH_PIN = 8;      // Steering clutch control pin
  
  // Steering feedback
  const int STEERING_POT_PIN = A0; // Steering potentiometer ADC pin
}

// ==============================================================================
// TIMING PARAMETERS
// ==============================================================================
namespace timing {
  const int STARTUP_DELAY_MS = 10;        // Delay between main loop iterations
  const int STOPPING_DELAY_MS = 10;       // Delay for motor ramp down
  const int TIMEOUT_DURATION_MS = 3000;   // RC signal timeout duration
  const int SAFETY_CHECK_DELAY_MS = 1000; // Throttle safety check delay
  const int ERROR_DISPLAY_DELAY_MS = 5000; // Error message display interval
  const int CALIBRATION_DISPLAY_MS = 100; // Calibration update display interval
  const int MODE_DEBOUNCE_MS = 50;        // Mode pin debounce delay
}

// ==============================================================================
// THROTTLE SIGNAL RANGES (PWM microseconds)
// ==============================================================================
namespace throttle_ranges {
  const int NO_SIGNAL_CEIL = 1050;    // Below this = no signal detected
  const int NO_DRIVE_CEIL = 1275;     // Below this = no drive command
  const int LOW_DRIVE_CEIL = 1400;    // Low speed threshold
  const int MID_DRIVE_CEIL = 1700;    // Medium speed threshold  
  const int HIGH_DRIVE_CEIL = 1920;   // High speed threshold (with slack)
}

// ==============================================================================
// ESTOP SIGNAL RANGES (PWM microseconds)
// ==============================================================================
namespace estop_ranges {
  const int ESTOP_THRESHOLD = 1500;   // Above this = emergency stop activated
  const int ESTOP_DOWN = 1886;        // Typical value when estop is down
  const int ESTOP_UP = 1094;          // Typical value when estop is up
}

// ==============================================================================
// MOTOR DRIVE SPEEDS (Servo microseconds, 90 = stop for Sabertooth)
// ==============================================================================
namespace motor_speeds {
  const int STOP = 90;          // Motor stopped
  const int LOW_SPEED = 110;    // Low forward speed
  const int MID_SPEED = 130;    // Medium forward speed  
  const int HIGH_SPEED = 150;   // High forward speed
}

// ==============================================================================
// SERVO PARAMETERS
// ==============================================================================
namespace servo_params {
  const int MIN_PULSE_WIDTH = 1000;   // Minimum servo pulse width (microseconds)
  const int MAX_PULSE_WIDTH = 2000;   // Maximum servo pulse width (microseconds)
}

// ==============================================================================
// SYSTEM STATE ENUMS
// ==============================================================================
enum class ThrottleState {
  NO_SIGNAL,
  NO_DRIVE,
  LOW_DRIVE,
  MID_DRIVE,
  HIGH_DRIVE,
  INVALID
};

enum class SystemState {
  INITIALIZING,
  NORMAL_OPERATION,
  EMERGENCY_STOP,
  SIGNAL_TIMEOUT,
  LOCKED_ERROR
};

enum class SafetyState {
  SAFE,
  THROTTLE_HIGH_ON_STARTUP,
  RC_TIMEOUT,
  ESTOP_ACTIVATED,
  SIGNAL_LOST
};

} // namespace rtsa

#endif // RTSA_CONFIG_H