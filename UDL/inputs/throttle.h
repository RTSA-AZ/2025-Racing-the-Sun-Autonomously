#ifndef RTSA_THROTTLE_H
#define RTSA_THROTTLE_H

#include <Arduino.h>
#include "../rtsa_config.h"
#include "receiver.h"

/**
 * @file throttle.h
 * @brief Throttle signal processing and drive command generation
 * 
 * Handles throttle PWM signal interpretation, range mapping,
 * and drive command generation. Includes safety validation.
 */

namespace rtsa {
namespace throttle {

// ==============================================================================
// THROTTLE STATE FUNCTIONS
// ==============================================================================

/**
 * @brief Convert throttle PWM signal to throttle state enum
 * @param throttle_us Throttle PWM signal in microseconds
 * @return ThrottleState corresponding to the signal range
 */
inline ThrottleState getThrottleState(unsigned long throttle_us) {
  if (throttle_us < throttle_ranges::NO_SIGNAL_CEIL) {
    return ThrottleState::NO_SIGNAL;
  } else if (throttle_us < throttle_ranges::NO_DRIVE_CEIL) {
    return ThrottleState::NO_DRIVE;
  } else if (throttle_us < throttle_ranges::LOW_DRIVE_CEIL) {
    return ThrottleState::LOW_DRIVE;
  } else if (throttle_us < throttle_ranges::MID_DRIVE_CEIL) {
    return ThrottleState::MID_DRIVE;
  } else if (throttle_us < throttle_ranges::HIGH_DRIVE_CEIL) {
    return ThrottleState::HIGH_DRIVE;
  } else {
    return ThrottleState::INVALID;
  }
}

/**
 * @brief Convert throttle state to motor drive command
 * @param state ThrottleState enum value
 * @return Motor drive speed (servo microseconds)
 */
inline int getDesiredDriveSpeed(ThrottleState state) {
  switch (state) {
    case ThrottleState::NO_SIGNAL:
    case ThrottleState::NO_DRIVE:
      return motor_speeds::STOP;
    case ThrottleState::LOW_DRIVE:
      return motor_speeds::LOW_SPEED;
    case ThrottleState::MID_DRIVE:
      return motor_speeds::MID_SPEED;
    case ThrottleState::HIGH_DRIVE:
      return motor_speeds::HIGH_SPEED;
    case ThrottleState::INVALID:
    default:
      return motor_speeds::STOP;
  }
}

/**
 * @brief Check if throttle signal is safe (not too high on startup)
 * @param throttle_us Current throttle PWM signal
 * @return true if throttle is in safe range
 */
inline bool isThrottleSafe(unsigned long throttle_us) {
  return (throttle_us <= throttle_ranges::NO_DRIVE_CEIL);
}

// ==============================================================================
// THROTTLE PROCESSOR CLASS
// ==============================================================================

/**
 * @brief Throttle signal processor with safety validation
 * 
 * Processes throttle signals and generates drive commands while
 * maintaining safety checks and state tracking.
 */
class ThrottleProcessor {
private:
  receiver::SignalMonitor signal_monitor_;
  int current_drive_speed_;
  int desired_drive_speed_;
  bool throttle_safety_passed_;

public:
  ThrottleProcessor() : 
    current_drive_speed_(motor_speeds::STOP),
    desired_drive_speed_(motor_speeds::STOP),
    throttle_safety_passed_(false) {}

  /**
   * @brief Initialize throttle processor and perform safety check
   * @return true if initialization successful and safe to proceed
   */
  bool initialize() {
    return performStartupSafetyCheck();
  }

  /**
   * @brief Update throttle processor with current RC signals
   * @param throttle_us Current throttle PWM signal
   * @param no_signal_condition Current no signal state from signal monitor
   */
  void update(unsigned long throttle_us, bool no_signal_condition) {
    signal_monitor_.update(throttle_us);
    
    if (!throttle_safety_passed_) {
      return; // Don't process throttle until safety check passes
    }

    if (no_signal_condition) {
      // During no signal, maintain current speed until timeout
      desired_drive_speed_ = current_drive_speed_;
    } else {
      ThrottleState state = getThrottleState(throttle_us);
      desired_drive_speed_ = getDesiredDriveSpeed(state);
    }
  }

  /**
   * @brief Get current desired drive speed
   * @return Drive speed in servo microseconds
   */
  int getDesiredSpeed() const {
    return desired_drive_speed_;
  }

  /**
   * @brief Get current actual drive speed
   * @return Current drive speed in servo microseconds
   */
  int getCurrentSpeed() const {
    return current_drive_speed_;
  }

  /**
   * @brief Set current drive speed (called by motor controller)
   * @param speed Current drive speed in servo microseconds
   */
  void setCurrentSpeed(int speed) {
    current_drive_speed_ = speed;
  }

  /**
   * @brief Check if signal monitor has detected timeout
   * @return true if signal timeout detected
   */
  bool hasSignalTimeout() const {
    return signal_monitor_.hasTimeout();
  }

  /**
   * @brief Check if throttle safety check has passed
   * @return true if safe to process throttle commands
   */
  bool isSafetyCheckPassed() const {
    return throttle_safety_passed_;
  }

private:
  /**
   * @brief Perform startup safety check to ensure throttle is not high
   * @return true if throttle is safe on startup
   */
  bool performStartupSafetyCheck() {
    unsigned long throttle = receiver::readThrottleSignal();
    
    while (!isThrottleSafe(throttle)) {
      // Print warning and wait for safe throttle position
      Serial.println("WARNING: THROTTLE HIGH ON STARTUP");
      Serial.println(throttle);
      delay(timing::SAFETY_CHECK_DELAY_MS);
      throttle = receiver::readThrottleSignal();
    }
    
    throttle_safety_passed_ = true;
    return true;
  }
};

} // namespace throttle
} // namespace rtsa

#endif // RTSA_THROTTLE_H