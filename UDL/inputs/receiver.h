#ifndef RTSA_RECEIVER_H
#define RTSA_RECEIVER_H

#include <Arduino.h>
#include "../rtsa_config.h"

/**
 * @file receiver.h
 * @brief RC Receiver signal processing and validation
 * 
 * Handles reading PWM signals from RC receiver, signal validation,
 * and timeout detection. Compatible with ROS message patterns.
 */

namespace rtsa {
namespace receiver {

// ==============================================================================
// SIGNAL READING FUNCTIONS
// ==============================================================================

/**
 * @brief Read throttle PWM signal from RC receiver
 * @return PWM pulse width in microseconds (0 if no signal)
 */
inline unsigned long readThrottleSignal() {
  return pulseIn(pins::THROTTLE_PIN, HIGH);
}

/**
 * @brief Read steering PWM signal from RC receiver
 * @return PWM pulse width in microseconds (0 if no signal)
 */
inline unsigned long readSteeringSignal() {
  return pulseIn(pins::STEERING_PIN, HIGH);
}

/**
 * @brief Read emergency stop PWM signal from RC receiver
 * @return PWM pulse width in microseconds (0 if no signal)
 */
inline unsigned long readEstopSignal() {
  return pulseIn(pins::ESTOP_PIN, HIGH);
}

// ==============================================================================
// SIGNAL VALIDATION FUNCTIONS  
// ==============================================================================

/**
 * @brief Check if a PWM signal indicates valid communication
 * @param signal_us PWM signal in microseconds
 * @return true if signal appears valid, false otherwise
 */
inline bool isSignalValid(unsigned long signal_us) {
  return (signal_us >= throttle_ranges::NO_SIGNAL_CEIL && signal_us <= throttle_ranges::HIGH_DRIVE_CEIL);
}

/**
 * @brief Check if throttle signal indicates no signal condition
 * @param throttle_us Throttle PWM signal in microseconds
 * @return true if no signal detected
 */
inline bool isNoSignal(unsigned long throttle_us) {
  return (throttle_us < throttle_ranges::NO_SIGNAL_CEIL);
}

/**
 * @brief Check if RC receiver appears to be disconnected
 * @param throttle_us Throttle PWM signal
 * @param estop_us Emergency stop PWM signal
 * @return true if receiver appears disconnected
 */
inline bool isReceiverDisconnected(unsigned long throttle_us, unsigned long estop_us) {
  return (throttle_us == 0 && estop_us == 0);
}

// ==============================================================================
// SIGNAL MONITORING CLASS
// ==============================================================================

/**
 * @brief RC receiver signal monitor with timeout detection
 * 
 * Tracks signal health and detects communication timeouts
 * following ROS-like node patterns.
 */
class SignalMonitor {
private:
  unsigned long last_valid_signal_time_;
  bool signal_timeout_;
  bool no_signal_detected_;

public:
  SignalMonitor() : last_valid_signal_time_(0), signal_timeout_(false), no_signal_detected_(false) {}

  /**
   * @brief Update signal monitor with current throttle reading
   * @param throttle_us Current throttle PWM signal
   */
  void update(unsigned long throttle_us) {
    unsigned long current_time = millis();
    
    if (isNoSignal(throttle_us)) {
      no_signal_detected_ = true;
      checkTimeout(current_time);
    } else {
      no_signal_detected_ = false;
      last_valid_signal_time_ = current_time;
      signal_timeout_ = false;
    }
  }

  /**
   * @brief Check if signal has timed out
   * @return true if timeout condition detected
   */
  bool hasTimeout() const {
    return signal_timeout_;
  }

  /**
   * @brief Check if currently receiving no signal
   * @return true if no signal currently detected
   */
  bool hasNoSignal() const {
    return no_signal_detected_;
  }

  /**
   * @brief Get time since last valid signal
   * @return milliseconds since last valid signal
   */
  unsigned long getTimeSinceLastSignal() const {
    return millis() - last_valid_signal_time_;
  }

private:
  void checkTimeout(unsigned long current_time) {
    if (current_time - last_valid_signal_time_ > timing::TIMEOUT_DURATION_MS) {
      signal_timeout_ = true;
    }
  }
};

} // namespace receiver
} // namespace rtsa

#endif // RTSA_RECEIVER_H