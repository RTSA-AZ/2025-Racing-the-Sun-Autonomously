#ifndef RTSA_SERVO_H
#define RTSA_SERVO_H

#include <Arduino.h>
#include <Servo.h>
#include "../rtsa_config.h"

/**
 * @file servo.h
 * @brief Steering servo control for autonomous and RC operation
 * 
 * Handles steering servo control with position mapping, safety limits,
 * and smooth transitions. Prepared for both RC and autonomous control.
 */

namespace rtsa {
namespace servo {

// ==============================================================================
// STEERING SERVO RANGES (based on RC_Implementation comments)
// ==============================================================================
namespace steering_ranges {
  const int LEFT_MOST = 1890;     // Maximum left steering position
  const int CENTER = 1498;        // Center/neutral steering position
  const int RIGHT_MOST = 1099;    // Maximum right steering position
  
  // Safety margins
  const int MIN_SAFE = RIGHT_MOST + 50;  // Minimum safe position with margin
  const int MAX_SAFE = LEFT_MOST - 50;   // Maximum safe position with margin
}

// ==============================================================================
// STEERING CONTROLLER CLASS
// ==============================================================================

/**
 * @brief Steering servo controller with safety limits and smooth operation
 * 
 * Manages steering servo with position validation, smooth transitions,
 * and compatibility with both RC and autonomous control modes.
 */
class SteeringController {
private:
  Servo steering_servo_;
  int current_position_;
  int target_position_;
  bool is_initialized_;
  bool autonomous_mode_;
  int max_rate_limit_;  // Maximum change per update cycle

public:
  SteeringController() : 
    current_position_(steering_ranges::CENTER),
    target_position_(steering_ranges::CENTER),
    is_initialized_(false),
    autonomous_mode_(false),
    max_rate_limit_(10) {}  // Conservative rate limit

  /**
   * @brief Initialize steering controller
   * @return true if initialization successful
   */
  bool initialize() {
    if (!is_initialized_) {
      steering_servo_.attach(pins::STEERING_PIN, servo_params::MIN_PULSE_WIDTH, servo_params::MAX_PULSE_WIDTH);
      
      // Start at center position
      current_position_ = steering_ranges::CENTER;
      target_position_ = steering_ranges::CENTER;
      steering_servo_.writeMicroseconds(current_position_);
      
      is_initialized_ = true;
    }
    return is_initialized_;
  }

  /**
   * @brief Set target steering position from RC input
   * @param rc_steering_us RC steering signal in microseconds
   */
  void setFromRCSignal(unsigned long rc_steering_us) {
    if (!autonomous_mode_ && rc_steering_us > 0) {
      int mapped_position = mapRCToServo(rc_steering_us);
      setTargetPosition(mapped_position);
    }
  }

  /**
   * @brief Set target steering position directly (for autonomous control)
   * @param position_us Target position in microseconds
   */
  void setTargetPosition(int position_us) {
    target_position_ = constrain(position_us, steering_ranges::MIN_SAFE, steering_ranges::MAX_SAFE);
  }

  /**
   * @brief Set steering angle in degrees (for autonomous control)
   * @param angle_deg Steering angle in degrees (-45 to +45, 0 = center)
   */
  void setSteeringAngle(float angle_deg) {
    // Constrain angle to reasonable limits
    angle_deg = constrain(angle_deg, -45.0, 45.0);
    
    // Map angle to servo microseconds
    int position_us;
    if (angle_deg < 0) {
      // Negative angle = right turn
      position_us = map(angle_deg * 100, -4500, 0, steering_ranges::RIGHT_MOST, steering_ranges::CENTER);
    } else {
      // Positive angle = left turn  
      position_us = map(angle_deg * 100, 0, 4500, steering_ranges::CENTER, steering_ranges::LEFT_MOST);
    }
    
    setTargetPosition(position_us);
  }

  /**
   * @brief Update steering controller (call in main loop)
   * Handles smooth transitions with rate limiting
   */
  void update() {
    if (!is_initialized_) {
      return;
    }

    // Calculate difference and apply rate limiting
    int position_diff = target_position_ - current_position_;
    
    if (abs(position_diff) <= max_rate_limit_) {
      current_position_ = target_position_;
    } else {
      current_position_ += (position_diff > 0) ? max_rate_limit_ : -max_rate_limit_;
    }

    // Write to servo
    steering_servo_.writeMicroseconds(current_position_);
  }

  /**
   * @brief Enable or disable autonomous mode
   * @param autonomous If true, ignores RC steering input
   */
  void setAutonomousMode(bool autonomous) {
    autonomous_mode_ = autonomous;
    
    if (autonomous) {
      // When entering autonomous mode, start from center
      setTargetPosition(steering_ranges::CENTER);
    }
  }

  /**
   * @brief Set maximum rate of change for smooth operation
   * @param rate_limit Maximum change in microseconds per update
   */
  void setRateLimit(int rate_limit) {
    max_rate_limit_ = constrain(rate_limit, 1, 50);
  }

  /**
   * @brief Return steering to center position
   */
  void returnToCenter() {
    setTargetPosition(steering_ranges::CENTER);
  }

  /**
   * @brief Get current steering position
   * @return Current position in microseconds
   */
  int getCurrentPosition() const {
    return current_position_;
  }

  /**
   * @brief Get target steering position
   * @return Target position in microseconds
   */
  int getTargetPosition() const {
    return target_position_;
  }

  /**
   * @brief Get current steering angle in degrees
   * @return Steering angle (-45 to +45 degrees, 0 = center)
   */
  float getCurrentAngle() const {
    if (current_position_ < steering_ranges::CENTER) {
      return map(current_position_, steering_ranges::RIGHT_MOST, steering_ranges::CENTER, -45, 0);
    } else {
      return map(current_position_, steering_ranges::CENTER, steering_ranges::LEFT_MOST, 0, 45);
    }
  }

  /**
   * @brief Check if steering is in autonomous mode
   * @return true if in autonomous mode
   */
  bool isAutonomousMode() const {
    return autonomous_mode_;
  }

  /**
   * @brief Check if steering has reached target position
   * @return true if at target position
   */
  bool isAtTarget() const {
    return (abs(current_position_ - target_position_) <= 2); // 2us tolerance
  }

private:
  /**
   * @brief Map RC steering signal to servo position
   * @param rc_us RC signal in microseconds
   * @return Mapped servo position in microseconds
   */
  int mapRCToServo(unsigned long rc_us) {
    // Direct mapping since RC and servo ranges are similar
    return constrain((int)rc_us, steering_ranges::MIN_SAFE, steering_ranges::MAX_SAFE);
  }
};

// ==============================================================================
// CONVENIENCE FUNCTIONS
// ==============================================================================

/**
 * @brief Create and initialize a steering controller
 * @return Initialized SteeringController object
 */
inline SteeringController createSteeringController() {
  SteeringController controller;
  controller.initialize();
  return controller;
}

/**
 * @brief Check if a steering position is within safe limits
 * @param position_us Position in microseconds
 * @return true if position is safe
 */
inline bool isSafeSteeringPosition(int position_us) {
  return (position_us >= steering_ranges::MIN_SAFE && position_us <= steering_ranges::MAX_SAFE);
}

} // namespace servo
} // namespace rtsa

#endif // RTSA_SERVO_H