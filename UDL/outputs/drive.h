#ifndef RTSA_DRIVE_H
#define RTSA_DRIVE_H

#include <Arduino.h>
#include <Servo.h>
#include "../rtsa_config.h"

/**
 * @file drive.h
 * @brief Motor drive control for Sabertooth 2x25 V2 motor driver
 * 
 * Handles motor control with ramping, emergency stopping, and
 * safe shutdown procedures. Compatible with ROS control patterns.
 */

namespace rtsa {
namespace drive {

// ==============================================================================
// MOTOR CONTROLLER CLASS
// ==============================================================================

/**
 * @brief Motor controller for Sabertooth 2x25 V2 driver
 * 
 * Manages dual motor control with smooth ramping, emergency stops,
 * and safety interlocks following ROS-like control patterns.
 */
class MotorController {
private:
  Servo motor1_;
  Servo motor2_;
  int current_speed_;
  int target_speed_;
  bool is_initialized_;
  bool emergency_stop_active_;

public:
  MotorController() : 
    current_speed_(motor_speeds::STOP),
    target_speed_(motor_speeds::STOP),
    is_initialized_(false),
    emergency_stop_active_(false) {}

  /**
   * @brief Initialize motor controller and attach servo objects
   * @return true if initialization successful
   */
  bool initialize() {
    if (!is_initialized_) {
      motor1_.attach(pins::MOTOR1_PIN, servo_params::MIN_PULSE_WIDTH, servo_params::MAX_PULSE_WIDTH);
      motor2_.attach(pins::MOTOR2_PIN, servo_params::MIN_PULSE_WIDTH, servo_params::MAX_PULSE_WIDTH);
      
      // Ensure motors start at stop position
      current_speed_ = motor_speeds::STOP;
      target_speed_ = motor_speeds::STOP;
      writeToMotors(current_speed_);
      
      is_initialized_ = true;
    }
    return is_initialized_;
  }

  /**
   * @brief Set target motor speed with ramping
   * @param desired_speed Target speed in servo microseconds
   * @param force_stop If true, bypasses ramping for emergency stops
   */
  void setTargetSpeed(int desired_speed, bool force_stop = false) {
    if (emergency_stop_active_ && !force_stop) {
      target_speed_ = motor_speeds::STOP;
      return;
    }
    
    target_speed_ = constrain(desired_speed, motor_speeds::STOP, motor_speeds::HIGH_SPEED);
  }

  /**
   * @brief Update motor controller (call in main loop)
   * Handles ramping between current and target speeds
   */
  void update() {
    if (!is_initialized_) {
      return;
    }

    // Emergency stop overrides everything
    if (emergency_stop_active_) {
      performEmergencyRampDown();
      return;
    }

    // Normal ramping operation
    if (current_speed_ < target_speed_) {
      current_speed_++;
    } else if (current_speed_ > target_speed_) {
      current_speed_--;
    }
    // If current_speed_ == target_speed_, no change needed

    writeToMotors(current_speed_);
  }

  /**
   * @brief Activate emergency stop
   * Initiates controlled ramp down to stop
   */
  void activateEmergencyStop() {
    emergency_stop_active_ = true;
    target_speed_ = motor_speeds::STOP;
  }

  /**
   * @brief Clear emergency stop condition
   * Allows normal operation to resume
   */
  void clearEmergencyStop() {
    emergency_stop_active_ = false;
  }

  /**
   * @brief Perform immediate emergency stop with ramping
   * @return true when motors have completely stopped
   */
  bool performEmergencyRampDown() {
    while (current_speed_ > motor_speeds::STOP) {
      current_speed_--;
      writeToMotors(current_speed_);
      Serial.print("Emergency ramp down: ");
      Serial.println(current_speed_);
      delay(timing::STOPPING_DELAY_MS);
    }
    return (current_speed_ <= motor_speeds::STOP);
  }

  /**
   * @brief Get current motor speed
   * @return Current speed in servo microseconds
   */
  int getCurrentSpeed() const {
    return current_speed_;
  }

  /**
   * @brief Get target motor speed  
   * @return Target speed in servo microseconds
   */
  int getTargetSpeed() const {
    return target_speed_;
  }

  /**
   * @brief Check if emergency stop is active
   * @return true if emergency stop condition is active
   */
  bool isEmergencyStopActive() const {
    return emergency_stop_active_;
  }

  /**
   * @brief Check if motors are at stop position
   * @return true if motors are stopped
   */
  bool isStopped() const {
    return (current_speed_ <= motor_speeds::STOP);
  }

  /**
   * @brief Force immediate motor stop (bypass ramping)
   * Use only in critical safety situations
   */
  void forceStop() {
    current_speed_ = motor_speeds::STOP;
    target_speed_ = motor_speeds::STOP;
    writeToMotors(current_speed_);
    emergency_stop_active_ = true;
  }

private:
  /**
   * @brief Write speed command to both motors
   * @param speed Speed in servo microseconds
   */
  void writeToMotors(int speed) {
    if (is_initialized_) {
      motor1_.write(speed);
      motor2_.write(speed);  // Assuming both motors drive in same direction
    }
  }
};

// ==============================================================================
// CONVENIENCE FUNCTIONS
// ==============================================================================

/**
 * @brief Create and initialize a motor controller instance
 * @return Initialized MotorController object
 */
inline MotorController createMotorController() {
  MotorController controller;
  controller.initialize();
  return controller;
}

/**
 * @brief Check if a motor speed value is valid
 * @param speed Speed value to validate
 * @return true if speed is in valid range
 */
inline bool isValidMotorSpeed(int speed) {
  return (speed >= motor_speeds::STOP && speed <= motor_speeds::HIGH_SPEED);
}

/**
 * @brief Convert throttle percentage to motor speed
 * @param throttle_percent Throttle as percentage (0-100)
 * @return Corresponding motor speed in servo microseconds
 */
inline int throttlePercentToMotorSpeed(float throttle_percent) {
  throttle_percent = constrain(throttle_percent, 0.0, 100.0);
  
  if (throttle_percent < 25.0) {
    return motor_speeds::STOP;
  } else if (throttle_percent < 50.0) {
    return motor_speeds::LOW_SPEED;
  } else if (throttle_percent < 75.0) {
    return motor_speeds::MID_SPEED;
  } else {
    return motor_speeds::HIGH_SPEED;
  }
}

} // namespace drive
} // namespace rtsa

#endif // RTSA_DRIVE_H