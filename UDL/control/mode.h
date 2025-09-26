#ifndef RTSA_MODE_H
#define RTSA_MODE_H

#include <Arduino.h>
#include "../rtsa_config.h"

/**
 * @file mode.h
 * @brief System operation mode management for manual/autonomous control
 * 
 * Handles switching between RC manual control and autonomous operation modes.
 * Designed for future ROS integration with mode switching services.
 */

namespace rtsa {
namespace mode {

// ==============================================================================
// OPERATION MODES
// ==============================================================================

/**
 * @brief System operation modes based on hardware mode selection pins
 * Mode pins: 00=E-Stop, 01=Manual, 10=Remote, 11=Autonomous
 */
enum class OperationMode {
  ESTOP,           // 00 - Emergency stop mode (all systems disabled)
  MANUAL,          // 01 - Manual onboard control (throttle only, manual steering)
  REMOTE,          // 10 - RC control (receiver controls throttle and steering via clutch)
  AUTONOMOUS       // 11 - Autonomous ROS control (serial commands for throttle and steering)
};

/**
 * @brief Calibration mode state
 */
enum class CalibrationMode {
  INACTIVE,        // Normal operation
  ACTIVE,          // Calibration mode active (overrides operation mode)
  STEERING_MIN,    // Calibrating steering minimum position
  STEERING_MAX,    // Calibrating steering maximum position
  COMPLETE         // Calibration completed
};

/**
 * @brief Steering clutch control states
 */
enum class ClutchState {
  DISENGAGED,      // Clutch disengaged (manual steering only)
  ENGAGED          // Clutch engaged (electronic steering control)
};

// ==============================================================================
// MODE CONTROLLER CLASS
// ==============================================================================

/**
 * @brief System mode controller and manager
 * 
 * Manages operation mode based on hardware pins, calibration mode, and clutch control.
 * Reads mode selection pins and handles calibration override functionality.
 */
class ModeController {
private:
  OperationMode current_mode_;
  OperationMode hardware_mode_;
  CalibrationMode calibration_state_;
  ClutchState clutch_state_;
  bool calibration_active_;
  unsigned long mode_change_time_;
  
  // Calibration data
  int steering_min_value_;
  int steering_max_value_;
  int steering_current_value_;
  bool calibration_data_valid_;

public:
  ModeController() : 
    current_mode_(OperationMode::ESTOP),
    hardware_mode_(OperationMode::ESTOP),
    calibration_state_(CalibrationMode::INACTIVE),
    clutch_state_(ClutchState::DISENGAGED),
    calibration_active_(false),
    mode_change_time_(0),
    steering_min_value_(1023),
    steering_max_value_(0),
    steering_current_value_(512),
    calibration_data_valid_(false) {}

  /**
   * @brief Initialize mode controller and pin modes
   * @return true if initialization successful
   */
  bool initialize() {
    // Initialize mode selection pins
    pinMode(pins::MODE_PIN_0, INPUT_PULLUP);
    pinMode(pins::MODE_PIN_1, INPUT_PULLUP);
    pinMode(pins::CALIBRATION_PIN, INPUT_PULLUP);
    pinMode(pins::CLUTCH_PIN, OUTPUT);
    
    // Initialize clutch to disengaged state
    setClutchState(ClutchState::DISENGAGED);
    
    // Read initial hardware mode
    readHardwareModeSelection();
    current_mode_ = hardware_mode_;
    mode_change_time_ = millis();
    
    Serial.print("Mode Controller: Initialized in ");
    Serial.print(modeToString(current_mode_));
    Serial.println(" mode");
    
    return true;
  }

  /**
   * @brief Update mode controller (call in main loop)
   * Reads hardware pins and manages mode transitions and calibration
   */
  void update() {
    // Read calibration pin first (highest priority)
    bool calibration_pin_active = !digitalRead(pins::CALIBRATION_PIN); // Active low
    
    if (calibration_pin_active && !calibration_active_) {
      enterCalibrationMode();
    } else if (!calibration_pin_active && calibration_active_) {
      exitCalibrationMode();
    }
    
    if (calibration_active_) {
      updateCalibrationMode();
    } else {
      // Normal operation - read hardware mode selection
      readHardwareModeSelection();
      
      if (hardware_mode_ != current_mode_) {
        changeOperationMode(hardware_mode_);
      }
      
      // Update clutch state based on current mode
      updateClutchState();
    }
  }

  /**
   * @brief Read hardware mode selection pins
   * Mode pins: 00=E-Stop, 01=Manual, 10=Remote, 11=Autonomous
   */
  void readHardwareModeSelection() {
    bool pin0 = !digitalRead(pins::MODE_PIN_0); // Active low
    bool pin1 = !digitalRead(pins::MODE_PIN_1); // Active low
    
    // Decode 2-bit mode selection
    if (!pin0 && !pin1) {
      hardware_mode_ = OperationMode::ESTOP;      // 00
    } else if (pin0 && !pin1) {
      hardware_mode_ = OperationMode::MANUAL;     // 01
    } else if (!pin0 && pin1) {
      hardware_mode_ = OperationMode::REMOTE;     // 10
    } else {
      hardware_mode_ = OperationMode::AUTONOMOUS; // 11
    }
  }

  /**
   * @brief Get current operation mode
   * @return Current OperationMode
   */
  OperationMode getCurrentMode() const {
    return current_mode_;
  }

  /**
   * @brief Get hardware-selected mode (from pins)
   * @return Hardware OperationMode
   */
  OperationMode getHardwareMode() const {
    return hardware_mode_;
  }

  /**
   * @brief Get current calibration state
   * @return Current CalibrationMode
   */
  CalibrationMode getCalibrationState() const {
    return calibration_state_;
  }

  /**
   * @brief Get current clutch state
   * @return Current ClutchState
   */
  ClutchState getClutchState() const {
    return clutch_state_;
  }

  /**
   * @brief Check if currently in manual mode
   * @return true if in manual mode
   */
  bool isManualMode() const {
    return (current_mode_ == OperationMode::MANUAL);
  }

  /**
   * @brief Check if currently in remote RC mode
   * @return true if in remote RC mode
   */
  bool isRemoteMode() const {
    return (current_mode_ == OperationMode::REMOTE);
  }

  /**
   * @brief Check if currently in autonomous mode
   * @return true if in autonomous mode
   */
  bool isAutonomousMode() const {
    return (current_mode_ == OperationMode::AUTONOMOUS);
  }

  /**
   * @brief Check if currently in emergency stop mode
   * @return true if in emergency stop mode
   */
  bool isEstopMode() const {
    return (current_mode_ == OperationMode::ESTOP);
  }

  /**
   * @brief Check if calibration is currently active
   * @return true if calibration mode is active
   */
  bool isCalibrationActive() const {
    return calibration_active_;
  }

  /**
   * @brief Get steering calibration values
   * @param min_value Reference to store minimum calibration value
   * @param max_value Reference to store maximum calibration value
   * @return true if calibration data is valid
   */
  bool getSteeringCalibration(int& min_value, int& max_value) const {
    if (calibration_data_valid_) {
      min_value = steering_min_value_;
      max_value = steering_max_value_;
      return true;
    }
    return false;
  }

  /**
   * @brief Get current steering potentiometer value
   * @return Current ADC reading from steering potentiometer
   */
  int getCurrentSteeringValue() const {
    return steering_current_value_;
  }

  /**
   * @brief Set clutch state manually (for testing)
   * @param state Desired clutch state
   */
  void setClutchState(ClutchState state) {
    clutch_state_ = state;
    digitalWrite(pins::CLUTCH_PIN, (state == ClutchState::ENGAGED) ? HIGH : LOW);
  }

  /**
   * @brief Get time since last mode change
   * @return Milliseconds since last mode change
   */
  unsigned long getTimeSinceLastChange() const {
    return millis() - mode_change_time_;
  }

  /**
   * @brief Print current mode status
   */
  void printStatus() const {
    Serial.print("Mode: ");
    Serial.print(modeToString(current_mode_));
    Serial.print(" | Hardware: ");
    Serial.print(modeToString(hardware_mode_));
    Serial.print(" | Clutch: ");
    Serial.print(clutchStateToString(clutch_state_));
    
    if (calibration_active_) {
      Serial.print(" | Calibration: ");
      Serial.print(calibrationModeToString(calibration_state_));
      Serial.print(" | Steering: ");
      Serial.print(steering_current_value_);
      Serial.print(" [");
      Serial.print(steering_min_value_);
      Serial.print("-");
      Serial.print(steering_max_value_);
      Serial.print("]");
    }
    
    Serial.println();
  }

private:
  /**
   * @brief Change operation mode and update clutch state
   * @param new_mode Target operation mode
   */
  void changeOperationMode(OperationMode new_mode) {
    if (new_mode != current_mode_) {
      Serial.print("Mode change: ");
      Serial.print(modeToString(current_mode_));
      Serial.print(" -> ");
      Serial.println(modeToString(new_mode));
      
      current_mode_ = new_mode;
      mode_change_time_ = millis();
    }
  }

  /**
   * @brief Update clutch state based on current operation mode
   */
  void updateClutchState() {
    ClutchState required_clutch_state;
    
    switch (current_mode_) {
      case OperationMode::MANUAL:
        required_clutch_state = ClutchState::DISENGAGED; // Manual steering
        break;
      case OperationMode::REMOTE:
      case OperationMode::AUTONOMOUS:
        required_clutch_state = ClutchState::ENGAGED;    // Electronic steering
        break;
      case OperationMode::ESTOP:
      default:
        required_clutch_state = ClutchState::DISENGAGED; // Safe state
        break;
    }
    
    if (required_clutch_state != clutch_state_) {
      setClutchState(required_clutch_state);
    }
  }

  /**
   * @brief Enter calibration mode
   */
  void enterCalibrationMode() {
    calibration_active_ = true;
    calibration_state_ = CalibrationMode::ACTIVE;
    
    // Disengage clutch for safety during calibration
    setClutchState(ClutchState::DISENGAGED);
    
    // Reset calibration values
    steering_min_value_ = 1023;
    steering_max_value_ = 0;
    calibration_data_valid_ = false;
    
    Serial.println("Entering steering calibration mode");
    Serial.println("Move steering to full range to capture min/max values");
  }

  /**
   * @brief Exit calibration mode
   */
  void exitCalibrationMode() {
    calibration_active_ = false;
    calibration_state_ = CalibrationMode::COMPLETE;
    
    // Validate calibration data
    if (steering_max_value_ > steering_min_value_ + 50) { // Minimum 50 ADC units range
      calibration_data_valid_ = true;
      Serial.print("Calibration complete - Range: ");
      Serial.print(steering_min_value_);
      Serial.print(" to ");
      Serial.println(steering_max_value_);
    } else {
      calibration_data_valid_ = false;
      Serial.println("Calibration failed - insufficient range detected");
    }
    
    // Return to normal operation
    calibration_state_ = CalibrationMode::INACTIVE;
  }

  /**
   * @brief Update calibration mode processing
   */
  void updateCalibrationMode() {
    // Read current steering position
    steering_current_value_ = analogRead(pins::STEERING_POT_PIN);
    
    // Update min/max values
    if (steering_current_value_ < steering_min_value_) {
      steering_min_value_ = steering_current_value_;
      calibration_state_ = CalibrationMode::STEERING_MIN;
      Serial.print("New minimum: ");
      Serial.println(steering_min_value_);
    }
    
    if (steering_current_value_ > steering_max_value_) {
      steering_max_value_ = steering_current_value_;
      calibration_state_ = CalibrationMode::STEERING_MAX;
      Serial.print("New maximum: ");
      Serial.println(steering_max_value_);
    }
    
    // Return to active state if not at extremes
    if (calibration_state_ != CalibrationMode::ACTIVE) {
      delay(100); // Brief delay to show the min/max state
      calibration_state_ = CalibrationMode::ACTIVE;
    }
  }

  // Helper functions for string conversion
  String modeToString(OperationMode mode) const {
    switch (mode) {
      case OperationMode::ESTOP: return "ESTOP";
      case OperationMode::MANUAL: return "MANUAL";
      case OperationMode::REMOTE: return "REMOTE";
      case OperationMode::AUTONOMOUS: return "AUTONOMOUS";
      default: return "UNKNOWN";
    }
  }

  String calibrationModeToString(CalibrationMode mode) const {
    switch (mode) {
      case CalibrationMode::INACTIVE: return "INACTIVE";
      case CalibrationMode::ACTIVE: return "ACTIVE";
      case CalibrationMode::STEERING_MIN: return "MIN";
      case CalibrationMode::STEERING_MAX: return "MAX";
      case CalibrationMode::COMPLETE: return "COMPLETE";
      default: return "UNKNOWN";
    }
  }

  String clutchStateToString(ClutchState state) const {
    switch (state) {
      case ClutchState::DISENGAGED: return "DISENGAGED";
      case ClutchState::ENGAGED: return "ENGAGED";
      default: return "UNKNOWN";
    }
  }
};

// ==============================================================================
// CONVENIENCE FUNCTIONS
// ==============================================================================

/**
 * @brief Create and initialize a mode controller
 * @return Initialized ModeController object
 */
inline ModeController createModeController() {
  ModeController controller;
  controller.initialize();
  return controller;
}

} // namespace mode
} // namespace rtsa

#endif // RTSA_MODE_H