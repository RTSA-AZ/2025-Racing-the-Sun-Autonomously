#ifndef RTSA_ESTOP_H
#define RTSA_ESTOP_H

#include <Arduino.h>
#include "../rtsa_config.h"
#include "../inputs/receiver.h"

/**
 * @file estop.h
 * @brief Emergency stop system with multiple safety checks and monitoring
 * 
 * Implements comprehensive emergency stop functionality including RC estop,
 * signal timeouts, and system safety monitoring compatible with ROS safety patterns.
 */

namespace rtsa {
namespace estop {

// ==============================================================================
// EMERGENCY STOP REASONS
// ==============================================================================

/**
 * @brief Enumeration of all possible emergency stop triggers
 */
enum class EstopReason {
  NONE,                    // No emergency stop condition
  RC_ESTOP_SWITCH,        // RC emergency stop switch activated  
  RC_SIGNAL_TIMEOUT,      // RC communication timeout
  RC_DISCONNECTED,        // RC receiver physically disconnected
  THROTTLE_MALFUNCTION,   // Throttle signal out of valid range
  SYSTEM_ERROR,           // General system error condition
  MANUAL_SHUTDOWN        // Manually triggered shutdown
};

// ==============================================================================
// SAFETY STATE MANAGER CLASS
// ==============================================================================

/**
 * @brief Comprehensive safety state manager and emergency stop controller
 * 
 * Monitors multiple safety conditions and manages emergency stop states
 * with detailed logging and error tracking.
 */
class SafetyStateManager {
private:
  EstopReason current_estop_reason_;
  SafetyState current_safety_state_;
  SystemState system_state_;
  bool is_emergency_stop_active_;
  bool is_locked_out_;
  String error_message_;
  
  // Signal monitoring
  receiver::SignalMonitor signal_monitor_;
  unsigned long last_estop_check_time_;

public:
  SafetyStateManager() : 
    current_estop_reason_(EstopReason::NONE),
    current_safety_state_(SafetyState::SAFE),
    system_state_(SystemState::INITIALIZING),
    is_emergency_stop_active_(false),
    is_locked_out_(false),
    error_message_(""),
    last_estop_check_time_(0) {}

  /**
   * @brief Initialize safety state manager
   * @return true if initialization successful
   */
  bool initialize() {
    current_safety_state_ = SafetyState::SAFE;
    system_state_ = SystemState::NORMAL_OPERATION;
    is_emergency_stop_active_ = false;
    is_locked_out_ = false;
    current_estop_reason_ = EstopReason::NONE;
    error_message_ = "";
    
    return true;
  }

  /**
   * @brief Update safety state manager (call in main loop)
   * @param estop_signal Current emergency stop PWM signal
   * @param throttle_signal Current throttle PWM signal
   */
  void update(unsigned long estop_signal, unsigned long throttle_signal) {
    last_estop_check_time_ = millis();
    
    // Update signal monitor
    signal_monitor_.update(throttle_signal);
    
    // Check all safety conditions
    checkEstopSwitch(estop_signal);
    checkSignalTimeout(throttle_signal);
    checkReceiverConnection(estop_signal, throttle_signal);
    checkThrottleMalfunction(throttle_signal);
    
    // Update system state based on safety conditions
    updateSystemState();
  }

  /**
   * @brief Check if emergency stop is currently active
   * @return true if any emergency stop condition is active
   */
  bool isEmergencyStopActive() const {
    return is_emergency_stop_active_;
  }

  /**
   * @brief Check if system is in locked error state
   * @return true if system is locked and requires reset
   */
  bool isSystemLocked() const {
    return is_locked_out_;
  }

  /**
   * @brief Get current emergency stop reason
   * @return EstopReason enum value
   */
  EstopReason getEstopReason() const {
    return current_estop_reason_;
  }

  /**
   * @brief Get current safety state
   * @return SafetyState enum value
   */
  SafetyState getSafetyState() const {
    return current_safety_state_;
  }

  /**
   * @brief Get current system state
   * @return SystemState enum value
   */
  SystemState getSystemState() const {
    return system_state_;
  }

  /**
   * @brief Get current error message
   * @return String describing current error condition
   */
  String getErrorMessage() const {
    return error_message_;
  }

  /**
   * @brief Manually trigger emergency stop
   * @param reason Reason for manual emergency stop
   */
  void triggerEmergencyStop(EstopReason reason = EstopReason::MANUAL_SHUTDOWN) {
    activateEmergencyStop(reason, "Manual emergency stop triggered");
  }

  /**
   * @brief Attempt to clear emergency stop condition (if safe)
   * @return true if emergency stop was successfully cleared
   */
  bool clearEmergencyStop() {
    if (is_locked_out_) {
      return false; // Cannot clear locked conditions
    }
    
    // Only clear if no active safety violations
    if (current_safety_state_ == SafetyState::SAFE) {
      is_emergency_stop_active_ = false;
      current_estop_reason_ = EstopReason::NONE;
      system_state_ = SystemState::NORMAL_OPERATION;
      error_message_ = "";
      return true;
    }
    
    return false;
  }

  /**
   * @brief Enter locked error state (requires system reset)
   */
  void enterLockedState() {
    is_locked_out_ = true;
    system_state_ = SystemState::LOCKED_ERROR;
    is_emergency_stop_active_ = true;
  }

  /**
   * @brief Print safety status for debugging
   */
  void printStatus() const {
    Serial.print("Safety State: ");
    Serial.print(safetyStateToString(current_safety_state_));
    Serial.print(" | System: ");
    Serial.print(systemStateToString(system_state_));
    Serial.print(" | Estop: ");
    Serial.print(is_emergency_stop_active_ ? "ACTIVE" : "INACTIVE");
    
    if (current_estop_reason_ != EstopReason::NONE) {
      Serial.print(" | Reason: ");
      Serial.print(estopReasonToString(current_estop_reason_));
    }
    
    if (!error_message_.isEmpty()) {
      Serial.print(" | Error: ");
      Serial.print(error_message_);
    }
    
    Serial.println();
  }

private:
  void checkEstopSwitch(unsigned long estop_signal) {
    // Emergency stop conditions:
    // 1. Switch in down position (signal > threshold)
    // 2. No signal from estop channel (disconnection)
    if (estop_signal > estop_ranges::ESTOP_THRESHOLD || estop_signal == 0) {
      activateEmergencyStop(EstopReason::RC_ESTOP_SWITCH, "RC emergency stop switch activated");
    }
  }

  void checkSignalTimeout(unsigned long throttle_signal) {
    if (signal_monitor_.hasTimeout()) {
      activateEmergencyStop(EstopReason::RC_SIGNAL_TIMEOUT, "RC signal timeout");
    }
  }

  void checkReceiverConnection(unsigned long estop_signal, unsigned long throttle_signal) {
    if (receiver::isReceiverDisconnected(throttle_signal, estop_signal)) {
      activateEmergencyStop(EstopReason::RC_DISCONNECTED, "RC receiver disconnected");
    }
  }

  void checkThrottleMalfunction(unsigned long throttle_signal) {
    // Check for extremely high throttle values that indicate malfunction
    if (throttle_signal > throttle_ranges::HIGH_DRIVE_CEIL) {
      activateEmergencyStop(EstopReason::THROTTLE_MALFUNCTION, "Throttle signal malfunction - value too high");
    }
  }

  void activateEmergencyStop(EstopReason reason, const String& message) {
    if (!is_emergency_stop_active_ || current_estop_reason_ != reason) {
      is_emergency_stop_active_ = true;
      current_estop_reason_ = reason;
      error_message_ = message;
      
      // Determine if this should cause a system lockout
      if (reason == EstopReason::THROTTLE_MALFUNCTION || reason == EstopReason::SYSTEM_ERROR) {
        enterLockedState();
      }
    }
  }

  void updateSystemState() {
    if (is_locked_out_) {
      system_state_ = SystemState::LOCKED_ERROR;
      current_safety_state_ = SafetyState::ESTOP_ACTIVATED;
    } else if (is_emergency_stop_active_) {
      system_state_ = SystemState::EMERGENCY_STOP;
      
      switch (current_estop_reason_) {
        case EstopReason::RC_SIGNAL_TIMEOUT:
          current_safety_state_ = SafetyState::RC_TIMEOUT;
          system_state_ = SystemState::SIGNAL_TIMEOUT;
          break;
        case EstopReason::RC_DISCONNECTED:
          current_safety_state_ = SafetyState::SIGNAL_LOST;
          break;
        default:
          current_safety_state_ = SafetyState::ESTOP_ACTIVATED;
          break;
      }
    } else {
      system_state_ = SystemState::NORMAL_OPERATION;
      current_safety_state_ = SafetyState::SAFE;
    }
  }

  // Helper functions for string conversion
  String estopReasonToString(EstopReason reason) const {
    switch (reason) {
      case EstopReason::NONE: return "None";
      case EstopReason::RC_ESTOP_SWITCH: return "RC Estop Switch";
      case EstopReason::RC_SIGNAL_TIMEOUT: return "Signal Timeout";
      case EstopReason::RC_DISCONNECTED: return "RC Disconnected";
      case EstopReason::THROTTLE_MALFUNCTION: return "Throttle Malfunction";
      case EstopReason::SYSTEM_ERROR: return "System Error";
      case EstopReason::MANUAL_SHUTDOWN: return "Manual Shutdown";
      default: return "Unknown";
    }
  }

  String safetyStateToString(SafetyState state) const {
    switch (state) {
      case SafetyState::SAFE: return "Safe";
      case SafetyState::THROTTLE_HIGH_ON_STARTUP: return "Throttle High";
      case SafetyState::RC_TIMEOUT: return "RC Timeout";
      case SafetyState::ESTOP_ACTIVATED: return "Estop Active";
      case SafetyState::SIGNAL_LOST: return "Signal Lost";
      default: return "Unknown";
    }
  }

  String systemStateToString(SystemState state) const {
    switch (state) {
      case SystemState::INITIALIZING: return "Initializing";
      case SystemState::NORMAL_OPERATION: return "Normal";
      case SystemState::EMERGENCY_STOP: return "Emergency Stop";
      case SystemState::SIGNAL_TIMEOUT: return "Timeout";
      case SystemState::LOCKED_ERROR: return "Locked";
      default: return "Unknown";
    }
  }
};

// ==============================================================================
// CONVENIENCE FUNCTIONS
// ==============================================================================

/**
 * @brief Create and initialize a safety state manager
 * @return Initialized SafetyStateManager object
 */
inline SafetyStateManager createSafetyStateManager() {
  SafetyStateManager manager;
  manager.initialize();
  return manager;
}

/**
 * @brief Check if an emergency stop reason requires system lockout
 * @param reason EstopReason to check
 * @return true if reason requires lockout
 */
inline bool requiresSystemLockout(EstopReason reason) {
  return (reason == EstopReason::THROTTLE_MALFUNCTION || 
          reason == EstopReason::SYSTEM_ERROR);
}

} // namespace estop
} // namespace rtsa

#endif // RTSA_ESTOP_H