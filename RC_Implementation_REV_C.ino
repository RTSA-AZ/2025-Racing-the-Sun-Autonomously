/**
 * @file RC_Implementation_REV_C.ino
 * @brief Refactored RC Implementation using modular UDL header structure
 * 
 * Racing The Sun Autonomously (RTSA) - Remote Control Implementation
 * Organized into modular components compatible with ROS architecture
 * 
 * This version uses the User Defined Library (UDL) structure for better
 * code organization, maintenance, and future ROS integration.
 */

// ==============================================================================
// INCLUDE UDL HEADERS
// ==============================================================================
#include "UDL/rtsa_config.h"
#include "UDL/inputs/receiver.h"
#include "UDL/inputs/throttle.h"
#include "UDL/outputs/drive.h"
#include "UDL/outputs/servo.h"
#include "UDL/control/estop.h"
#include "UDL/communication/ros_interface.h"

// ==============================================================================
// SYSTEM COMPONENTS
// ==============================================================================
using namespace rtsa;

// Input processing
throttle::ThrottleProcessor throttle_processor;
receiver::SignalMonitor signal_monitor;

// Output control
drive::MotorController motor_controller;
servo::SteeringController steering_controller;

// Safety and control
estop::SafetyStateManager safety_manager;
mode::ModeController mode_controller;

// ROS communication
ros_comm::RosInterface ros_interface;

// ==============================================================================
// SYSTEM STATE
// ==============================================================================
SystemState current_system_state = SystemState::INITIALIZING;
unsigned long loop_start_time = 0;

// ==============================================================================
// ARDUINO SETUP
// ==============================================================================
void setup() {
  Serial.begin(9600);
  Serial.println("RTSA RC Implementation REV C - Initializing...");
  
  // Initialize pin modes
  initializePins();
  
  // Initialize system components
  if (!initializeComponents()) {
    Serial.println("FATAL: Component initialization failed!");
    enterErrorState("Component initialization failure");
    return;
  }
  
  // Perform startup safety checks
  if (!performStartupSafetyChecks()) {
    Serial.println("FATAL: Startup safety checks failed!");
    enterErrorState("Startup safety check failure");
    return;
  }
  
  current_system_state = SystemState::NORMAL_OPERATION;
  Serial.println("RTSA System initialized successfully - Ready for operation");
  
  delay(100); // Brief stabilization delay
}

// ==============================================================================
// MAIN LOOP
// ==============================================================================
void loop() {
  loop_start_time = millis();
  
  // Update ROS communication first
  ros_interface.update();
  
  // Update mode controller (reads hardware pins, handles calibration)
  mode_controller.update();
  
  // Read all RC signals
  unsigned long throttle_signal = receiver::readThrottleSignal();
  unsigned long steering_signal = receiver::readSteeringSignal();
  unsigned long estop_signal = receiver::readEstopSignal();
  
  // Update safety state manager (highest priority for safety)
  safety_manager.update(estop_signal, throttle_signal);
  
  // Handle operation based on current mode and safety state
  if (safety_manager.isEmergencyStopActive() || mode_controller.isEstopMode()) {
    handleEmergencyCondition();
  } else if (mode_controller.isCalibrationActive()) {
    handleCalibrationMode();
  } else {
    // Normal operation based on current mode
    handleOperationByMode(throttle_signal, steering_signal);
  }
  
  // Update all output controllers
  updateOutputControllers();
  
  // Publish vehicle data to ROS cluster
  publishToRos(throttle_signal, steering_signal, estop_signal);
  
  // Debug output (can be disabled for performance)
  printSystemStatus(throttle_signal, estop_signal);
  
  // Check for locked error state
  if (safety_manager.isSystemLocked()) {
    enterLockedErrorState();
  }
  
  // Loop timing control
  delay(timing::STARTUP_DELAY_MS);
}

// ==============================================================================
// INITIALIZATION FUNCTIONS
// ==============================================================================

/**
 * @brief Initialize all Arduino pin modes
 */
void initializePins() {
  pinMode(pins::THROTTLE_PIN, INPUT_PULLUP);
  pinMode(pins::STEERING_PIN, INPUT);
  pinMode(pins::ESTOP_PIN, INPUT_PULLUP);
  
  Serial.println("Pin initialization complete");
}

/**
 * @brief Initialize all system components
 * @return true if all components initialized successfully
 */
bool initializeComponents() {
  bool success = true;
  
  // Initialize throttle processor
  if (!throttle_processor.initialize()) {
    Serial.println("ERROR: Throttle processor initialization failed");
    success = false;
  }
  
  // Initialize motor controller
  if (!motor_controller.initialize()) {
    Serial.println("ERROR: Motor controller initialization failed");
    success = false;
  }
  
  // Initialize steering controller (for future use)
  if (!steering_controller.initialize()) {
    Serial.println("WARNING: Steering controller initialization failed");
    // Don't fail for steering since it's not currently used
  }
  
  // Initialize safety manager
  if (!safety_manager.initialize()) {
    Serial.println("ERROR: Safety manager initialization failed");
    success = false;
  }
  
  // Initialize mode controller
  if (!mode_controller.initialize()) {
    Serial.println("ERROR: Mode controller initialization failed");
    success = false;
  }
  
  // Initialize ROS interface
  if (!ros_interface.initialize()) {
    Serial.println("WARNING: ROS interface initialization failed");
    // Don't fail initialization for ROS - allow manual/remote operation
  }
  
  return success;
}

/**
 * @brief Perform startup safety checks
 * @return true if all safety checks pass
 */
bool performStartupSafetyChecks() {
  Serial.println("Performing startup safety checks...");
  
  // Throttle safety check is handled by throttle processor
  if (!throttle_processor.isSafetyCheckPassed()) {
    Serial.println("ERROR: Throttle safety check failed");
    return false;
  }
  
  Serial.println("Startup safety checks passed");
  return true;
}

// ==============================================================================
// OPERATION HANDLERS
// ==============================================================================

/**
 * @brief Handle operation based on current mode
 * @param throttle_signal Current throttle PWM signal
 * @param steering_signal Current steering PWM signal
 */
void handleOperationByMode(unsigned long throttle_signal, unsigned long steering_signal) {
  switch (mode_controller.getCurrentMode()) {
    case mode::OperationMode::MANUAL:
      handleManualMode(throttle_signal);
      break;
      
    case mode::OperationMode::REMOTE:
      handleRemoteMode(throttle_signal, steering_signal);
      break;
      
    case mode::OperationMode::AUTONOMOUS:
      handleAutonomousMode();
      break;
      
    case mode::OperationMode::ESTOP:
    default:
      // Emergency stop is handled elsewhere, but ensure motors are stopped
      motor_controller.activateEmergencyStop();
      steering_controller.returnToCenter();
      break;
  }
  
  current_system_state = SystemState::NORMAL_OPERATION;
}

/**
 * @brief Handle manual onboard control mode (throttle only)
 * @param throttle_signal Current throttle PWM signal (from onboard throttle pedal)
 */
void handleManualMode(unsigned long throttle_signal) {
  // In manual mode, only throttle is processed (steering is mechanical)
  // Clutch is disengaged for manual steering
  
  bool no_signal = signal_monitor.hasNoSignal();
  throttle_processor.update(throttle_signal, no_signal);
  
  int desired_speed = throttle_processor.getDesiredSpeed();
  motor_controller.setTargetSpeed(desired_speed);
  
  // Steering is manual (clutch disengaged), so center the servo for safety
  steering_controller.returnToCenter();
}

/**
 * @brief Handle remote RC control mode (throttle and steering)
 * @param throttle_signal Current throttle PWM signal from RC
 * @param steering_signal Current steering PWM signal from RC
 */
void handleRemoteMode(unsigned long throttle_signal, unsigned long steering_signal) {
  // In remote mode, both throttle and steering are controlled by RC
  // Clutch is engaged for electronic steering control
  
  bool no_signal = signal_monitor.hasNoSignal();
  throttle_processor.update(throttle_signal, no_signal);
  
  int desired_speed = throttle_processor.getDesiredSpeed();
  motor_controller.setTargetSpeed(desired_speed);
  
  // Update steering from RC input
  steering_controller.setFromRCSignal(steering_signal);
}

/**
 * @brief Handle autonomous mode (ROS control via rosserial)
 */
void handleAutonomousMode() {
  // In autonomous mode, commands come from ROS cluster
  // Clutch is engaged for electronic steering control
  
  float throttle_percent, steering_angle;
  
  // Get latest autonomous commands from ROS
  if (ros_interface.getAutonomousCommands(throttle_percent, steering_angle)) {
    // Apply ROS commands with safety validation
    
    // Validate throttle command
    throttle_percent = constrain(throttle_percent, 0.0, 100.0);
    int motor_speed = throttle::throttlePercentToMotorSpeed(throttle_percent);
    motor_controller.setTargetSpeed(motor_speed);
    
    // Validate steering command  
    steering_angle = constrain(steering_angle, -45.0, 45.0);
    steering_controller.setSteeringAngle(steering_angle);
    
  } else {
    // No valid ROS commands - safety fallback
    Serial.println("AUTONOMOUS: No valid ROS commands - stopping");
    motor_controller.setTargetSpeed(motor_speeds::STOP);
    steering_controller.returnToCenter();
  }
  
  // Additional safety check - if ROS connection lost, emergency stop
  if (!ros_interface.isConnected()) {
    Serial.println("AUTONOMOUS: ROS connection lost - emergency stop");
    motor_controller.activateEmergencyStop();
    steering_controller.returnToCenter();
  }
}

/**
 * @brief Handle calibration mode
 */
void handleCalibrationMode() {
  // During calibration, all motors are stopped and clutch is disengaged
  motor_controller.setTargetSpeed(motor_speeds::STOP);
  steering_controller.returnToCenter();
  
  // Mode controller handles the calibration process internally
  // Just ensure safety by keeping everything stopped
}

/**
 * @brief Handle emergency stop condition
 */
void handleEmergencyCondition() {
  // Activate motor emergency stop
  motor_controller.activateEmergencyStop();
  
  // Return steering to center (safety position)
  steering_controller.returnToCenter();
  
  // Update system state
  current_system_state = safety_manager.getSystemState();
}

/**
 * @brief Update all output controllers
 */
void updateOutputControllers() {
  // Update motor controller (handles ramping and safety)
  motor_controller.update();
  
  // Update steering controller
  steering_controller.update();
  
  // Sync throttle processor with actual motor speed
  throttle_processor.setCurrentSpeed(motor_controller.getCurrentSpeed());
}

/**
 * @brief Publish vehicle data to ROS cluster
 * @param throttle_signal Current throttle PWM signal
 * @param steering_signal Current steering PWM signal  
 * @param estop_signal Current emergency stop PWM signal
 */
void publishToRos(unsigned long throttle_signal, unsigned long steering_signal, unsigned long estop_signal) {
  // Publish vehicle status and feedback
  ros_interface.publishVehicleStatus(mode_controller, safety_manager, 
                                   motor_controller, steering_controller);
  
  // Publish RC input data (useful for teleoperation and monitoring)
  bool rc_signal_valid = !receiver::isReceiverDisconnected(throttle_signal, estop_signal);
  ros_interface.publishRCInput(throttle_signal, steering_signal, estop_signal, rc_signal_valid);
}

// ==============================================================================
// ERROR HANDLING
// ==============================================================================

/**
 * @brief Enter general error state
 * @param error_message Description of the error
 */
void enterErrorState(const String& error_message) {
  Serial.print("ENTERING ERROR STATE: ");
  Serial.println(error_message);
  
  // Stop all motors immediately
  motor_controller.forceStop();
  
  // Enter emergency stop mode
  safety_manager.triggerEmergencyStop(estop::EstopReason::SYSTEM_ERROR);
  
  current_system_state = SystemState::EMERGENCY_STOP;
}

/**
 * @brief Enter locked error state (requires reset)
 */
void enterLockedErrorState() {
  Serial.println("ENTERING LOCKED ERROR STATE - RESET REQUIRED");
  
  // Ensure motors are stopped
  motor_controller.forceStop();
  
  // Infinite error loop (only way out is reset)
  while (true) {
    safety_manager.printStatus();
    Serial.print("Motor Status: ");
    Serial.println(motor_controller.getCurrentSpeed());
    
    // Flash error indication
    delay(timing::ERROR_DISPLAY_DELAY_MS);
  }
}

// ==============================================================================
// DEBUG AND MONITORING
// ==============================================================================

/**
 * @brief Print system status for debugging
 * @param throttle_signal Current throttle signal
 * @param estop_signal Current estop signal
 */
void printSystemStatus(unsigned long throttle_signal, unsigned long estop_signal) {
  Serial.print("MODE: ");
  switch (mode_controller.getCurrentMode()) {
    case mode::OperationMode::ESTOP: Serial.print("ESTOP"); break;
    case mode::OperationMode::MANUAL: Serial.print("MANUAL"); break;
    case mode::OperationMode::REMOTE: Serial.print("REMOTE"); break;
    case mode::OperationMode::AUTONOMOUS: Serial.print("AUTO"); break;
  }
  
  Serial.print(" | CLUTCH: ");
  Serial.print((mode_controller.getClutchState() == mode::ClutchState::ENGAGED) ? "ENG" : "DIS");
  
  if (mode_controller.isCalibrationActive()) {
    Serial.print(" | CAL: ");
    Serial.print(mode_controller.getCurrentSteeringValue());
  }
  
  Serial.print(" | THR: "); Serial.print(throttle_signal);
  Serial.print(" | SPD: "); Serial.print(motor_controller.getCurrentSpeed());
  Serial.print("/"); Serial.print(motor_controller.getTargetSpeed());
  Serial.print(" | EST: "); Serial.print(estop_signal);
  
  // Print ROS connection status
  Serial.print(" | ROS: "); 
  Serial.print(ros_interface.isConnected() ? "CONN" : "DISC");
  
  // Print safety status if there are issues
  if (safety_manager.isEmergencyStopActive()) {
    Serial.print(" | E-STOP: ");
    Serial.print(safety_manager.getErrorMessage());
  }
  
  Serial.println();
}

/**
 * @brief Print detailed system diagnostics (call manually for debugging)
 */
void printDetailedDiagnostics() {
  Serial.println("=== RTSA SYSTEM DIAGNOSTICS ===");
  
  // System state
  Serial.print("System State: ");
  switch (current_system_state) {
    case SystemState::INITIALIZING: Serial.println("Initializing"); break;
    case SystemState::NORMAL_OPERATION: Serial.println("Normal Operation"); break;
    case SystemState::EMERGENCY_STOP: Serial.println("Emergency Stop"); break;
    case SystemState::SIGNAL_TIMEOUT: Serial.println("Signal Timeout"); break;
    case SystemState::LOCKED_ERROR: Serial.println("Locked Error"); break;
  }
  
  // Mode status
  mode_controller.printStatus();
  
  // Safety status
  safety_manager.printStatus();
  
  // Motor status
  Serial.print("Motor - Current: "); Serial.print(motor_controller.getCurrentSpeed());
  Serial.print(" | Target: "); Serial.print(motor_controller.getTargetSpeed());
  Serial.print(" | Emergency Stop: "); 
  Serial.println(motor_controller.isEmergencyStopActive() ? "ACTIVE" : "INACTIVE");
  
  // Steering status
  Serial.print("Steering - Position: "); Serial.print(steering_controller.getCurrentPosition());
  Serial.print(" | Target: "); Serial.print(steering_controller.getTargetPosition());
  Serial.print(" | Autonomous: "); 
  Serial.println(steering_controller.isAutonomousMode() ? "YES" : "NO");
  
  // Throttle status
  Serial.print("Throttle Safety: ");
  Serial.println(throttle_processor.isSafetyCheckPassed() ? "PASSED" : "FAILED");
  
  // Calibration data
  int min_val, max_val;
  if (mode_controller.getSteeringCalibration(min_val, max_val)) {
    Serial.print("Steering Calibration: ");
    Serial.print(min_val);
    Serial.print(" - ");
    Serial.println(max_val);
  } else {
    Serial.println("Steering Calibration: NOT SET");
  }
  
  Serial.println("================================");
}