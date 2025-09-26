#ifndef RTSA_ROS_INTERFACE_H
#define RTSA_ROS_INTERFACE_H

#include <Arduino.h>
#include <ros.h>
#include <std_msgs/Float32.h>
#include <std_msgs/UInt8.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/Joy.h>
#include "../rtsa_config.h"

/**
 * @file ros_interface.h
 * @brief ROS communication interface for Arduino GIGA R1 as ROS device
 * 
 * Implements rosserial communication to integrate Arduino as a ROS node
 * that publishes vehicle status/sensors and subscribes to autonomous commands.
 */

namespace rtsa {
namespace ros_comm {

// ==============================================================================
// CUSTOM ROS MESSAGE STRUCTURES
// ==============================================================================

/**
 * @brief Vehicle status message structure
 */
struct VehicleStatusMsg {
  uint8_t current_mode;        // 0=ESTOP, 1=MANUAL, 2=REMOTE, 3=AUTO
  uint8_t clutch_state;        // 0=DISENGAGED, 1=ENGAGED  
  bool emergency_stop_active;
  bool calibration_active;
  float throttle_percent;      // 0.0 to 100.0
  float steering_angle;        // -45.0 to +45.0 degrees
  int motor_current_speed;     // Current servo microseconds
  int motor_target_speed;      // Target servo microseconds
  int steering_position;       // Current steering servo position
  int steering_pot_value;      // Raw ADC from steering potentiometer
  uint32_t uptime_ms;         // System uptime
  char error_message[64];      // Current error string
};

/**
 * @brief RC input message structure  
 */
struct RCInputMsg {
  uint16_t throttle_us;        // RC throttle PWM microseconds
  uint16_t steering_us;        // RC steering PWM microseconds  
  uint16_t estop_us;          // RC emergency stop PWM microseconds
  bool signal_valid;          // True if RC signals are valid
  bool timeout_detected;      // True if RC signal timeout
};

// ==============================================================================
// ROS INTERFACE CLASS
// ==============================================================================

/**
 * @brief ROS communication interface for Arduino integration
 * 
 * Manages rosserial communication, publishing vehicle data and
 * receiving autonomous commands from ROS cluster.
 */
class RosInterface {
private:
  ros::NodeHandle nh_;
  
  // Publishers (Arduino → ROS cluster)
  std_msgs::UInt8 mode_msg_;
  ros::Publisher mode_pub_;
  
  std_msgs::Bool estop_msg_;  
  ros::Publisher estop_pub_;
  
  sensor_msgs::Joy rc_msg_;
  ros::Publisher rc_pub_;
  
  std_msgs::Float32 throttle_msg_;
  ros::Publisher throttle_pub_;
  
  std_msgs::Float32 steering_msg_;
  ros::Publisher steering_pub_;
  
  // Subscribers (ROS cluster → Arduino)
  ros::Subscriber<geometry_msgs::Twist> cmd_vel_sub_;
  ros::Subscriber<std_msgs::UInt8> mode_override_sub_;
  ros::Subscriber<std_msgs::Bool> estop_override_sub_;
  
  // Communication state
  bool ros_connected_;
  unsigned long last_heartbeat_;
  unsigned long last_command_time_;
  bool autonomous_commands_valid_;
  
  // Latest autonomous commands
  float autonomous_throttle_;
  float autonomous_steering_;

public:
  RosInterface() :
    mode_pub_("vehicle_mode", &mode_msg_),
    estop_pub_("emergency_stop", &estop_msg_),  
    rc_pub_("rc_input", &rc_msg_),
    throttle_pub_("throttle_feedback", &throttle_msg_),
    steering_pub_("steering_feedback", &steering_msg_),
    cmd_vel_sub_("cmd_vel", &autonomousCommandCallback),
    mode_override_sub_("mode_override", &modeOverrideCallback),
    estop_override_sub_("emergency_stop_override", &estopOverrideCallback),
    ros_connected_(false),
    last_heartbeat_(0),
    last_command_time_(0),
    autonomous_commands_valid_(false),
    autonomous_throttle_(0.0),
    autonomous_steering_(0.0) {}

  /**
   * @brief Initialize ROS interface
   * @return true if initialization successful
   */
  bool initialize() {
    // Initialize rosserial
    nh_.initNode();
    
    // Setup publishers
    nh_.advertise(mode_pub_);
    nh_.advertise(estop_pub_);
    nh_.advertise(rc_pub_);
    nh_.advertise(throttle_pub_);
    nh_.advertise(steering_pub_);
    
    // Setup subscribers
    nh_.subscribe(cmd_vel_sub_);
    nh_.subscribe(mode_override_sub_);
    nh_.subscribe(estop_override_sub_);
    
    Serial.println("ROS Interface: Initialized");
    return true;
  }

  /**
   * @brief Update ROS communication (call in main loop)
   */
  void update() {
    // Handle ROS communication
    nh_.spinOnce();
    
    // Check connection status
    updateConnectionStatus();
    
    // Validate autonomous commands timeout
    checkCommandTimeout();
  }

  /**
   * @brief Publish current vehicle status to ROS
   */
  void publishVehicleStatus(const mode::ModeController& mode_ctrl,
                           const estop::SafetyStateManager& safety_mgr,
                           const drive::MotorController& motor_ctrl,
                           const servo::SteeringController& steering_ctrl) {
    
    // Publish current mode
    mode_msg_.data = static_cast<uint8_t>(mode_ctrl.getCurrentMode());
    mode_pub_.publish(&mode_msg_);
    
    // Publish emergency stop status
    estop_msg_.data = safety_mgr.isEmergencyStopActive();
    estop_pub_.publish(&estop_msg_);
    
    // Publish throttle feedback
    throttle_msg_.data = static_cast<float>(motor_ctrl.getCurrentSpeed() - 90) / 60.0 * 100.0; // Convert to percent
    throttle_pub_.publish(&throttle_msg_);
    
    // Publish steering feedback  
    steering_msg_.data = steering_ctrl.getCurrentAngle();
    steering_pub_.publish(&steering_msg_);
  }

  /**
   * @brief Publish RC input data to ROS
   */
  void publishRCInput(unsigned long throttle_us, unsigned long steering_us, 
                     unsigned long estop_us, bool signal_valid) {
    
    rc_msg_.axes_length = 3;
    rc_msg_.axes = new float[3];
    
    // Convert PWM to normalized values (-1.0 to 1.0)
    rc_msg_.axes[0] = mapPwmToFloat(throttle_us, 1000, 2000);  // Throttle
    rc_msg_.axes[1] = mapPwmToFloat(steering_us, 1000, 2000);  // Steering  
    rc_msg_.axes[2] = mapPwmToFloat(estop_us, 1000, 2000);     // E-stop
    
    rc_msg_.buttons_length = 1;
    rc_msg_.buttons = new int32_t[1];
    rc_msg_.buttons[0] = signal_valid ? 1 : 0;
    
    rc_pub_.publish(&rc_msg_);
    
    delete[] rc_msg_.axes;
    delete[] rc_msg_.buttons;
  }

  /**
   * @brief Get autonomous command values
   * @param throttle_percent Output throttle percentage (0-100)
   * @param steering_angle Output steering angle (-45 to +45 degrees)  
   * @return true if commands are valid and recent
   */
  bool getAutonomousCommands(float& throttle_percent, float& steering_angle) {
    if (autonomous_commands_valid_) {
      throttle_percent = autonomous_throttle_;
      steering_angle = autonomous_steering_;
      return true;
    }
    return false;
  }

  /**
   * @brief Check if ROS is connected
   * @return true if ROS connection is active
   */
  bool isConnected() const {
    return ros_connected_;
  }

private:
  /**
   * @brief Callback for autonomous velocity commands
   */
  static void autonomousCommandCallback(const geometry_msgs::Twist& cmd) {
    // This would be implemented as a member function in practice
    // Store commands for autonomous mode processing
    autonomous_throttle_ = cmd.linear.x * 100.0;     // 0-1 to 0-100%
    autonomous_steering_ = cmd.angular.z * 45.0;     // -1 to 1 → -45° to +45°
    
    last_command_time_ = millis();
    autonomous_commands_valid_ = true;
  }

  /**
   * @brief Callback for mode override commands from ROS
   */
  static void modeOverrideCallback(const std_msgs::UInt8& mode_cmd) {
    // ROS can request mode changes (for testing/override)
    // This would integrate with your mode controller
    Serial.print("ROS Mode Override Request: ");
    Serial.println(mode_cmd.data);
  }

  /**
   * @brief Callback for emergency stop override from ROS
   */  
  static void estopOverrideCallback(const std_msgs::Bool& estop_cmd) {
    if (estop_cmd.data) {
      Serial.println("ROS Emergency Stop Activated!");
      // Trigger emergency stop through safety manager
    }
  }

  void updateConnectionStatus() {
    ros_connected_ = nh_.connected();
    
    if (ros_connected_) {
      last_heartbeat_ = millis();
    }
  }

  void checkCommandTimeout() {
    unsigned long current_time = millis();
    
    // Invalidate autonomous commands after timeout
    if (current_time - last_command_time_ > timing::TIMEOUT_DURATION_MS) {
      autonomous_commands_valid_ = false;
    }
  }

  float mapPwmToFloat(unsigned long pwm_us, int min_us, int max_us) {
    if (pwm_us == 0) return 0.0;  // No signal
    
    float normalized = (float)(pwm_us - min_us) / (max_us - min_us);
    return constrain(normalized * 2.0 - 1.0, -1.0, 1.0);  // Map to -1.0 to 1.0
  }

  // Static members for callbacks (rosserial limitation)
  static float autonomous_throttle_;
  static float autonomous_steering_;
  static unsigned long last_command_time_;
  static bool autonomous_commands_valid_;
};

// Static member definitions
float RosInterface::autonomous_throttle_ = 0.0;
float RosInterface::autonomous_steering_ = 0.0;
unsigned long RosInterface::last_command_time_ = 0;
bool RosInterface::autonomous_commands_valid_ = false;

} // namespace ros_comm
} // namespace rtsa

#endif // RTSA_ROS_INTERFACE_H