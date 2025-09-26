# Racing The Sun Autonomously (RTSA) - User Defined Library

## Overview

This User Defined Library (UDL) provides a modular, ROS-compatible architecture for the RTSA autonomous racing system. The library is organized into logical components for maintainability and future integration with ROS.

## Architecture

The library follows a layered architecture:
- **Configuration Layer**: System-wide constants and parameters (`rtsa_config.h`)
- **Input Layer**: Signal processing and validation (`inputs/`)
- **Output Layer**: Actuator control and hardware interfaces (`outputs/`)
- **Control Layer**: Safety systems and operation modes (`control/`)

## Organization

### Configuration (`rtsa_config.h`)
- System-wide constants and parameters
- Pin definitions and hardware configuration
- Signal ranges and timing parameters
- System state enumerations
- ROS-compatible parameter structure

### Inputs (`inputs/`)

#### `receiver.h`
- RC receiver signal reading and validation
- PWM signal processing functions
- Signal timeout detection and monitoring
- Communication health checking
- **Key Classes**: `SignalMonitor`

#### `throttle.h`
- Throttle signal interpretation and mapping
- Drive command generation
- Startup safety validation
- Signal range processing
- **Key Classes**: `ThrottleProcessor`

### Outputs (`outputs/`)

#### `drive.h`
- Motor control for Sabertooth 2x25 V2 driver
- Smooth ramping and acceleration control
- Emergency stop procedures
- Dual motor coordination
- **Key Classes**: `MotorController`

#### `servo.h`
- Steering servo control and position management
- RC and autonomous steering modes
- Position validation and safety limits
- Smooth steering transitions
- **Key Classes**: `SteeringController`

### Control (`control/`)

#### `estop.h`
- Comprehensive emergency stop system
- Multiple safety condition monitoring
- Timeout and signal loss detection
- System lockout and error recovery
- **Key Classes**: `SafetyStateManager`

#### `mode.h`
- Operation mode management (Manual/Autonomous)
- Safe mode transitions and validation
- Autonomous system readiness monitoring
- Mixed-mode operation support
- **Key Classes**: `ModeController`

## Usage

### Basic Integration
```cpp
#include "UDL/rtsa_config.h"
#include "UDL/inputs/receiver.h"
#include "UDL/inputs/throttle.h"
#include "UDL/outputs/drive.h"
#include "UDL/control/estop.h"

using namespace rtsa;

// Create system components
throttle::ThrottleProcessor throttle_processor;
drive::MotorController motor_controller;
estop::SafetyStateManager safety_manager;
```

### Component Initialization
```cpp
void setup() {
  // Initialize components
  throttle_processor.initialize();
  motor_controller.initialize();
  safety_manager.initialize();
}
```

### Main Loop Pattern
```cpp
void loop() {
  // Read inputs
  unsigned long throttle_signal = receiver::readThrottleSignal();
  unsigned long estop_signal = receiver::readEstopSignal();
  
  // Update safety first
  safety_manager.update(estop_signal, throttle_signal);
  
  if (!safety_manager.isEmergencyStopActive()) {
    // Normal operation
    throttle_processor.update(throttle_signal, false);
    int desired_speed = throttle_processor.getDesiredSpeed();
    motor_controller.setTargetSpeed(desired_speed);
  } else {
    // Emergency stop
    motor_controller.activateEmergencyStop();
  }
  
  // Update outputs
  motor_controller.update();
}
```

## ROS Compatibility Features

### Namespace Organization
- Consistent namespace hierarchy (`rtsa::inputs::`, `rtsa::outputs::`, etc.)
- Follows ROS package organization patterns
- Enables clean ROS node integration

### Parameter Structure
- Centralized configuration in `rtsa_config.h`
- Compatible with ROS parameter server
- Easy migration to ROS launch files and YAML configs

### Message-like Data Structures
- Enum-based state management
- Structured status reporting
- Compatible with ROS message definitions

### Safety Patterns
- Comprehensive error handling and reporting
- Timeout detection and recovery
- Emergency stop and failsafe mechanisms
- Status monitoring compatible with ROS diagnostics

## Future ROS Integration

This library structure is designed for seamless integration with ROS:

1. **Node Structure**: Each major component can become a ROS node
2. **Parameter Integration**: Configuration constants can be moved to ROS parameters
3. **Message Publishing**: Status information can be published as ROS messages
4. **Service Integration**: Mode switching and control commands can use ROS services
5. **Safety Monitoring**: Emergency stop system integrates with ROS diagnostics

## Example Files

- `RC_Implementation_REV_C.ino`: Complete refactored implementation using UDL
- `RC_Implementation_REV_B.ino`: Original implementation (for reference)

## Dependencies

- Arduino.h (for Arduino environment)
- Servo.h (for PWM servo control)
- Standard C++ libraries

## Hardware Compatibility

- Sabertooth 2x25 V2 motor driver
- Standard RC receivers (PWM output)
- Arduino-compatible microcontrollers
- Standard servo motors for steering

## Safety Features

- Multi-layer emergency stop system
- Signal timeout detection
- Startup safety validation
- Hardware disconnection monitoring
- Controlled motor ramping and stopping
- System lockout for critical errors