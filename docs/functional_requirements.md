Reference: [26506 - TDP2: Intermediate](https://docs.google.com/document/d/1RUomyzO4hofjip4e9g4CHD2sSDbKHZAgitv54k0obIE/edit?tab=t.0#heading=h.ojfrrkum03pw)

## 2.3 Functional Requirements
The functional requirements below outline the scope and objectives of the RTSA2 system. They were derived from the needs of the project sponsor, the SIE Department, and of SARSEF, as the organizer of the Racing the Sun event.

### Operational Modes 
- 4.1.1 The system shall provide a manual mode of operation.
- 4.1.2 The system shall provide a remote mode of operation.
- 4.1.3 The system shall provide an autonomous mode of operation.
- 4.1.4 The system shall allow selection of operating mode via the control panel.
- 4.1.5 The system shall display the currently active operating mode on the control panel.

### Manual Mode 
- 4.1.6 The system shall allow steering control via a steering interface in manual mode.
- 4.1.7 The system shall allow propulsion control via an accelerator interface in manual mode.
- 4.1.8 The system shall allow braking control via a brake interface in manual mode.
- 4.1.9 The system shall disable autonomous control functions while in manual mode.

### Remote Mode 
- 4.1.10 The system shall receive wireless control commands from a remote-control device in remote mode.
- 4.1.11 The system shall interpret remote steering commands in remote mode.
- 4.1.12 The system shall interpret remote propulsion commands in remote mode.
- 4.1.13 The system shall interpret remote braking commands in remote mode.
- 4.1.14 The system shall initiate an emergency stop if communication with the remote-control device is lost for a defined duration.
- 4.1.15 The system shall disable autonomous control functions while in remote mode.

### Autonomous Mode 
- 4.1.16 The system shall process lidar data for obstacle detection in autonomous mode.
- 4.1.17 The system shall process camera image data for navigation in autonomous mode.
- 4.1.18 The system shall validate sensor data before path generation.
- 4.1.19 The system shall generate a navigable path based on validated sensor data.
- 4.1.20 The system shall control steering autonomously while following a generated path.
- 4.1.21 The system shall control propulsion autonomously while following a generated path.
- 4.1.22 The system shall control braking autonomously while following a generated path.
- 4.1.23 The system shall initiate an emergency stop if a valid path cannot be generated.
- 4.1.24 The system shall initiate an emergency stop if sensor data fails validation checks.

### Emergency Stop Function 
- 4.1.25 The system shall provide a physical emergency stop mechanism accessible to users.
- 4.1.26 The system shall immediately disable propulsion when the emergency stop is activated.
- 4.1.27 The system shall apply braking when the emergency stop is activated.
- 4.1.28 The system shall enter a defined emergency stop state upon activation.
- 4.1.29 The system shall display emergency stop status on the control panel.
- 4.1.30 The system shall allow reset from the emergency stop state via the control panel without requiring a power cycle.

### Power System Function 
- 4.1.31 The system shall utilize a rechargeable onboard battery as its primary power source.
- 4.1.32 The system shall incorporate onboard solar panels for battery charging.
- 4.1.33 The system shall charge the battery during operation when solar energy is available.
- 4.1.34 The system shall operate when solar input is unavailable.

### Warning and Indication Functions
- 4.1.35 The system shall include warning lights visible 360 degrees in the horizontal plane.
- 4.1.36 The system shall provide warning light visibility from 0 to 90 degrees elevation relative to the vehicle horizon.
- 4.1.37 The system shall indicate manual mode using warning light signaling.
- 4.1.38 The system shall indicate remote mode using warning light signaling.
- 4.1.39 The system shall indicate autonomous mode using warning light signaling.
- 4.1.40 The system shall indicate the emergency stop state using warning light signaling.

### User Interface Functions 
- 4.1.41 The system shall provide a control panel visible to the onboard user.
- 4.1.42 The system shall allow system power on via the control panel.
- 4.1.43 The system shall allow system power off via the control panel.
- 4.1.44 The system shall display sensor status information on the control panel.
- 4.1.45 The system shall display control system status information on the control panel.
- 4.1.46 The system shall display fault and error conditions on the control panel.

### Data Logging Functions 
- 4.1.47 The system shall record sensor data during operation.
- 4.1.48 The system shall record control input data during operation.
- 4.1.49 The system shall record calibration data during operation.
- 4.1.50 The system shall record fault and error data during operation.
- 4.1.51 The system shall store recorded data for post-operation retrieval.

### Operational Context
- 4.1.52 The system shall operate on closed-course competition tracks.
- 4.1.53 The system shall support operation with one onboard human occupant.
- 4.1.54 The system shall allow operation without an onboard human occupant.
- 4.1.55 The system shall be operable by high school students under supervision.
- 4.1.56 The system shall provide operational feedback understandable to high school-level users.
