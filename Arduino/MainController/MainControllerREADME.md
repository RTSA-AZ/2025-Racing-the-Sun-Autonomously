i
# Back Motor/"Main" Controller

## I/O Configuration



## Usage & main.cpp

The MainController PlatformIO project describes the back Arduino UNO R3 used for receiving most external inputs used by the RTSA2 vehicle. Due to signal outputs often using PWM, it was previously used as a standard range to communicate between the MainController Arduino and its associated outputs. However, intercommunication between the components of RTSA2 have begun conversion to I2C due to its reliability in sending up-to-date signals. Therefore, the signal ranges may still reflect PWM (1100-1900) ranges despite using I2C in some cases. 

Defined in main.cpp are the main hardware reference used by all sub mode handlers, declarations for each individual handler and a pointer/enum used to track the currently active mode. The `requested mode` is currently read from a receiver connected wirelessly to the Futaba PCMG3 RC controller. Similarly, the `Emergency Stop` signal is read from a receiver listening to the same controller. This receiver sends signals within a PWM range (1100-1900, referred to as `SERVO_LOW`-`SERVO_HIGH` in [HandlerConstants](../shared_libs/include/HandlerConstants.h)) which is received by the MainController Arduino.  

## Handlers & Control Flow

Different from some Arduino projects, RTSA2 uses classes that inherit from a general base class/interface following an *"is-a"* relationship. These are denoted as **Handlers**. These Handlers denote the control flow of different "modes" that the vehicle is intended to operate in, and assigns the behavior of methods that are called from `main.cpp` (practically the central `.ino`) of the specific Arduino it represents.

Using an *is-a* relationship allows to decouple individual behavior while maintaing shared functionality that is expected from each Handler. In this way, they can be referenced directly within `main.cpp` as a pointer to a [Handler](./src/main.cpp#L23) object, calling the shared behavior that each handler is expected to implement.

If a handler is modified (removed, added, etc.) it should be modified in all functions that use them, including [clearAllEStops()](./src/main.cpp#L62), [activateAllEStops()](./src/main.cpp#L69) and [handlerForMode(ControlMode mode)](../MainController/src/main.cpp#L47). It is also required to modify the [ControlMode enum](./src/main.cpp#L8), the signal range to read for a given ControlMode in [readRequestedMode()](./src/main.cpp#L30) and the [handlers array in setup()](../MainController/src/main.cpp#L89). As it stands, the current RC controller (Futaba PCMG3) has 3 signal ranges for the input it is using for delegating mode. If more are added, this will likely need to be changed or a separate HMI[^1] will need to be used. These are connected to Pin 5 (`MODE_SELECT_PIN`) on the Main Controller Arduino.

### Hardware Reference

Each Handler that is declared in `main.cpp` are explicitly constructed using the same [HardwareManager](./include/HardwareManager.h) reference. This is an intentional decision that enables all pin, servo and wire outputs to reference the same objects and prevents multiple servos from being attached to the same output pin. Without this, servos "owned" by different classes attached to the same pins would cause servo behaviors to not function based on which servo was called "first."

Because of this, any time that shared outputs are written to via the back motor Arduino, they should directly interface with the passed-in [hardwareManager reference object](./src/main.cpp#L22) in their constructor.

#### Adding Inputs/Outputs:

It's important to note that, except for interrupts, any and all **shared** inputs/outputs (e.g. driving, braking, etc.) are described within `HardwareManager.cpp`'s `init()` function. Therefore, when adding I/O that will interface with the back motor Arduino on all of its Handlers, add them within the `init()` function. Similarly, **shared Servos** should be attached within the `attachServos()` function. These functions are called from within `setup()` of `main.cpp`. It is common practice to declare the pins used for an I/O **used specifically on the back motor Arduino** within [HandlerConstants](../shared_libs/include/HandlerConstants.h) for readability purposes. 

**Note**: Ensure that `initialized` is only set to true after all I/O has been properly configured to prevent invalid `loop()` cycles in `main.cpp`.

### Shared Handler Behavior

Some Handler behavior is outlined directly in `Handler.h` and `Handler.cpp`, however some functions are intentionally not directly defined to allow for custom implementation based on the mode that they reference. 

For example, all Handlers are expected to call `handle()`, a function that is not directly declared, but used as a listener for `main.cpp`'s `loop()` cycle. This effectively serves as callback that will be called every loop that a given mode's Handler is active, allowing it to read inputs, update internal state and update outputs based on system state. The shared behavior of updating outputs is often called via:

```c++
void Handler::updateMotors(unsigned long steerPwm, unsigned long drivePwm, unsigned long time) {
  //if (time - lastMotorUpdate < RAMP_DELAY) return;

  lastMotorUpdate = time;
  hardware.sendSteer(steerPwm);
  hardware.sendDrive(drivePwm);
}
```

Directly updating the rear motor, and sending information to the front motor based on decisions made in `handle()`. As of current, the ramping delay is not used, as most of our signals have been converted to I2C from PWM, allowing for direct updates.

However, as described previously, `handle()` differs from Handler to Handler. e.g.:

**[ManualHandler](./src/ManualHandler.cpp#L32)**
```c++
void ManualHandler::handle() {
    unsigned long now = millis();
    if (emergencyStopped) return onEmergencyStop(now);
    hardware.setLightColor(LightColor::OFF);

    pedal = findPedal();
    drive = mapToClamped(pedal, PEDAL_LOW_RANGE, PEDAL_HIGH_RANGE, SERVO_AWAIT, SERVO_HIGH);
   
    hardware.setLCDText(
        (String("Drive: ") + String(drive)).c_str(),
        (String("Turn: ") + String(SERVO_OFF)).c_str()
    );
    updateMotors(SERVO_OFF, drive, now);  
}
```

**[RemoteHandler](./src/RemoteHandler.cpp#L64)**
```c++
void RemoteHandler::handle() {
    unsigned long now = millis();
    if (emergencyStopped) return onEmergencyStop(now);

    hardware.setLightColor(LightColor::YELLOW);
    
    int steering = hardware.getSteering(); 
    int throttle = hardware.getThrottle();

    signal = checkSignal(throttle, steering);
    if (!signal) {
        if ((lastSignal != 0 && now - lastSignal > TIMEOUT_MS)) {
            emergencyStopped = true;
        }
       
        return;
    }
    lastSignal = now;

    //Steering Topic
    //@see SteerController
    steeringFiltered = filterSteering(steering, steeringFiltered);
    int quadraticSteer = convertToQuadratic(steeringFiltered);
    
    //Driving Topic
    throttleFiltered = holdFilter(throttle, throttleFiltered, RC_HOLD_THRES);
    drive = throttleFiltered;

    hardware.setLCDText(
        (String("RSteer: ") + String(steeringFiltered)).c_str(),
        (String("Quad: ") + String(quadraticSteer)).c_str()
    );
    
    updateMotors(quadraticSteer, drive, now);
}
```

**[AutonomousHandler](./src/AutonomousHandler.cpp#L)**
```c++
void AutonomousHandler::handle() {
    unsigned long now = millis();
    if (emergencyStopped) return onEmergencyStop(now);

    //Light Color
    hardware.setLightColor(LightColor::GREEN);

    int newSteering;
    if (readSteeringFromSerial(newSteering)) jetsonSteer = newSteering;
    //Compared to other handlers, the steering value is -400..400 with 0 being the center, the raw value read from the Jetson
    if (jetsonSteer > AUTONOMOUS_STEERING_OFF) return onEmergencyStop(now);

    //steering reversed in autonomous mode for some reason, so use -steering
    int steerNorm = mapToClamped(-jetsonSteer, AUTONOMOUS_STEERING_LOW, AUTONOMOUS_STEERING_HIGH, NORMALIZED_NEG, NORMALIZED_POS);
    int correctedSteering = clamp(K_STEER * steerNorm, NORMALIZED_NEG, NORMALIZED_POS);
    unsigned long steerPwm = mapToClamped(correctedSteering, NORMALIZED_NEG, NORMALIZED_POS, SERVO_LOW, SERVO_HIGH);

    int pedalVal = findPedalTemp();
    int throttleVal = hardware.getThrottle();
    unsigned long drivePwm = pedalVal <= PEDAL_LOW_RANGE + 50
        ? throttleVal
        : mapToClamped(pedalVal, PEDAL_LOW_RANGE, PEDAL_HIGH_RANGE, SERVO_AWAIT, SERVO_HIGH);

    hardware.setLCDText(
        (String("Auto: ") + String(jetsonSteer) + String(" - Jetson")).c_str(),
        (String("CSteer: ") + String(steerPwm) + String("us")).c_str()
    );
    updateMotors(steerPwm, drivePwm, now);
}
```

While the structure of the control flow is effectively the same, some parts differ, such as `RemoteHandler` "sending safe outputs" if the vehicle is emergency stopped, or `ManualHandler` sending a **SERVO_OFF** signal in `updateMotors()`, due to not wanting to activate the steering motor while in this mode, etc.

### handle() General Control Flow

The `Handler::handle()` control flow should follow a general rule of thumb:

1. Assign the loop iteration's current time via `millis()` to be used in later functions/checks.

2. Return early from the `handle()` function if an `Emergency Stop` is in effect. If necessary, also send safe outputs (e.g. the vehicle is not directly operator-controlled). This is often called via the base Handler class' [onEmergencyStop(now) function](./src/Handler.cpp#L30)

3. Read in necessary values for drive/steering. This will vary from handler to handler. For example, `RemoteHandler` reads from the non-blocking signal functions:
```c++
void RemoteHandler::handle() {
    ...

    steering = hardware.getSteering(); 
    throttle = hardware.getThrottle();
    ...
}
```
4. Return early/active `Emergency Stop` in case any signals are outside of the expected/intended range. For example, `RemoteHandler` will initiate an `Emergency Stop` if a valid signal is not received for `TIMEOUT_MS` milliseconds:
```c++
void RemoteHandler::handle() {
    ...
    unsigned long now = millis();
    ...
    
    steering = hardware.getSteering(); 
    throttle = hardware.getThrottle();

    signal = checkSignal(throttle, steering);
    if (!signal) {
        if ((lastSignal != 0 && now - lastSignal > TIMEOUT_MS)) {
            emergencyStopped = true;
        }
       
        return;
    }
    lastSignal = now;
    ...
}
```
5. Map any and all signals from their raw input range to the desired output signal range. For example, `ManualHandler` maps from the pedal's input range (170-640) to PWM (1500 - 1900):
```c++
void ManualHandler::handle() {
    ...
    pedal = findPedal();
    drive = mapToClamped(pedal, PEDAL_LOW_RANGE, PEDAL_HIGH_RANGE, SERVO_AWAIT, SERVO_HIGH);
    ...
}
```
6. Send the mapped output signals to outputs (usually via `Handler::updateMotors(steerPwm, drivePwm, time)`).


## Brake Actuator Setup

via [Pololu USB Motor Controller User's Guide](https://www.pololu.com/docs/0J38/all)

The brake actuator used on the RTSA-2 vehicle is controlled by a [Pololu Jrk 21v3 Motor Controller](https://www.pololu.com/product/1392). The following will detail the setup process used for this type of motor controller. To begin setup, you will need the [jrk configuration software](https://www.pololu.com/docs/0J38/all#3) (requires Windows).

This controller has three primary input options: **serial**, **analog voltage** and **pulse width**. RTSA-2 uses PWM (pulse width) signals to send/receive information between most of its I/O, so this section will cover the setup scenario for this case, however the ideas for calibration/setup are the same regardless of communication method.

### Jrk Setup Steps

1. Dismount the brake actuator/motor that the Jrk motor controller is connected to, in order to prevent breakage of parts while configuring. Ensure that the motor/brake actuator is connected to the Jrk motor controller for proper setup measurements.

2. Open the Jrk configuration software and connect to the Jrk motor controller's serial port via USB to your computer. The configuration software should automatically update the `Connected to: ` area when the device is connected.

    Note that the configuration software is made up of three primary sections in its default tab (`Input`): **input mode**, **scaling** and **manual target setting**.

    In the **Manual Target Setting** section:

    It is recommended to experiment with the **Manual set target** option to determine the signal strength that will be necessary to fully actuate (but not over-extend) the brake actuator. Note that the value `4095` refers to a fully-extended actuation and `0` refers to no actuation. It is recommended to not fully extend the actuator while connected to the brake. To send this value to the motor controller, select `Run Motor` at the bottom of the configuration tool.

    Take measurements at which values used in the configuration utility are desirable for usage. In RTSA-2, this was done by setting the brake actuator to a value while connected to the brake and testing the degree to which the back wheel's movement was limited.

3. If using a serial input method, this step may be skipped. In the **scaling** section:

    This section allows to *map* input signals to the output (0-4095) target of the motor controller. The `Minimum` zone refers to the lower range `set target` value and input signal value, and vice versa for the `Maximum` zone. The `Neutral` zone refers to a "middle" value for each, such as if the motor controller needs to be in a partial state during a non-active signal period.

    Using the `Learn...` option the input range can be automatically determined using the input used for signalling. The process will prompt to set the input to the extremes to determine signals and automatically provide a signal range of the input. For example, setting the switch of the RC controller and sending it to the motor controller using its receiver.

4. If using a serial connection, this step can be skipped, as a serial connection sends an `absolute target` value to set the motor controller to. Set the `target` value range in `scaling` to the range determined in `Step 2`. If a neutral position is not required, set the `Minimum` and `Neutral` values to the same (usually 0).

5. On the configuration tool, select `Apply Settings to Device` to ensure the motor controller has the new settings when disconnected.

## Back Motor Controller Setup



[^1]: Human Machine Interface, how a system interacts with human inputs