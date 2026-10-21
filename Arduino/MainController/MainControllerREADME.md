
# Back Motor/"Main" Controller

## Usage & main.cpp

The MainController PlatformIO project describes the back Arduino UNO R3 used for receiving most external inputs used by the RTSA2 vehicle. Due to signal outputs often using PWM, it has been used as a standard to communicate between the MainController Arduino and its associated outputs.

Defined in main.cpp are the main hardware reference used by all sub mode handlers, declarations for each individual handler and a pointer/enum used to track the currently active mode. The `requested mode` is currently read from a switch on the Futaba PCMG3 RC controller. Similarly, the `Emergency Stop` signal is read from a switch on the same controller.

If a handler is modified (removed, added, etc.) it should be modified in all functions that use them, including `clearAllEstops()`, `activateAllEstops()` and `handlerForMode(ControlMode mode)`. It is also required to modify the `ControlMode` enum, as well as modifying the signal range to read for a given ControlMode in `readRequestedMode()`. As it stands, the current RC controller (Futaba PCMG3) has 3 signal ranges for the input it is using for delegating mode. If more are added, this will likely need to be changed or a separate HMI[^1] will need to be used.

## Handlers & Control Flow

Different from some Arduino projects, RTSA2 uses classes that inherit from a general base class/interface following an *"is-a"* relationship. These are denoted as **Handlers**. These Handlers denote the control flow of different "modes" that the vehicle is intended to operate in, and assigns the behavior of methods that are called from `main.cpp` (practically the central `.ino`) of the specific Arduino it represents.

Using an *is-a* relationship allows to decouple individual behavior while maintaing shared functionality that is expected from each Handler. In this way, they can be referenced directly within `main.cpp` as a pointer to a `Handler` object, calling the shared behavior that each handler is expected to implement.

### Hardware Reference

Each Handler that is declared in `main.cpp` are explicitly constructed using the same `HardwareManager` reference. This is an intentional decision that enables all pin and servo outputs to reference the same objects, and prevents multiple servos from being attached to the same output pin, which may potentially cause some behaviors to not function based on which servo was called "first" if they were not shared. 

Because of this, any time that shared outputs are written to via the back motor Arduino, they should directly interface with the passed-in `hardwareManager` object in their constructor.

#### Adding Inputs/Outputs:

It's important to note that, except for interrupts, any and all **shared** inputs/outputs (e.g. driving, braking, etc.) are described within `HardwareManager.cpp`'s `init()` function. Therefore, when adding I/O that will interface with the back motor Arduino on all of its Handlers, add them within the `init()` function. Similarly, **shared Servos** should be attached within the `attachServos()` function. These functions are called from within `setup()` of `main.cpp`. It is common practice to declare the pins used for an I/O **used specifically on the back motor Arduino** within `../shared_libs/include/HandlerConstants.h` for readability purposes. 

Ensure that `initialized` is only set to true after all I/O has been properly configured to prevent invalid `loop()` cycles in `main.cpp`.

### Shared Handler Behavior

Some Handler behavior is outlined directly in `Handler.h` and `Handler.cpp`, however some functions are intentionally not directly defined to allow for custom implementation based on the mode that they reference. 

For example, all Handlers are expected to call `handle()`, a function that is not directly declared, but used as a listener for `main.cpp`'s `loop()` cycle. This effectively serves as callback that will be called every loop that a given mode's Handler is active, allowing it to read inputs, update internal state and update outputs based on system state. The shared behavior of updating outputs is often called via:

```c++
void Handler::updateMotors(unsigned long steerPwm, unsigned long drivePwm, unsigned long time) {
  if (time - lastMotorUpdate < RAMP_DELAY) return;

  lastMotorUpdate = time;
  hardware.sendSteer(steerPwm);
  hardware.sendDrive(drivePwm);
}
```

Directly updating the rear motor, and sending information to the front motor based on decisions made in `handle()`.

However, as described previously, `handle()` differs from Handler to Handler. e.g.:

```c++
//ManualHandler
void ManualHandler::handle() {
    if (emergencyStopped) return;

    unsigned long now = millis();

    pedal = findPedal();
    int pedalNormalized = mapToClamped(pedal, PEDAL_LOW_RANGE, PEDAL_HIGH_RANGE, ZERO, NORMALIZED_POS);
    drive = mapToClamped(pedalNormalized, ZERO, NORMALIZED_POS, SERVO_AWAIT, SERVO_HIGH);

    //Send low signal to steering motor when in manual mode to prevent steering motor from trying to turn
    updateMotors(SERVO_OFF, drive, now);  
}
```
```c++
//RemoteHandler
void RemoteHandler::handle() {
    if (emergencyStopped) return sendSafeOutputs();

    unsigned long now = millis();

    steering = getSteering(); 
    throttle = getThrottle();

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

    //Driving Topic
    throttleFiltered = holdFilter(throttle, throttleFiltered, RC_HOLD_THRES);
    drive = throttleFiltered;

    updateMotors(steeringFiltered, drive, now);
}
```

While the structure of the control flow is effectively the same, some parts differ, such as `RemoteHandler` "sending safe outputs" if the vehicle is emergency stopped, or `ManualHandler` sending a **SERVO_OFF** signal in `updateMotors()`, due to not wanting to activate the steering motor while in this mode.

### handle() General Control Flow

The `Handler::handle()` control flow should follow a general rule of thumb:

1. Return early from the `handle()` function if an `Emergency Stop` is in effect. If necessary, also send safe outputs (e.g. the vehicle is not directly operator-controlled).
2. Assign the loop iteration's current time via `millis()` to be used in `updateMotors()` later.
3. Read in necessary values for drive/steering. This will vary from handler to handler. For example, `RemoteHandler` reads from the non-blocking signal functions:
```c++
void RemoteHandler::handle() {
    ...

    steering = getSteering(); 
    throttle = getThrottle();
    ...
}
```
4. Return early/active `Emergency Stop` in case any signals are outside of the expected/intended range. For example, `RemoteHandler` will initiate an `Emergency Stop` if a valid signal is not received for `TIMEOUT_MS` milliseconds:
```c++
void RemoteHandler::handle() {
    ...
    unsigned long now = millis();

    steering = getSteering(); 
    throttle = getThrottle();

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

## Blocking vs. Non-blocking Signals (Interrupts vs. pulseIn())

There exists two different synchronous types of signal reads, *blocking* and *non-blocking*. 

### Blocking Signal Reading
*Blocking* signal reading is an easily setup signal reading method, however acts as a synchronous/polling method. This means that all other parts of the software that would execute sequentially following a *blocking* signal read would not execute until the signal is read. Methods such as `pulseIn()` in Arduino represent a *blocking* signal read, as the software will **continuously loop** on a `pulseIn(pin, timeout)` call until it completes or the timeout is reached. Similarly, it will only read the first value read in, meaning that an extended signal loses some of its data. For this reason, *blocking* signal reads are not preferred in complicated integrated systems as it pauses the entire control flow until the timeout is reached or the signal is read.

### Non-blocking Signal Reading
*Non-blocking* signal reading requires additional setup, but acts as an asynchronous/event-driven method. This ensures that sequential processes that follow a *non-blocking* signal continue to execute despite the read signal's state. This signal reading procedure also captures minute changes in signals, quickly adapting the read value in response.  In some cases, this would cause concurrency issues that may mutate the state of calculated values in methods/functions, returning incorrect calculations. By building in a system that stops signal writes at the point that a signal is read, assigns them to a separate value, then re-enables signal writes, this issue can be avoided. 

In Arduino, we use `interrupts` to create these *non-blocking* signal reads. By creating two external values that are assigned as `volatile` (changing during function state), the `width` and `start` of a pulse can be measured such as in the following ISR[^2]:
```c++
volatile unsigned int pulseStart = 0;
volatile unsigned int pulseWidth = 0;
int PIN_NUM = 2;
void pulseISR() {
    unsigned long now = micros();
    if (digitalRead(PIN_NUM) == HIGH) {
        pulseStart = now;
    } else {
        pulseWidth = now - pulseStart;
    }
}
```

Using this callback, we assign an interrupt to the pin within `setup()`:
```c++
volatile unsigned int pulseStart = 0;
volatile unsigned int pulseWidth = 0;
int PIN_NUM = 2;

void setup() {
    pinMode(PIN_NUM, INPUT);
     // Assigns an interrupt to apply the pulseISR() callback whenever pin 2 changes.
    attachInterrupt(digitalPinToInterrupt(PIN_NUM), pulseISR, CHANGE);
}

void pulseISR();...
```

And to read the value, we assign it safely within a function/loop to a separate "temporary" variable using `noInterrupts()` and `interrupts()` to quickly disable writing to the value, read the value, and then re-enable writing to it.:
```c++
volatile unsigned int pulseStart = 0;
volatile unsigned int pulseWidth = 0;
int PIN_NUM = 2;

void setup(); ...
void pulseISR();...

unsigned long readPulse() {
    unsigned long safePulseWidth = 0;

    noInterrupts(); //disable writing for a split second
    safePulseWidth = pulseWidth; //read the value into the temporary value
    interrupts(); //re-enable writing to the volatile value

    return safePulseWidth;
}
```

### Application

While *blocking* signal reads can be ideal for smaller projects reading from 1-2 signals, *non-blocking* reads allow for **consistent, asynchronous behavior** and prevents the system from stalling due to attempting to read inputs. It therefore allows the integrated system to continue operation despite reading from multiple inputs at once, reacting much faster to external stimuli.

Some examples of thisc an be seen in `RemoteHandler`, where *non-blocking* `interrupts` are used to quickly read from RC inputs while continuously sending steering information to the front steering controller and driving information to the back motor controller.

[^1]: Human Machine Interface, how a system interacts with human inputs
[^2]: Interrupt Service Routine, a callback function used to represent the "assignment" of a volatile pulse relative to when a condition is met (e.g. the falling edge is recorded).