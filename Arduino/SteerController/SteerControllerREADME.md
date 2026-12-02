# Front Motor/"Steering" Controller

## Functionality

The SteerController PlatformIO project refers to the frontal Arduino UNO R3 which controls the steering subsystem utilized by the RTSA2 system. This subsystem requires two inputs for functionality, an input PWM signal denoting the steering position to change to and a sensor for reading the position of the front wheels, often a potentiometer or magnetic encoder.

### Magnetic Encoders/I2C

If using any I2C inputs to read 

### Wheel Reading and Calibration

Prior to setting up PID and autonomous control of the wheel on the RTSA2 system, the front wheel sensor's position should be read at the extremes (all the way left/right) and middle wheel positions to properly calibrate the constants that will be used. This is to ensure that the steering motor does not over-steer in a given direction (which could potentially break the assembly) as well as to properly associate the "resting"/no steer command wheel position.

In order to read these values, load a simple program onto the front Arduino, staying connected in order to read the parsed value on the Serial monitor:

**Potentiometer/Analog Reading**:
```c++
    const int POTENTIOMETER_PIN = A0; //Or where your potentiometer is connected to

    void setup() {
        pinMode(POTENTIOMETER_PIN, INPUT);
        Serial.begin(115200);
    }

    void loop() {
        int potPos = analogRead(POTENTIOMETER_PIN);

        Serial.println("%d", potPos);
    }
```

This can be uploaded using the Arduino IDE or modifying main.cpp temporarily for debug purposes. Ensure that the Serial Monitor is enabled when ran to view the output. The values should be changed in `SteeringConstants.h` relative to these steps:

1. Determine the signal range of your potentiometer by manually finding its attachment point and moving it to the extremes (all the way left/all the way right). For the potentiometer attached to the cart currently, this should be 10-bit, or 0-1024.

2. Find the mid-value for the potentiometer reading by dividing the upper-range by 2. (e.g. 1024/2).

3. Place the steering wheel in its middle (resting) position, and set the potentiometer such that it is outputting its mid value on the Serial Monitor.

4. Move the steering wheel (with the potentiometer set) to its left/right extremes. Record the values read on the Serial Monitor to be used as constants in `SteeringConstants.h`.

### Value Filtering

Some potentiometers can have unstable due to age, make, environmental, mounting or other factors that can cause jittery steering motor movements in response. For these cases, it's recommended to use a filtering method to reduce the noise caused by these instabilities.

An example of a simple sample **deadband/threshold filtering** method, we can view `SteerController::filterPot(int newPot, int oldPot)`:

```c++
void SteerController::filterPot(int newPot, int oldPot) {
    if (abs(newPot - oldPot) <= POT_HOLD_THRESHOLD) return oldPot;
    return newPot;
}
```

This runs a sanity check to verify that the change in the potentiometer value is within a deadband range, preventing minute changes (e.g. Δ2, Δ5) from initiating the steering motor to return back to a target position.

Another filtering method can be to apply a **weight system** directly in PID (`SteerController::filterPid(float newPid, float oldPid)`):

```c++
float SteerController::filterPid(float newPid, float oldPid) {
    return PID_FILTER_BETA * oldPId + PID_FILTER_ALPHA * newPid;
}
```

With the constants `PID_FILTER_BETA` and `PID_FILTER_ALPHA`, this weights the new and old values differently to generate the "filtered" value.

This process may not be necessary if changes in the potentiometer/PID calculations do not cause major changes, however may be useful in preventing unnecessary usage of the steering motor if the change is small.

### PID & Tuning

PID, or a "Proportional-Integral-Derivative" controller, is a controller that adapts to changes in a value over a period of time as a feedback mechanism to re-orient to a desired value. PID follows the following formula:

```py
error = target - actual
integral += error * dt # dt = time since last run
derivative = (error - last_error) / dt
PID = KP * error + KI * integral + KD * derivative
```

where KP, KI and KD are constants that determine how heavily each part of the equation affects the PID output.

This algorithm is used in SteeringController to correct the desired steering wheel position relative to the position read by the potentiometer. 

#### Tuning PID

**NOTE:** To properly test constant values, it is recommended to give an input to whatever controller is being used (e.g. RC) and release the input back to neutral, and monitor the behavior around the neutral zone. For RTSA2, this is done by testing in Remote mode.

1. Set all constants to 0 (KP, KI, KD). 

2. Slowly increase KP until an input causes a steady, continuous oscillating loop. This can be visualized on the Serial Plotter in Arduino IDE or reading values using the aforementioned setup program. High KP is okay to start at/use. It is recommended to start at a high KP and reduce it slowly or vice versa (starting at low KP and increasing it slowly).

3. Reduce KP slightly (such that the oscillation is about half as prevalent to its previous value). Increase KI slowly from 0 (e.g. 0.1 at a time) until the system reaches the neutral point smoothly without destabilization.

4. Increase derivative slowly to reduce overshooting/smoothing out rapid changes (e.g. moving from one direction extreme to neutral/the opposite direction).

**[PID Tuning/Info Reference](https://www.realpars.com/blog/pid-tuning)**

### Loop Control Flow

RTSA2's SteerController follows a similar Control Flow to its MainController, however independently controls its outputs based on the inputs it reads:

1. Use a variable to track the current time using Arduino's `millis()`. This will be used for `dt` in `PID control` as well as to track `Signal Timeout`.

2. Read in the raw steering command from the `Main Controller` using a [non-blocking](../ArduinoStructuresREADME.md#non-blocking-signal-reading) reading function. Verify that the signal is within an acceptable range (SERVO_LOW - SERVO_HIGH or 1100-1900 if using PWM). If not, return early after checking the steering signal timeout.

3. If the time elapsed since the last valid signal has been received has exceeded the timeout, disable the steering motor and reset PID integral dependencies via `handleNoSignal()`.

4. Calculate `dt` as the difference between the last time a valid signal was read (`lastTime`) and the variable used to track the current loop time. This will be used in PID calculations.

5. Read in, filter and normalize the raw potentiometer reading. Filter and normalize the raw steering value if necessary. This is done to ensure that all values are in the same plane before attempting to synthesize them.

6. With the normalized values, calculate PID to find the target (normalized) value to set the motor target to. Filter this value if necessary.

7. Map the normalized value to the steering motor's value range. (e.g. `SteerController` maps normalized range 0-1000 to 0-255 read by steering motor). 

8. Send the remapped value to the steering motor. Some motors may have a separate pin for their direction. In this case, write to the direction pin based on the sign of the PID target value passed in.

Similar to `MainController`, base cases are handled at the beginning, but turning off/on the steering motor is purely based on the PWM input read from the Main Controller and the potentiometer reading. Therefore, `SteeringController` is a closed system. 

**Disabling the steering Arduino** is  as simple as sending an invalid signal to `SteeringController` (e.g. `SERVO_LOW`) as [seen in ManualHandler](../MainController/src/ManualHandler.cpp) `updateMotors()` call.
 

 ### Manual Driving/Power Steering -- TODO







