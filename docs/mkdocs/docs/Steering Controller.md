# Steer Controller

The SteerController PlatformIO project refers to the frontal Arduino UNO R3 which controls the steering subsystem utilized by the RTSA2 system. This subsystem requires two inputs for functionality, an input PWM signal denoting the steering position to change to and a sensor for reading the position of the front wheels, often a potentiometer or magnetic encoder.

## Magnetic Encoders and I²C Setup

The front Arduino Uno R3 reads two MT6701 magnetic encoders over I²C. The front-wheel encoder measures the position of the steered wheels. The driver's steering-wheel encoder measures steering input for power steering. The front Uno also polls the MainController for a steering command over I²C.

| Interface | Uno pins | Device | Read type | Register |
| --- | --- | --- | --- | --- |
| Hardware I²C (`Wire`) | A4 SDA, A5 SCL | Front-wheel MT6701 (`0x06`) | Two angle bytes, high byte first | `0x03` (high), `0x04` (low) |
| Software I²C (`SoftwareWire`) | D4 SDA, D5 SCL | Driver's steering-wheel MT6701 (`0x06`) | Two angle bytes, high byte first | `0x03` (high), `0x04` (low) |
| Software I²C (`SoftwareWire`) | D4 SDA, D5 SCL | MainController (`0x12`) | Three command bytes, low byte, high byte, then sequence byte | None (direct read) |

The encoders share an address, so each has its own bus. The firmware initializes both buses at 100 kHz. [Bus initialization](src/SteerController.cpp#L13)

The shared I²C read helper uses generics through C++ templates. `N` sets the number of bytes requested and the size of the returned `I2CPacket<N>`.

### I2CPackets

An `I2CPacket<N>` holds a validity flag and an array of exactly `N` bytes. Use the expected reply length to choose `N`, then use a `typedef` to give that packet type a device-specific name. The firmware uses two bytes for the MT6701 angle and three for the MainController command. [Packet structure and typedefs](include/SteerController.h#L14)

```cpp
template<size_t N>
struct I2CPacket {
    bool valid = false;
    uint8_t data[N] = {};
};

typedef I2CPacket<2> MT6701Packet;
typedef I2CPacket<3> I2CSteerPacket;
```

Use the alias to declare the result and pass the same byte count to `readI2CBus<N>()`. The helper sets `valid` only after it has read every expected byte. Check `valid` before interpreting `data`, which stores bytes in the order received. For the MT6701, `data[0]` is the high byte and `data[1]` is the low byte. 

[MT6701 Encoder Reading Example](src/SteerController.cpp#L136)
```cpp
MT6701Packet packet = readI2CBus<2>(Wire, MAG_ENC_ADDR, MAG_ENC_HB_ADDR);
if (!packet.valid) return ZERO;

return rawMT6701Value(packet.data[0], packet.data[1]);
```

## Wheel Reading and Calibration

Prior to setting up PID and autonomous control of the wheel on the RTSA2 system, the front wheel sensor's position should be read at the extremes (all the way left/right) and middle wheel positions to properly calibrate the constants that will be used. This is to ensure that the steering motor does not over-steer in a given direction (which could potentially break the assembly) as well as to properly associate the "resting"/no steer command wheel position.

### Reading and Decoding Encoder Values

The front-wheel position read uses the hardware I2C bus. It requests two bytes from the MT6701 starting at `MAG_ENC_HB_ADDR` (`0x03`). The function returns zero if the transaction fails. [`frontWheelPosition()`](src/SteerController.cpp#L136)

```cpp
int SteerController::frontWheelPosition() {
    MT6701Packet packet = readI2CBus<2>(Wire, MAG_ENC_ADDR, MAG_ENC_HB_ADDR);
    if (!packet.valid) return ZERO;

    return rawMT6701Value(packet.data[0], packet.data[1]);
}
```

The decoder shifts the high byte left six bits and the low byte right two bits. Combining them produces a 14-bit angular count from 0 through 16383. [`rawMT6701Value()`](src/SteerController.cpp#L112)

```cpp
return static_cast<uint16_t>(highByte) << MAG_ENC_HB_SL | lowByte >> MAG_ENC_LB_SR;
```

For the driver's steering wheel, the same count is converted to degrees by multiplying by 360 and dividing by 16384. Front-wheel feedback uses the raw count, which the control loop maps from the calibrated endpoints to −1000 through +1000. [`MT6701ByteToAngle()`](src/SteerController.cpp#L116) · [Front-wheel normalization](src/SteerController.cpp#L222)

```cpp
int raw = rawMT6701Value(highByte, lowByte);
float maxEncoderValue = (float)maxUnsignedInt(BITS_14);

return raw * (DEGREES_CIRCLE / maxEncoderValue);
```
This can be uploaded using the Arduino IDE or modifying main.cpp temporarily for debug purposes. Ensure that the Serial Monitor is enabled when ran to view the output. The values should be changed in `SteeringConstants.h` relative to these steps:

1. With motor drive disabled, draft a temporary diagnostic using Arduino IDE/an alternative to print the raw encoder value after a successful read. Open the serial monitor at 115200 baud to read this value.

    e.g., MT6701 Magnetic Encoder

        
        #include <Wire.h>

        constexpr uint8_t ENCODER_ADDRESS = 0x06;
        constexpr uint8_t ANGLE_HIGH_REGISTER = 0x03;
        constexpr uint8_t ANGLE_BYTE_COUNT = 2;

        bool readEncoderCount(uint16_t& count) {
            Wire.beginTransmission(ENCODER_ADDRESS);
            Wire.write(ANGLE_HIGH_REGISTER);
            if (Wire.endTransmission(false) != 0) {
                return false;
            }

            if (Wire.requestFrom(ENCODER_ADDRESS, ANGLE_BYTE_COUNT) != ANGLE_BYTE_COUNT) {
                return false;
            }

            const int highByte = Wire.read();
            const int lowByte = Wire.read();
            if (highByte < 0 || lowByte < 0) {
                return false;
            }

            count = (static_cast<uint16_t>(highByte) << 6) |
                    (static_cast<uint16_t>(lowByte) >> 2);
            return true;
        }

        void setup() {
            Serial.begin(115200);
            Wire.begin();
            Wire.setClock(100000);
            Wire.setWireTimeout(25000, true);
        }

        void loop() {
            uint16_t count = 0;
            if (readEncoderCount(count)) {
                Serial.println(count);
            } else {
                Serial.println(F("MT6701 read failed"));
            }
            delay(250);
        }

2. Determine the signal range of your reading sensor by manually finding its attachment point and moving it to the safe extremes (all the way left/all the way right). For the magnetic encoders attached to the cart currently, this should be 14-bit, or 0-16384.

3. Find the mid-value for the reading sensor by adding its endpoint raw values and dividing by 2. Also record the value with the front wheels physically straight. The mid-value will be used for the midpoint to place the wheels when initialized `WHEEL_POS_MID`. The front wheel straight phyiscal location is used as `PWR_STEER_CENTER_DEG°` when converted to degrees (for RTSA, as 257.37), used as a deflection point in power steering.

    [Midpoint Constant](include/SteeringConstants.h#L32) |
    [Center Constant](include/SteeringConstants.h#L33) |
    [Center Subtraction](src/SteerController.cpp#L160)

## Value Filtering

Some potentiometers can have unstable due to age, make, environmental, mounting or other factors that can cause jittery steering motor movements in response. For these cases, it's recommended to use a filtering method to reduce the noise caused by these instabilities.

An example of a simple sample **deadband/threshold filtering** method, we can view `SteerController::calculatePID()`:

```c++
float SteerController::calculatePID(float target, float actual, float dt, float Kp, float Ki, float Kd) {
    float error = target - actual;
    if (abs(error) < ERROR_THRES) error = 0;
    ...
}
```

This runs a sanity check to verify that the read encoder value is within a deadband range, preventing minute changes from affecting the PID response.

Another filtering method can be to apply a **weight system** directly in PID (`SteerController::filterPid(float newPid, float oldPid)`):

```c++
float SteerController::filterPid(float newPid, float oldPid) {
    return PID_FILTER_BETA * oldPId + PID_FILTER_ALPHA * newPid;
}
```

With the constants `PID_FILTER_BETA` and `PID_FILTER_ALPHA`, this weights the new and old values differently to generate the "filtered" value.

This process may not be necessary if changes in the potentiometer/PID calculations do not cause major changes, however may be useful in preventing unnecessary usage of the steering motor if the change is small.

## PID & Tuning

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

1. Set all constants to 0 (`KP`, `KI`, `KD`). 

2. Slowly increase `KP` until an input causes a **steady, continuous oscillating loop**. This can be visualized on the Serial Plotter in Arduino IDE or reading values using the aforementioned setup program. High `KP` is okay to start at/use. 

    *It is recommended to start at a high `KP` and reduce it slowly or vice versa (starting at low KP and increasing it slowly).*

3. Reduce `KP` slightly (such that the **oscillation is about half as prevalent** to its previous value). Increase `KI` slowly from 0 (e.g. 0.1 at a time) until the system **reaches the neutral point smoothly without destabilization**.

4. Increase derivative slowly to reduce overshooting/smoothing out rapid changes (e.g. moving from one direction extreme to neutral/the opposite direction).

[PID Tuning/Info Reference](https://www.realpars.com/blog/pid-tuning)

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

**Disabling the steering Arduino** is as simple as sending an invalid signal to `SteeringController` (e.g. `SERVO_LOW`) as [seen in ManualHandler](../MainController/src/ManualHandler.cpp) `updateMotors()` call.
 

## Power Steering

In Power mode, turning the driver's steering wheel changes the front-wheel target at a rate determined by how far the driver turns it from center. Holding a deflection continues to move the target until it reaches a limit. Returning the steering wheel to center holds the last target, so the front wheels can remain turned.

### Reading steering-wheel deflection

`powerSteer()` reads the driver's MT6701 over the software I²C bus and converts its two angle bytes to degrees. It subtracts the calibrated center angle and wraps the difference to the ±180° range. If the read fails, it keeps the last target. 

[Steering Wheel Encoder Read and Center Correction](src/SteerController.cpp#L152)
```cpp
MT6701Packet packet = readI2CBus<2>(softwareWire, MAG_ENC_ADDR, MAG_ENC_HB_ADDR);
if (!packet.valid) return currentSteerTarget;

float absoluteAngle = MT6701ByteToAngle(
    static_cast<uint8_t>(packet.data[0]),
    static_cast<uint8_t>(packet.data[1])
);
float relativeAngle = absoluteAngle - PWR_STEER_CENTER_DEG;
float wrappedRelativeAngle = wrapAngle(relativeAngle);
```

### Front Wheel Target Updates

Deflection up to 0.8° gives a zero rate. Between 0.8° and 4.6°, the function maps the deflection magnitude to a value between 0 and 1 and blends a linear and cubic response. At 4.6° and beyond, the rate magnitude is capped at 1000 normalized units per second. The sign follows the direction of deflection.

The controller multiplies the rate by elapsed time in seconds and adds it to the previous target. It clamps the result to −1000 through +1000. The same front-wheel PID loop then uses the sign-inverted target and actual front-wheel position to drive the motor. 

[Target Update](src/SteerController.cpp#L163) |
[Front-wheel PID](src/SteerController.cpp#L218)

```cpp
float steerRate = calcSteerRate(wrappedRelativeAngle);

return clamp(
    currentSteerTarget + steerRate * dt,
    NORMALIZED_NEG,
    NORMALIZED_POS
);
```

### Power Steering Mode Condition

The controller starts in Power mode and waits at least 7 ms between cycle starts while in that mode. A valid MainController command in the inclusive range 1100–1900 selects Remote mode. A missing, failed, or out-of-range command selects Power on the next processed cycle. This includes the MainController's `SERVO_OFF` command (800), so the motor can still respond in Power mode. On a mode change, the controller resets PID state and initializes the Power target from the measured front-wheel position, using the configured midpoint if the reading is outside the calibrated range.

 [Startup Mode](include/SteerController.h#L28) |
 [Timing and Mode Selection](src/SteerController.cpp#L182) |
 [Reset](src/SteerController.cpp#L24)







