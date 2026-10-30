# Front Motor/"Steering" Controller

## Functionality

The SteerController PlatformIO project refers to the frontal Arduino UNO R3 which controls the steering subsystem utilized by the RTSA system. This subsystem requires two inputs for functionality, an input PWM signal denoting the steering position to change to and an analog pin that reads a potentiometer reading position of the wheel.

### Potentiometer Calibration/Wheel Reading

Prior to setting up PID and autonomous control of the wheel on the RTSA system, the potentiometer's position should be read at the extremes (all the way left/right) and middle wheel positions to properly calibrate the constants that will be used. This is to ensure that the steering motor does not over-steer in a given direction (which could potentially break the assembly) as well as to properly associate the "resting"/no steer command wheel position.

In order to read these values, load a simple program onto the front Arduino, staying connected in order to read the parsed value on the Serial monitor:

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

This can be uploaded using the Arduino IDE or modifying main.cpp temporarily for debug purposes. Ensure that the Serial Monitor is enabled when ran to view the output.