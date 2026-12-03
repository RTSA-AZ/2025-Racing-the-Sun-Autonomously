# Arduino

RTSA2 uses two Arduino Uno projects. Use PlatformIO to build and upload the repository firmware. The Arduino IDE can also be used for standalone diagnostics, such as checking the front-wheel encoder during calibration.

[Main Controller](Main%20Controller.md)
- **Main Controller** handles driver and autonomy inputs, controls drive and braking, and provides steering commands to the front controller over I²C. 

[Steering Controller](SteerControllerREADME.md)
- **Steering Controller** reads the front-wheel MT6701 encoder and uses PID to drive the steering motor toward a target. An in-range Main Controller command supplies that target in Remote mode. In Power mode, the driver's steering-wheel encoder controls how the target changes. 



A missing or out-of-range command, including `SERVO_OFF`, selects Power mode. The steering motor can still respond in Power mode. Keep the steering motor drive disabled during encoder calibration.

## PlatformIO

Each controller has its own `platformio.ini` and is built and uploaded independently. Both projects target the Arduino Uno, declare their dependencies in `lib_deps`, and use the `-I../shared_libs/include` build flag to find shared constants and utilities.

```text
Arduino/
├── MainController/
│   ├── include/
│   ├── src/
│   └── platformio.ini
├── SteerController/
│   ├── include/
│   ├── src/
│   └── platformio.ini
└── shared_libs/
    └── include/
```

### Build and Upload

From the repository root, run the following commands in a terminal with PlatformIO Core available.

```sh
pio run -d Arduino/MainController
pio run -d Arduino/SteerController
```

Connect the intended Uno and run `pio device list` to identify its serial port. The example below uploads the steering firmware to `COM5`. Use the port reported for your board and change the project folder to `Arduino/MainController` when uploading the rear controller.

[PlatformIO Run Reference](https://docs.platformio.org/en/stable/core/userguide/cmd_run.html)

```sh
pio device list
pio run -d Arduino/SteerController -t upload --upload-port COM5
```

### First Bench Check

With motor drive disabled, open the serial monitor at 115200 baud. Reset the front Uno and look for the steering controller's startup messages. Then follow the steering guide to verify the encoder readings and record the front-wheel endpoints and center. 

[PlatformIO Serial Monitor](https://docs.platformio.org/en/latest/core/userguide/device/cmd_monitor.html) | [Wheel Reading and Calibration](SteerControllerREADME.md#wheel-reading-and-calibration)

```sh
pio device monitor --port COM5 --baud 115200
```

### VS Code and Generated Folders

PlatformIO generates build files under `.pio/`. If IntelliSense reports missing headers after a successful build, open the controller folder as a PlatformIO project and run **PlatformIO: Rebuild IntelliSense Index**. Each controller's editor configuration should use the build flags in its own `platformio.ini`.

## Arduino IDE / Traditional Project Structure

For a standalone diagnostic, create a sketch folder with a matching `.ino` file, such as `EncoderCalibration/EncoderCalibration.ino`. Select **Arduino Uno** and its serial port, verify and upload the sketch, then set the Serial Monitor to the baud rate in the sketch. The controller projects use PlatformIO's source and header layout. Building the full firmware in Arduino IDE would require a sketch layout and dependency setup for that IDE.

[Arduino Sketch Specification](https://docs.arduino.cc/arduino-cli/sketch-specification/)

## Header Imports Troubleshooting

- **The editor underlines `Arduino.h`, but the build succeeds.** Rebuild the controller's PlatformIO IntelliSense index.
- **PlatformIO cannot find `ControllerUtils.h` or `HandlerConstants.h`.** Check that the build targets the correct controller and that its `platformio.ini` includes `-I../shared_libs/include`.
- **An Arduino IDE diagnostic cannot find `Arduino.h` or `Wire.h`.** Check that **Arduino AVR Boards** is installed and **Arduino Uno** is selected.
- **Headers are setup in PlatformIO but do not resolve in IDE.** Set the folder for each PIO project that holds the `platform.ini` as a separate workspace, 

    (*VSCode*) Ensure that c_cpp_properties.json has the workspace folders properly configured.

On Windows, you can check where the Arduino IDE's board packages installed `Arduino.h` from PowerShell:
```powershell
Get-ChildItem "$env:LOCALAPPDATA\Arduino15" -Filter Arduino.h -Recurse
```
