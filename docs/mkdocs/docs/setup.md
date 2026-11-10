
## Arduino

There are two primary options for setting up the Arduino projects, between `PlatformIO` and the `ArduinoIDE`. The repository is setup to automatically handle the separate Arduino sub-projects via PlatformIO, but the methods to use the Arduino IDE for uploading/application along with maintaining will also be covered.

The Arduino sub-projects are divided into two separate systems, the `Main Controller` and `Steering Controller`. 

The Main Controller is located at the back of the RTSA2 vehicle system, next to the battery. It handles the processing of most direct control inputs (e.g. signals from the RC controller, pedal). It processes these signals to be communicable as PWM and sends them to outputs (e.g. the back motor, brake actuator, front steering Arduino).

The Steering Controller is located at the front of the RTSA2 vehicle system, near the steering motor. It handles the processing of steering instructions in the form of PWM signals from the Main Controller, setting the clutch and front steering motor states based on the read signal and adapting the position of the wheel based on PID. This is intended for modes that require the usage of the remote steering system (e.g. `Remote` and `Autonomous` modes), while those that do not use it (e.g. `Manual` mode) should constantly send a low PWM signal (<1100) to disable activation of the clutch/steering motor.

### PlatformIO

This is the primary infrastructure model used within this project for Arduino. Sub-projects use a `platform.ini` to denote the primary folder. Independent flags can be set for the folder's build based on such:

```ini
[env:uno] ;"UNO" Environment
platform = atmelavr
board = uno
framework = arduino

build_flags =
    -I../shared_libs/include
     ;-I<dir> adds the listed directory to be searched for header files
lib_deps =
    arduino-libraries/Servo
    ;Non-default Arduino libraries
```

[Other build flags for PlatformIO's .ini structure](https://docs.platformio.org/en/latest/projectconf/sections/env/options/build/build_flags.html) 

In this repo's sub-project, shared library headers can be found within `Arduino/shared_libs/include`. Additions to libraries that may be used by any/all sub-projects should be added here, with the proper build flag in the sub-projects .ini.

PlatformIO projects use the following file structure:

    include/
        SomeClass.h
    lib/
    src/
        main.cpp (primary entry point for project)
        SomeClass.cpp
        ... (.cpp implementation files)
    platform.ini

As stated before, RTSA2 uses shared libraries (for constants, utilities, etc). This can be verified in the following project structure:

    Arduino/
        MainController/
            .pio/
                ...
            .vscode/
                ...
            include/
                HardwareManager.h
                ...
            lib/
            src/
                HardwareManager.cpp
                ...
            MainControllerREADME.md
            platform.ini
        SteerController/
            .pio/
                ...
            .vscode/
                ...
            include/
                SteerController.h
                SteeringConstants.h
                ...
            lib/
            src/
                SteerController.cpp
                ...
            SteerinControllerREADME.md
            platform.ini
        shared_libs/
            include/
                ...
            src/
                ...

Adding additional sub-projets (such as UI implementation, etc.) should follow the same structure within its own folder. ReadMe markdown files will also be listed within this Wiki.

**.pio and .vscode folders**

Please note that if the `/.pio/` and `./vscode/` folders are not present for a PlatformIO project, Intellisense will often fail to function as intended until they are re-generated. To generate these folders, navigate to the directory missing these folders and run the following:

~Note: May require to be in "PlatformIO Terminal" to run pio commands.~
```shell
cd Arduino/SteerController # or alternative Arduino/PIO folder
pio project init --ide vscode # select specific IDE here
```
This will generate the `c_cpp_properties.json` among others that properly initializes the PlatformIO project to function with the `platform.ini`'s build flags.

### Arduno IDE/Traditional Project Structure

This section will cover setting up development within the traditional structure. The following shows a potential setup structure for directories for C/C++ development:

    Arduino/
        utils/
            ControllerConstants.h
            ControllerUtils.h
        Controller/
            HardwareManager.h
            HardwareManager.cpp
            ManualHandler.h
            ManualHandler.cpp
            BackMotorController.ino
            ...
        Steering/
            SteeringUtils.h
            SteeringController.h
            SteeringController.cpp
            SteeringMotorController.ino
            ...

#### Header Imports

Often, editors such as VSCode and its subsystems (notably, Intellisense) will not function correctly until headers are sourced and imported correctly. This is primarily due to Arduino headers existing in a library outside of the folders searched for header dependencies.

To begin, ensure you have the base Arduino core headers installed by verifying that the [Arduino IDE](https://www.arduino.cc/en/software/) is installed. You can check the header installation path on Windows via the PowerShell command:

```shell
Get-ChildItem "$env:LOCALAPPDATA\Arduino15" -Filter Arduino.h -Recurse
```

The header package should ideally return a result similar to `Directory: C:\Users\{USER}\AppData\Local\Arduino15\pacckages\arduino\hardware\avr\{version}\cores\arduino`. Ensure that this directory refers to an `arduino.h` header file.