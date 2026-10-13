# Setup

## Header Imports

Often, editors such as VSCode and its subsystems (notably, Intellisense) will not function correctly until headers are sourced and imported correctly. This is primarily due to Arduino headers existing in a library outside of the folders searched for header dependencies.

To begin, ensure you have the base Arduino core headers installed by verifying that the [Arduino IDE](https://www.arduino.cc/en/software/) is installed. You can check the header installation path on Windows via the PowerShell command:

```
Get-ChildItem "$env:LOCALAPPDATA\Arduino15" -Filter Arduino.h -Recurse
```

The header package should ideally return a result similar to `Directory: C:\Users\{USER}\AppData\Local\Arduino15\pacckages\arduino\hardware\avr\{version}\cores\arduino`.