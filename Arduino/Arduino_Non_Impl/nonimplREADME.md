# "Non-Impl"

`Non-Impl` stands for files that have not been implemented directly/actively on the RTSA2 vehicle for the current design iteration. This is either due to lack of testing or phasing out of Arduino materials/implementations, that which were utilized by previous teams, not currently used, but are still present as a reference.

## UI-Management

This is a package of UI wrappers for [LVGL](https://lvgl.io/docs/open) designed for easier readability. `ScreenManager.cpp` describes similar implementation to RTSA-1's UI implementation. It has not been tested on monitor hardware. 

## RTSA_v1_integrated_REV_F

This .ino file encompasses the behavior of the Arduino GIGA R1 used by RTSA-1 for the consolidated behavior of all Arduino-controlled subsystems. This design was phased out due to minimal documentation/maintainability, but is still used as a reference for its UI management with LVGL.