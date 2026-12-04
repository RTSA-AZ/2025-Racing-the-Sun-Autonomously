# "Non-Impl"

`Non-Impl` stands for files that have not been implemented directly/actively on the RTSA2 vehicle for the current design iteration. This is either due to lack of testing or phasing out of Arduino materials/implementations, that which were utilized by previous teams, not currently used, but are still present as a reference.

## UI_Non_Impl

This is a package using UI wrappers for [LVGL](https://lvgl.io/docs/open) designed for easier readability that can be found in the [Display Folder](../Display/UI-Management/LVGL-Wrappers/). `ScreenManager.cpp` describes similar implementation to RTSA-1's UI implementation, which has been phased out due to the RC Controller being used as mode selection in RTSA-2.

## RTSA_v1_integrated_REV_F

This .ino file encompasses the behavior of the Arduino GIGA R1 used by RTSA-1 for the consolidated behavior of all Arduino-controlled subsystems. This design was phased out due to minimal documentation/maintainability, but is still used as a reference for its UI management with LVGL.