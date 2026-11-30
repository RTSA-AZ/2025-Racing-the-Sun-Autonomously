#include <lvgl.h>

#include "UIDrivers.h"
#include "ScreenManager.h"

UIDrivers driver;
ScreenManager screenManager;
const int SCREEN_WIDTH = 1024;
const int SCREEN_HEIGHT = 600;
//use lvgl 8.4.0 with ESP32 P4 v1.0.
//For more information, refer to: https://github.com/Elecrow-RD/CrowPanel-Advanced-10.1inch-ESP32-P4-HMI-AI-Display-1024x600-IPS-Touch-Screen/tree/master/example/V1.0/Arduino_Code/Lesson09-LVGL_Lighting_Control/libraries/ESP32_Display_Panel/examples/arduino/gui/lvgl_v8/simple_port
void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  driver.init();

  if (lvgl_port_lock(-1)) {
    screenManager.setup(SCREEN_WIDTH, SCREEN_HEIGHT); //automatically sets the mode to MODE_SELECT
    lvgl_port_unlock();
  }
}

void loop() {
  //telemetry updates/information, where necessary
  delay(10);
}
