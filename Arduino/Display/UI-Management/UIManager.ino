#include "lvgl_v8_port.h"
#include <lvgl.h>

#include "UIDrivers.h"
#include "InfoScreenManager.h"

const int SCREEN_WIDTH = 1024;
const int SCREEN_HEIGHT = 600;

UIDrivers driver;
InfoScreenManager infoScreen = InfoScreenManager(SCREEN_HEIGHT, SCREEN_WIDTH);
//use lvgl 8.4.0 with ESP32 P4 v1.0.
//For more information, refer to: https://github.com/Elecrow-RD/CrowPanel-Advanced-10.1inch-ESP32-P4-HMI-AI-Display-1024x600-IPS-Touch-Screen/tree/master/example/V1.0/Arduino_Code/Lesson09-LVGL_Lighting_Control/libraries/ESP32_Display_Panel/examples/arduino/gui/lvgl_v8/simple_port
void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  Serial.println("setup: entered");
  driver.init();
  Serial.println("setup: display driver init returned");

  if (lvgl_port_lock(-1)) {
    infoScreen.setup(); //automatically sets the mode to MODE_SELECT
    lvgl_port_unlock();
    Serial.println("setup: info screen loaded");
  } else {
    Serial.println("setup: LVGL lock failed");
  }
}

void loop() {
  //telemetry updates/information, where necessary
  delay(1000);
  const InfoScreenMode modes[3] = {InfoScreenMode::MANUAL, InfoScreenMode::REMOTE, InfoScreenMode::AUTONOMOUS};
  infoScreen.updateLabels(modes[random(2)], false, random(1900), random(1000), random(1900), random(1000));
}
