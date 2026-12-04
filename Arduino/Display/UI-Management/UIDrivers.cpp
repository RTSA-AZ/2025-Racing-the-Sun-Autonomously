#include "UIDrivers.h"
#include <lvgl.h>
#include "lvgl_v8_port.h"
#include "ESP_Panel_Library.h"

using esp_panel::board::Board;

esp_err_t UIDrivers::init_ldo_config(
  esp_ldo_channel_handle_t& handle,
  esp_ldo_channel_config_t& config
){
  return esp_ldo_acquire_channel(&config, &handle);
}

void UIDrivers::init() {
  esp_err_t status = ESP_OK;
  //Power
  Serial.println("Initializing Power Config (LDO3) to 2.5V...");
  status = init_ldo_config(power_handle_ldo3, power_cfg_ldo3);
  if (status != ESP_OK) Serial.printf("LDO3 Power Error: %s\n", esp_err_to_name(status));
  
  //Touch/I2C
  Serial.println("Initializing I2C Config (LDO4) to 3.3V...");
  status = init_ldo_config(touch_handle_ldo4, touch_config_ldo4);
  if (status != ESP_OK) Serial.printf("LDO 4 Power Error: %s\n", esp_err_to_name(status));

  Board *board = new Board();
  Serial.println("Initializing Panel (EK79007 + GT911)...");
  board->init();

  #if LVGL_PORT_AVOID_TEARING_MODE
  board->getLCD()->configFrameBufferNumber(LVGL_PORT_DISP_BUFFER_NUM);
  #endif

  board->begin();
  Serial.println("Display and touch systems online.");

  //LVGL
  Serial.println("Initializing LVGL");
  lvgl_port_init(board->getLCD(), board->getTouch());

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LED_OFF);

  //create UI here

}