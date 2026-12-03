#pragma once
#include "board_config.h"
#include "Arduino.h"

#include <string.h>
#include "esp_log.h"
#include "esp_err.h"
#include "esp_ldo_regulator.h"

#include "esp_panel_drivers_conf.h"
#include "esp_panel_board_custom_conf.h"

class UIDrivers {
private:

  //Power
  esp_ldo_channel_handle_t power_handle_ldo3 = NULL;
  esp_ldo_channel_config_t power_cfg_ldo3 = {
    .chan_id = 3, //LDO Channel 3
    .voltage_mv = 2500, //2500mV (2.5V)
  };
  //Touch
  esp_ldo_channel_handle_t touch_handle_ldo4 = NULL;
  esp_ldo_channel_config_t touch_config_ldo4 = {
    .chan_id = 4, //LDO Channel 4
    .voltage_mv = 3300, //3300 mv (3.3V)
  };

  esp_err_t init_ldo_config(
    esp_ldo_channel_handle_t &handle,
    esp_ldo_channel_config_t &config
  );

public:
  void init();

};
