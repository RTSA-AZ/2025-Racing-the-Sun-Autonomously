#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <driver/gpio.h>
#include <driver/i2c.h>

#include "lvgl_v8_port.h"
#include <lvgl.h>

#include "UIDrivers.h"
#include "InfoScreenManager.h"

const InfoScreenMode modes[3] = {InfoScreenMode::MANUAL, InfoScreenMode::REMOTE, InfoScreenMode::AUTONOMOUS};

const int SCREEN_WIDTH = 1024;
const int SCREEN_HEIGHT = 600;

UIDrivers driver;
InfoScreenManager infoScreen = InfoScreenManager(SCREEN_HEIGHT, SCREEN_WIDTH);
static constexpr i2c_port_t DISPLAY_PORT = I2C_NUM_1;
static bool displayReceiverReady = false;

//use lvgl 8.4.0 with ESP32 P4 v1.0.
//For more information, refer to: https://github.com/Elecrow-RD/CrowPanel-Advanced-10.1inch-ESP32-P4-HMI-AI-Display-1024x600-IPS-Touch-Screen/tree/master/example/V1.0/Arduino_Code/Lesson09-LVGL_Lighting_Control/libraries/ESP32_Display_Panel/examples/arduino/gui/lvgl_v8/simple_port

bool parseDisplayPacket(const char* text, long* fields) {
    for (int i = 0; i < 6; ++i) {
        char* end = nullptr;
        errno = 0;
        fields[i] = strtol(text, &end, 10);
        if (end == text || errno == ERANGE ||
            *end != (i == 5 ? '\0' : ',')) {
            return false;
        }
        text = end + 1;
    }

    return fields[0] >= 0 && fields[0] < 3 &&
           fields[1] >= 0 && fields[1] <= 1;
}

void initDisplayReceiver() {
    i2c_config_t config = {};
    config.mode = I2C_MODE_SLAVE;
    config.sda_io_num = GPIO_NUM_48;
    config.scl_io_num = GPIO_NUM_47;
    config.sda_pullup_en = GPIO_PULLUP_DISABLE;
    config.scl_pullup_en = GPIO_PULLUP_DISABLE;
    config.slave.slave_addr = 0x28;

    esp_err_t result = i2c_param_config(DISPLAY_PORT, &config);
    if (result == ESP_OK) {
        result = i2c_driver_install(DISPLAY_PORT, I2C_MODE_SLAVE, 128, 0, 0);
    }
    displayReceiverReady = result == ESP_OK;
    Serial.printf("CrowPanel I2C receiver: %s\n", esp_err_to_name(result));
}

void setup() {
  Serial.begin(115200);
  driver.init();

  if (lvgl_port_lock(-1)) {
    infoScreen.setup(); //automatically sets the mode to MODE_SELECT
    lvgl_port_unlock();
    Serial.println("setup: info screen loaded");
    initDisplayReceiver();
  } else {
    Serial.println("setup: LVGL lock failed");
  }
}

void loop() {
    static char message[32];
    static size_t length = 0;
    static bool discardUntilNewline = false;
    static long fields[6];
    static bool updatePending = false;

    if (displayReceiverReady) {
        uint8_t bytes[64];
        const int count = i2c_slave_read_buffer(DISPLAY_PORT, bytes, sizeof(bytes), 0);

        for (int i = 0; i < count; ++i) {
            const uint8_t byte = bytes[i];

            if (byte == '\n') {
                if (!discardUntilNewline && length > 0) {
                    message[length] = '\0';
                    long parsed[6];
                    if (parseDisplayPacket(message, parsed)) {
                        memcpy(fields, parsed, sizeof(fields));
                        updatePending = true;
                    }
                }
                length = 0;
                discardUntilNewline = false;
            } else if (!discardUntilNewline) {
                if (byte == '\0' || length >= sizeof(message) - 1) {
                    discardUntilNewline = true;
                } else {
                    message[length++] = static_cast<char>(byte);
                }
            }
        }
    }

    if (updatePending && lvgl_port_lock(10)) {
        infoScreen.updateLabels(
            modes[fields[0]],
            fields[1] == 1,
            static_cast<float>(fields[2]),
            static_cast<float>(fields[3]),
            static_cast<float>(fields[4]),
            static_cast<float>(fields[5])
        );
        lvgl_port_unlock();
        updatePending = false;
    }

    delay(10);
}
