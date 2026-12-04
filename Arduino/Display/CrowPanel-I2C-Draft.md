# CrowPanel one-way I²C draft

The main Arduino Uno sends the seven ASCII bytes `arduino`. The CrowPanel displays **arduino** after receiving them. This draft uses the Rev T wiring from the CrowPanel software handoff.

| Signal | Main Uno | CrowPanel UART connector |
| --- | --- | --- |
| SDA | A1 | GPIO48, marked RX |
| SCL | A2 | GPIO47, marked TX |

Use the level shifter and common ground described in the handoff. The Uno is the I²C controller and the CrowPanel is the peripheral at 7-bit address `0x28`. The Uno writes once every 250 ms at 100 kHz. The payload has no newline or terminating zero. The CrowPanel only needs a receive callback.

## Main controller

`HardwareManager` currently starts the legacy LCD on A1/A2, and `main.cpp` services it in the loop. When implementing this draft, disable the legacy LCD's `lcd.begin()` and `hardwareManager.updateLCD()` calls for the CrowPanel setup. The steering bus stays on A4/A5. `Handler.h` needs no changes because the text is fixed across all modes.

Add the following to `MainController/src/main.cpp` and call `initDisplayBus()` once in `setup()`. Call `sendDisplayText()` near the end of `loop()`, after the active handler runs.

```cpp
#include <SoftwareWire.h>

static constexpr uint8_t DISPLAY_ADDRESS = 0x28;
static constexpr unsigned long DISPLAY_INTERVAL_MS = 250;
static constexpr uint8_t DISPLAY_TEXT[] = {'a', 'r', 'd', 'u', 'i', 'n', 'o'};
static SoftwareWire displayBus(A1, A2, false);
static unsigned long lastDisplaySend = 0;

void initDisplayBus() {
    displayBus.begin();
    displayBus.setClock(100000);
    displayBus.setTimeout(5);
}

void sendDisplayText() {
    const unsigned long now = millis();
    if (now - lastDisplaySend < DISPLAY_INTERVAL_MS) return;
    lastDisplaySend = now;

    displayBus.beginTransmission(DISPLAY_ADDRESS);
    for (uint8_t byte : DISPLAY_TEXT) {
        displayBus.write(byte);
    }
    displayBus.endTransmission(); // During bench testing, inspect the return code.
}
```

## CrowPanel

In `UI-Management/UIManager.ino`, replace the random telemetry loop with the loop below. Create the label inside the existing LVGL lock in `setup()`, after `infoScreen.setup()`. Call `initDisplayReceiver()` after the UI setup block. The existing touch configuration uses I²C controller 0, so this draft uses `Wire1` for the external connection.

```cpp
#include <Wire.h>
#include <atomic>

static constexpr uint8_t DISPLAY_ADDRESS = 0x28;
static constexpr char EXPECTED_TEXT[] = "arduino";
static std::atomic<bool> receivedText{false};
static lv_obj_t* textLabel = nullptr;

void receiveDisplayText(int count) {
    bool valid = count == sizeof(EXPECTED_TEXT) - 1;
    if (valid) {
        for (char expected : EXPECTED_TEXT) {
            if (expected == '\0') break;
            if (Wire1.read() != expected) valid = false;
        }
    }
    while (Wire1.available()) Wire1.read();
    if (valid) receivedText.store(true);
}

// Call while holding the LVGL lock in setup().
void createDisplayTextLabel() {
    textLabel = lv_label_create(lv_layer_top());
    lv_label_set_text(textLabel, "");
    lv_obj_center(textLabel);
}

void initDisplayReceiver() {
    Wire1.onReceive(receiveDisplayText);
    if (!Wire1.begin(DISPLAY_ADDRESS, 48, 47, 100000)) {
        Serial.println("CrowPanel I2C setup failed");
    }
}

void loop() {
    static bool textShown = false;
    if (!textShown && textLabel && receivedText.load() && lvgl_port_lock(10)) {
        lv_label_set_text(textLabel, EXPECTED_TEXT);
        lv_obj_center(textLabel);
        lvgl_port_unlock();
        textShown = true;
    }
    delay(10);
}
```

## Bench check

With the actuators disconnected, boot the CrowPanel first and confirm the test label is blank. Start the Uno and confirm the label shows **arduino**. During the bench check, the Uno's `endTransmission()` should return `0`. If the label stays blank, check the panel serial monitor for an I²C initialization error and confirm address, wiring, and that the legacy LCD driver is disabled. These snippets are a draft and have not been compiled or tested on hardware.
