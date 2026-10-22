#include "UIDrivers.h"
#include "UI-Management/ScreenManager.h"

ScreenManager screenManager;

void setup() {
    Serial.begin(115200);

    initUIDrivers();
    screenManager.setup(getUIScreenWidth, getUIScreenWidth);
}

void loop() {
    serviceLVGL();
    delay(5);
}