#include <Servo.h>
#include "HandlerConstants.h"
#include "HardwareManager.h"
#include "LiquidCrystal_I2C.h"

void HardwareManager::init() {
    if (initialized) return;

    pinMode(PEDAL_PIN, INPUT);

    //Remote
    pinMode(THROTTLE_CMD_PIN, INPUT);
    pinMode(STEERING_CMD_PIN, INPUT);
    pinMode(ACTUATOR_CMD_PIN, INPUT);
    pinMode(MODE_CMD_PIN, INPUT);

    //Misc
    pinMode(GREEN_LIGHT_PIN, OUTPUT);
    pinMode(YELLOW_LIGHT_PIN, OUTPUT);
    pinMode(HORN_PIN, OUTPUT);

    //LCD
    lcd.init();
    lcd.backlight();

    //Servos
    attachServos();
    initialized = true;

    updateLCD("SYSTEM READY", "WAITING FOR RC");
}


void HardwareManager::attachServos() {
  steerOutServo.attach(STEER_OUT_PIN);
  driveOutServo.attach(DRIVE_OUT_PIN);
  brakeOutServo.attach(BRAKE_OUT_PIN);
}

void HardwareManager::sendDrive(unsigned long pwm) {
    if (!initialized) return;
    driveOutServo.writeMicroseconds(pwm);
}

void HardwareManager::sendSteer(unsigned long pwm) {
    if (!initialized) return;
    steerOutServo.writeMicroseconds(pwm);
}

void HardwareManager::setBrakeActuatorTarget(unsigned long pwm) { 
    if (!initialized) return;
    brakeOutServo.writeMicroseconds(pwm);
}

void HardwareManager::setLightColor(LightColor color) {
    if (!initialized) return;

    switch (color) {
        case GREEN:
            digitalWrite(GREEN_LIGHT_PIN, HIGH);
            digitalWrite(YELLOW_LIGHT_PIN, LOW);
            break;
        case YELLOW:
            digitalWrite(GREEN_LIGHT_PIN, LOW);
            digitalWrite(YELLOW_LIGHT_PIN, HIGH);
            break;
        case OFF:
            digitalWrite(GREEN_LIGHT_PIN, LOW);
            digitalWrite(YELLOW_LIGHT_PIN, LOW);
            break;
    }
}
//2 rows, modify if needed based on how many rows are in LCD display
void HardwareManager::updateLCD(const String& line1, const String& line2) {
    if (!initialized) return;

    unsigned long now = millis();
    if (now - lastLCDUpdateMS < LCD_UPDATE_MS) return;

    lastLCDUpdateMS = now;

    lcd.setCursor(0, 0);
    lcd.print(line1);

    lcd.setCursor(0, 1);
    lcd.print(line2);
}