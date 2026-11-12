#include <Servo.h>
#include "HandlerConstants.h"
#include "HardwareManager.h"
#include "LiquidCrystal_I2C.h"
#include <Wire.h>

HardwareManager* HardwareManager::instance = nullptr;

void HardwareManager::init() {
    if (initialized) return;

    pinMode(PEDAL_PIN, INPUT);
    Wire.begin(STEER_I2C_ADDR);
    Wire.onRequest(steerI2CSR);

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
    //lcd.init();
    //lcd.backlight();

    //Servos
    attachServos();

    //Interrupt Service Routines
    instance = this;
    attachInterrupt(digitalPinToInterrupt(THROTTLE_CMD_PIN), HardwareManager::throttleISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(STEERING_CMD_PIN), HardwareManager::steerISR, CHANGE);

    initialized = true;

    //updateLCD("SYSTEM READY", "WAITING FOR RC");
}

void HardwareManager::steerI2CSR() {
    Wire.write(txSteerLow);
    Wire.write(txSteerHigh);
    Wire.write(txSteerSequence);
}

void HardwareManager::attachServos() {
  driveOutServo.attach(DRIVE_OUT_PIN);
  brakeOutServo.attach(BRAKE_OUT_PIN);
}

void HardwareManager::sendDrive(unsigned long pwm) {
    if (!initialized) return;
    driveOutServo.writeMicroseconds(pwm);
}

void HardwareManager::publishSteer(int microseconds) {
    if (!initialized) return;
    
    noInterrupts();
    txSteerLow = (uint8_t)(microseconds & 0xFF);
    txSteerHigh = (uint8_t)((unsigned int)microseconds >> 8);
    txSteerSequence++;
    interrupts();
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

template<size_t N>
void HardwareManager::blinkLightColors(const LightColor (&colors)[N], unsigned long now, unsigned long intervalMS = LIGHT_UPDATE_MS) {
    static_assert(N > 0, "At least one color is required");
    if (!initialized || intervalMS == 0) return;

    size_t index = (now / intervalMS) % N;
    setLightColor(colors[index]);
}

// //2 rows, modify if needed based on how many rows are in LCD display
// void HardwareManager::updateLCD(const String& line1, const String& line2, unsigned long now) {
//     if (!initialized) return;
//     if (now - lastLCDUpdateMS < LCD_UPDATE_MS) return;

//     lastLCDUpdateMS = now;

//     lcd.setCursor(0, 0);
//     lcd.print(line1);

//     lcd.setCursor(0, 1);
//     lcd.print(line2);
// }

void HardwareManager::steerISR() {
  if (instance == nullptr) return;

    if (digitalRead(STEERING_CMD_PIN) == HIGH) {
        instance->riseTimeSteering = micros();
    } else {
        instance->steerPulse = micros() - instance->riseTimeSteering;
    }
}


void HardwareManager::throttleISR() {
    if (instance == nullptr) return;

    if (digitalRead(THROTTLE_CMD_PIN) == HIGH) {
        instance->riseTimeThrottle = micros();
    } else {
        instance->throttlePulse = micros() - instance->riseTimeThrottle;
    }
}

int HardwareManager::getSteering() {
    noInterrupts();
    int pulseWidth = steerPulse;
    interrupts();

    return pulseWidth;
}

int HardwareManager::getThrottle() {
    noInterrupts();
    int pulseWidth = throttlePulse;
    interrupts();

    return pulseWidth;
}

//volatile values in headers must be initialized as constants if they have values,
//this allows for initialization of static volatile values without making them constants
volatile uint8_t HardwareManager::txSteerLow = static_cast<uint8_t>(SERVO_OFF & 0xFF);
volatile uint8_t HardwareManager::txSteerHigh = static_cast<uint8_t>(static_cast<uint16_t>(SERVO_OFF) >> 8);
volatile uint8_t HardwareManager::txSteerSequence = 0;