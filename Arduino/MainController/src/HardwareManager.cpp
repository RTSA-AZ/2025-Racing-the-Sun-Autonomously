#include <Servo.h>
#include "HandlerConstants.h"
#include "HardwareManager.h"
#include "ControllerUtils.h"
#include <Wire.h>
#include <PinChangeInterrupt.h>
#include <limits.h>

HardwareManager* HardwareManager::instance = nullptr;

void HardwareManager::init() {
    if (initialized) return;

    pinMode(PEDAL_PIN, INPUT);
    Wire.begin(STEER_I2C_ADDR);
    Wire.onRequest(steerI2CSR);
    initDisplayBus();
    lastLCDUpdateMS = millis();
    lastLightUpdateMS = millis();

    //Remote
    pinMode(THROTTLE_CMD_PIN, INPUT);
    pinMode(STEERING_CMD_PIN, INPUT);
    pinMode(ACTUATOR_CMD_PIN, INPUT);
    pinMode(MODE_CMD_PIN, INPUT);
    pinMode(MANUAL_ESTOP_PIN, INPUT);

    //Misc
    pinMode(GREEN_LIGHT_PIN, OUTPUT);
    pinMode(YELLOW_LIGHT_PIN, OUTPUT);
    pinMode(HORN_PIN, OUTPUT);

    //Servos
    attachServos();

    //Interrupt Service Routines
    instance = this;
    attachInterrupt(digitalPinToInterrupt(THROTTLE_CMD_PIN), HardwareManager::throttleISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(STEERING_CMD_PIN), HardwareManager::steerISR, CHANGE);
    attachPCINT(digitalPinToPCINT(MANUAL_ESTOP_PIN), HardwareManager::manualEStopISR, CHANGE);

    //keep at end (checked when sending commands to servos, wires, etc.)
    initialized = true;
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

void HardwareManager::initDisplayBus() {
    displayWire.begin();
    displayWire.setClock(100000);
    displayWire.setTimeout(5);
}

void HardwareManager::sendDrive(unsigned long pwm) {
    if (!initialized) return;
    driveOutServo.writeMicroseconds(pwm);
    displayedDrive = pwm;
}

void HardwareManager::publishSteer(int microseconds) {
    if (!initialized) return;
    
    noInterrupts();
    txSteerLow = (uint8_t)(microseconds & 0xFF);
    txSteerHigh = (uint8_t)((unsigned int)microseconds >> 8);
    txSteerSequence++;
    interrupts();
    displayedSteer = microseconds;
}

void HardwareManager::setBrakeActuatorTarget(unsigned long pwm) { 
    if (!initialized) return;
    brakeOutServo.writeMicroseconds(pwm);
}

void HardwareManager::setLightColor(LightColor color) {
    if (!initialized) return;
    if (color == lightColor) return;

    unsigned long now = millis();
    if (now - lastLightUpdateMS < LIGHT_UPDATE_MS) return;
    lastLightUpdateMS = now;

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
    lightColor = color;
}

void HardwareManager::updateLCD() {
    // The CrowPanel owns the legacy LCD's A1/A2 pins in this configuration.
}

//wrapper for lcd.setLine()
void HardwareManager::setLCDLine(uint8_t row, const char* text) {
    lcd.setLine(row, text);
}

void HardwareManager::setLCDText(const char* line1, const char* line2) {
    lcd.setLine(0, line1);
    lcd.setLine(1, line2);
}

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

void HardwareManager::sendDisplayText(
    ControlMode mode,
    bool estopStatus,
    float driveRaw,
    float driveNorm,
    float steerRaw,
    float steerNorm
) {
    if (!initialized) return;

    int modeCode;
    switch (mode) {
        case MODE_MANUAL:
            modeCode = 0;
            break;
        case MODE_REMOTE:
            modeCode = 1;
            break;
        case MODE_AUTONOMOUS:
            modeCode = 2;
            break;
        default:
            return;
    }

    if (!isfinite(driveRaw) || !isfinite(driveNorm) || !isfinite(steerRaw) || !isfinite(steerNorm)) return;

    char message_buf[32];
    const int length = snprintf(
        message_buf,
        sizeof(message_buf),
        "%d,%d,%ld,%ld,%ld,%ld",
        modeCode,
        estopStatus ? 1 : 0,
        lroundf(driveRaw),
        lroundf(driveNorm),
        lroundf(steerRaw),
        lroundf(steerNorm)
    );

    if (length < 0 || length >= static_cast<int>(sizeof(message_buf))) return;

    displayWire.beginTransmission(DISPLAY_I2C_ADDR);
    for (int i = 0; i < length; ++i) {
        displayWire.write(static_cast<uint8_t>(message_buf[i]));
    }
    displayWire.write(static_cast<uint8_t>('\n'));
    displayWire.endTransmission();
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

void HardwareManager::manualEStopISR() {
    if (digitalRead(MANUAL_ESTOP_PIN) == HIGH) {
        instance->riseTimeManualEStop = micros();
    } else if (instance->riseTimeManualEStop != 0) {
        const unsigned long now = micros();
        const unsigned long width = now - instance->riseTimeManualEStop;
        instance->manualEStopPulse = min(width, static_cast<unsigned long>(INT_MAX));
        instance->manualEStopCompletedUs = now;
        instance->riseTimeManualEStop = 0;
    }
}

int HardwareManager::readManualEStopPin() {
    noInterrupts();
    if (micros() - manualEStopCompletedUs >= RC_PULSE_TIMEOUT_US) {
        manualEStopPulse = 0;
    }
    const int pulseWidth = manualEStopPulse;
    interrupts();
    return pulseWidth;
}

//volatile values in headers must be initialized as constants if they have values,
//this allows for initialization of static volatile values without making them constants
volatile uint8_t HardwareManager::txSteerLow = static_cast<uint8_t>(SERVO_OFF & 0xFF);
volatile uint8_t HardwareManager::txSteerHigh = static_cast<uint8_t>(static_cast<uint16_t>(SERVO_OFF) >> 8);
volatile uint8_t HardwareManager::txSteerSequence = 0;
