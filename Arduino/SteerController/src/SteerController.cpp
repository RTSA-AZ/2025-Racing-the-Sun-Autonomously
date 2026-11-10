#include "SteerController.h"
#include "ControllerUtils.h"
#include "Arduino.h"
#include "SteeringConstants.h"
#include "HandlerConstants.h"
#include "SoftwareWire.h"

void SteerController::init() {
    pinMode(POTENTIOMETER_PIN, INPUT);
    pinMode(STEERING_INPUT_RAW_PIN, INPUT);

    pinMode(STEERING_PWM_PIN, OUTPUT);
    pinMode(STEERING_DIR_PIN, OUTPUT);

    instance = this;
    attachInterrupt(digitalPinToInterrupt(STEERING_INPUT_RAW_PIN), SteerController::steerISR, CHANGE);
    
    pwrSteerEncoder.begin();
    pwrSteerEncoder.setClock(100000);
    lastValidSignalTime = 0;
    reset();
}

SteerController* SteerController::instance = nullptr;

void SteerController::reset() {
    //Signals
    lastTime = millis();

    //PID
    integral = 0.0;
    lastError = 0.0;
    pidFiltered = 0;

    //Potentiometer
    int firstPot = analogRead(POTENTIOMETER_PIN);
    potStable = firstPot;
    for (int& reading : potRecentReadings) {
        reading = firstPot;
    }
    powerSteerTarget = mapToClamped(firstPot,POT_RAW_LOW, POT_RAW_HIGH,NORMALIZED_NEG, NORMALIZED_POS);

    disableSteeringMotor();
}

int SteerController::findPotRaw() {
    return analogRead(POTENTIOMETER_PIN);
}

bool SteerController::checkSignal(int steerRaw) {
    return steerRaw >= SERVO_LOW && steerRaw <= SERVO_HIGH;
}

void SteerController::disableSteeringMotor() {
    analogWrite(STEERING_PWM_PIN, LOW);
}
//Interrupt Service Routine for Steering
void SteerController::steerISR() {
    if (instance == nullptr) return;

    if (digitalRead(STEERING_INPUT_RAW_PIN) == HIGH) {
        instance->riseTimeSteer = micros();
    } else {
        unsigned long width = micros() - instance->riseTimeSteer;

        if (width >= SERVO_LOW - 10 && width <= SERVO_HIGH) {
            instance->steerPulseWidth = width;
            instance->lastValidSignalTime = millis();
        }
    }
}

int SteerController::getSteerRaw() {
    noInterrupts();
    int pulseWidth = steerPulseWidth;
    interrupts();

    return pulseWidth;
}

float SteerController::filterPid(float newPid, float oldPid) {
    return PID_FILTER_BETA * oldPid + PID_FILTER_ALPHA * newPid;
}

int SteerController::filterPot(int newPot, int oldPot) {
    if (abs(newPot - oldPot) <= POT_HOLD_THRESHOLD) return oldPot;
    
    return newPot;
}

float SteerController::calculatePID(float target, float actual, float dt) {
    float error = target - actual;
    if (abs(error) < ERROR_THRES) error = 0;

    integral = clamp(integral += error * dt, NORMALIZED_NEG, NORMALIZED_POS);

    float derivative = dt > 0 ? (error - lastError) / dt : 0;
    derivative *= min(1.0f, abs(error) / 100.0f); //smooth derivative when near target (less jitter)
    lastError = error;

    return clamp(KP * error + KI * integral + KD * derivative, NORMALIZED_NEG, NORMALIZED_POS);
}

void SteerController::updateMotorToPIDTarget(float pidTarget) {
    if (abs(pidTarget) < PID_DEADBAND) {
        disableSteeringMotor();
        return;
    }

    int steerPWM = mapToClamped(abs((int) pidTarget), PID_RAW_LOW, PID_RAW_HIGH, PWM_9_BIT_LOW, PWM_9_BIT_HIGH);

    digitalWrite(STEERING_DIR_PIN, (pidTarget >= 0) ? HIGH : LOW);
    analogWrite(STEERING_PWM_PIN, steerPWM);
}

int SteerController::readRegister(SoftwareWire& wire, uint8_t wireAddr, uint8_t registerAddr) {
    wire.beginTransmission(wireAddr);
    wire.write(registerAddr);

    if (wire.endTransmission(false) != SOFTWAREWIRE_NO_ERROR) return -1;
    if (wire.requestFrom(wireAddr, 1) != 1) return -1; //Attempt to read 1 byte from wire

    //Wire buffer value defaults to -1 if no value is read
    return wire.read(); 
}

float SteerController::encoderByteToAngle(uint8_t highByte, uint8_t lowByte) {
    int raw = static_cast<uint16_t>(highByte) << MAG_ENC_HB_SL | lowByte >> MAG_ENC_LB_SR;
    float maxEncoderValue = (float)maxUnsignedInt(BITS_14);

    return raw * (DEGREES_CIRCLE / maxEncoderValue);
}

float SteerController::calcSteerRate(float relativeAngle) {
    float magnitude  = abs(relativeAngle);
    //Only want to deal with positive angles, 2 - 13 degrees mapped to 0.0 - 1.0
    float normalizedMagnitude = mapToClamped(magnitude, WHEEL_DEADBAND_DEG, WHEEL_LIMIT_DEG, 0.0f, 1.0f);
    
    float quadraticSteerRate = K_WHEEL_RATE * normalizedMagnitude * normalizedMagnitude;

    return relativeAngle < 0.0f ? -quadraticSteerRate : quadraticSteerRate;
}


float SteerController::powerSteer(float currentSteerTarget, float dt) {
    int highByte = readRegister(pwrSteerEncoder, MAG_ENC_ADDR, MAG_ENC_HIGH_BYTE_ADDR);
    int lowByte = readRegister(pwrSteerEncoder, MAG_ENC_ADDR, MAG_ENC_LOW_BYTE_ADDR);
    if (highByte < 0 || lowByte < 0) return currentSteerTarget;

    float absoluteAngle = encoderByteToAngle(
        static_cast<uint8_t>(highByte), 
        static_cast<uint8_t>(lowByte)
    );
    float relativeAngle = absoluteAngle - WHEEL_CENTER_DEG;
    float wrappedRelativeAngle = wrapAngle(relativeAngle); 

    float steerRate = calcSteerRate(wrappedRelativeAngle);

    return clamp(
        currentSteerTarget + steerRate * dt,
        NORMALIZED_NEG,
        NORMALIZED_POS
    );
}

float SteerController::RCSteerTarget(int steerRaw) {
    return mapToClamped(
        steerRaw,
        SERVO_LOW,
        SERVO_HIGH,
        NORMALIZED_NEG,
        NORMALIZED_POS
    );
}

void SteerController::onLoop() {
    //Timing
    unsigned long now = millis();
    unsigned long elapsedMs = now - lastTime;
    float dt = elapsedMs / 1000.0f;
    if (controllerType == SteerType::POWER && now - lastTime < ENCODER_READ_MS) return;
    lastTime = now;

    //Steering-Type Dependent Behavior (Remote/Power Steering)
    int steerRaw = getSteerRaw();
    bool sampleInRCRange = checkSignal(steerRaw);
    bool timeoutRCReached = now - lastValidSignalTime > STEER_SIGNAL_TIMEOUT_MS;

    SteerType activeType = 
        sampleInRCRange && !timeoutRCReached //Default to Power Steering if signal timeout reached
            ? SteerType::REMOTE 
            : SteerType::POWER;

    if (controllerType != activeType) {
        reset();
        dt = 0.0f;
        controllerType = activeType;
    }
    
    float steerNormalized;
    if (activeType == SteerType::REMOTE) {
        steerNormalized = RCSteerTarget(steerRaw);
    }
    else {
        powerSteerTarget = powerSteer(powerSteerTarget, dt);
        steerNormalized = powerSteerTarget;
    }

    //Potentiometer Calculations
    int potRaw = findPotRaw();
    pushFixedArray(potRaw, potRecentReadings, sizeof(potRecentReadings)/sizeof(potRecentReadings[0]));

    int avgClosestPot = averageClosest(
        potRecentReadings[0], 
        potRecentReadings[1], 
        potRecentReadings[2]
    );
    potStable = filterPot(avgClosestPot, potStable);
    float potNormalized = mapToClamped(potStable, POT_RAW_LOW, POT_RAW_HIGH, NORMALIZED_NEG, NORMALIZED_POS);
    
    //PID Calculations
    float pidTarget = calculatePID(steerNormalized, potNormalized, dt);
    pidFiltered = filterPid(pidTarget, pidFiltered);
    
    updateMotorToPIDTarget(pidFiltered);
}