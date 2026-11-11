#include "SteerController.h"
#include "ControllerUtils.h"
#include "Arduino.h"
#include "SteeringConstants.h"
#include "HandlerConstants.h"
#include "SoftwareWire.h"
#include "Wire.h"

void SteerController::init() {
    pinMode(STEERING_PWM_PIN, OUTPUT);
    pinMode(STEERING_DIR_PIN, OUTPUT);
    
    Wire.begin();
    Wire.setClock(100000);
    Wire.setWireTimeout(25000, true);
    softwareWire.begin();
    softwareWire.setClock(100000);
    softwareWire.setTimeout(25000);

    lastValidSignalTime = 0;
    reset();
}

void SteerController::reset() {
    //Signals
    lastTime = millis();

    //PID
    integral = 0.0;
    lastError = 0.0;
    pidFiltered = 0.0;

    //Front Wheel Position Target
    int firstFrontWheelPosRaw = frontWheelPosition();
    if (firstFrontWheelPosRaw < WHEEL_POS_RAW_LOW || firstFrontWheelPosRaw > WHEEL_POS_RAW_HIGH) {
        firstFrontWheelPosRaw = (WHEEL_POS_RAW_LOW + WHEEL_POS_RAW_HIGH) / 2;
    }
    powerSteerTarget = -mapToClamped(firstFrontWheelPosRaw, WHEEL_POS_RAW_LOW, WHEEL_POS_RAW_HIGH, NORMALIZED_NEG, NORMALIZED_POS);

    disableSteeringMotor();
}

bool SteerController::checkSignal(int steerRaw) {
    return steerRaw >= SERVO_LOW && steerRaw <= SERVO_HIGH;
}

void SteerController::disableSteeringMotor() {
    analogWrite(STEERING_PWM_PIN, LOW);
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
    float magnitude = abs(pidTarget);
    bool motorActive = magnitude >= MOTOR_ENGAGE_THRES;
    if (magnitude <= MOTOR_DISENGAGE_THRES) motorActive = false;

    if(!motorActive) {
        disableSteeringMotor();
        return;
    }

    int steerPWM = mapToClamped(abs((int) pidTarget), PID_RAW_LOW, PID_RAW_HIGH, PWM_9_BIT_LOW, PWM_9_BIT_HIGH);

    digitalWrite(STEERING_DIR_PIN, (pidTarget >= 0) ? HIGH : LOW);
    analogWrite(STEERING_PWM_PIN, steerPWM);
}


template<size_t N, typename Bus>
I2CPacket<N> SteerController::readI2CBus(Bus& bus, uint8_t addr, int regAddr) {
    static_assert(N > 0 && N <= 255, "I2CPacket size must be within 1-255 bytes");
    I2CPacket<N> packet{};

    if (regAddr < -1 || regAddr > 255) return packet;

    if (regAddr != -1) {
        bus.beginTransmission(addr);
        bus.write(static_cast<uint8_t>(regAddr));
        if (bus.endTransmission(false) != 0) return packet;
    }

    if (bus.requestFrom(addr, static_cast<uint8_t>(N)) != N) return packet;

    for (size_t i = 0; i < N; ++i) {
        int value = bus.read();
        if (value < 0) return packet;

        packet.data[i] = static_cast<uint8_t>(value);
    }

    packet.valid = true;
    return packet;
}


int SteerController::rawMT6701Value(uint8_t highByte, uint8_t lowByte) {
    return static_cast<uint16_t>(highByte) << MAG_ENC_HB_SL | lowByte >> MAG_ENC_LB_SR;
}

float SteerController::MT6701ByteToAngle(uint8_t highByte, uint8_t lowByte) {
    int raw = rawMT6701Value(highByte, lowByte);
    float maxEncoderValue = (float)maxUnsignedInt(BITS_14);

    return raw * (DEGREES_CIRCLE / maxEncoderValue);
}

float SteerController::calcSteerRate(float relativeAngle) {
    float magnitude  = abs(relativeAngle);
    //Only want to deal with positive angles, 2 - 13 degrees mapped to 0.0 - 1.0
    float normalizedMagnitude = mapToClamped(magnitude, WHEEL_DEADBAND_DEG_LOW, WHEEL_DEADBAND_DEG_HIGH, 0.0f, 1.0f);
    
    float response = K_WHEEL_RATE_CENTER * normalizedMagnitude + K_WHEEL_RATE_EDGE * normalizedMagnitude * normalizedMagnitude * normalizedMagnitude;
    float rate = K_WHEEL_RATE * response;

    return relativeAngle < 0.0f
        ? -rate
        : rate;
}

int SteerController::frontWheelPosition() {
    MT6701Packet packet = readI2CBus<2>(Wire, MAG_ENC_ADDR, MAG_ENC_HB_ADDR);
    if (!packet.valid) return -1;

    return rawMT6701Value(packet.data[0], packet.data[1]);
}

I2CSteerPacket SteerController::getSteerPacket() {
    I2CSteerPacket packet = readI2CBus<3>(softwareWire, STEER_I2C_ADDR, -1);
    return packet;
}

int SteerController::getSteerRaw(uint8_t lowByte, uint8_t highByte) {
    return static_cast<uint16_t>(lowByte) | static_cast<uint16_t>(highByte) << 8;
}

float SteerController::powerSteer(float currentSteerTarget, float dt) {
    MT6701Packet packet = readI2CBus<2>(softwareWire, MAG_ENC_ADDR, MAG_ENC_HB_ADDR);
    if (!packet.valid) return currentSteerTarget;

    float absoluteAngle = MT6701ByteToAngle(
        static_cast<uint8_t>(packet.data[0]), 
        static_cast<uint8_t>(packet.data[1])
    );
    float relativeAngle = absoluteAngle - PWR_STEER_CENTER_DEG;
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
    I2CSteerPacket steerPacket = getSteerPacket();
    int steerRaw = -1;
    if (steerPacket.valid) steerRaw = getSteerRaw(steerPacket.data[0], steerPacket.data[1]);

    bool sampleInRCRange = checkSignal(steerRaw);
    if (sampleInRCRange) lastValidSignalTime = now;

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

    //Front Wheel Position Target Calculations
    int frontWheelPosRaw = frontWheelPosition();
    float frontWheelPosNormalized = mapToClamped(frontWheelPosRaw, WHEEL_POS_RAW_LOW, WHEEL_POS_RAW_HIGH, NORMALIZED_NEG, NORMALIZED_POS);

    //PID Calculations
    float pidTarget = calculatePID(-steerNormalized, frontWheelPosNormalized, dt);
    pidFiltered = pidFiltered * PID_FILTER_BETA + pidTarget * PID_FILTER_ALPHA;
    
    updateMotorToPIDTarget(pidFiltered);
    static unsigned long lastTelemetryPrint = 0;
    if (now - lastTelemetryPrint < 100UL) return;
    lastTelemetryPrint = now;

    Serial.print(F("\tTarget: "));
    Serial.print(-steerNormalized, 2);

    Serial.print(F("\tActual: "));
    Serial.print(frontWheelPosNormalized, 2);

    Serial.print(F("\tError: "));
    Serial.print(pidTarget - frontWheelPosNormalized, 2);

    Serial.print(F("\tdtMs: "));
    Serial.print(dt * 1000.0f, 2);

    Serial.print(F("\tError: "));
    Serial.print(steerNormalized - frontWheelPosNormalized, 2);

    Serial.print(F("\tIntegral: "));
    Serial.print(integral, 2);


}
