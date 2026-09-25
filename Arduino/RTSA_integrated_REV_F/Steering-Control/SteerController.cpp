#include "SteerController.h"
#include "ControllerUtils.h"
#include "Arduino.h"
#include <SteeringConstants.h>
#include <HandlerConstants.h>

void SteerController::init() {
    pinMode(POTENTIOMETER_PIN, INPUT);
    pinMode(STEERING_INPUT_RAW_PIN, INPUT);

    pinMode(STEERING_PWM_PIN, OUTPUT);
    pinMode(STEERING_DIR_PIN, OUTPUT);
    pinMode(CLUTCH_PIN, OUTPUT);
    
    lastValidSignalTime = 0;
    reset();
}

void SteerController::reset() {
    //Signals
    signal = false;
    lastTime = millis();

    //PID
    integral = 0.0;
    lastError = 0.0;
    pidFiltered = 0;

    //Potentiometer
    int firstPot = analogRead(POTENTIOMETER_PIN);
    potFiltered = firstPot;
    potStable = firstPot;

    disableSteeringMotor();
}

void SteerController::handleNoSignal() {
    signal = false;
    integral = 0.0;
    lastError = 0.0;

    //Sending no power to clutch (should) never cause it to randomly re-activate
    disableSteeringMotor();
}

void SteerController::updateClutchState(bool state) {
    if (state == lastClutchState) return;

    lastClutchState = state;
    digitalWrite(CLUTCH_PIN, state);
}

int SteerController::findPotRaw() {
    return analogRead(POTENTIOMETER_PIN);
}

int SteerController::findSteerRaw() {
    return pulseIn(STEERING_INPUT_RAW_PIN, HIGH, 25000);
}

bool SteerController::checkSignal(int steerRaw) {
    return steerRaw >= SERVO_LOW && steerRaw <= SERVO_HIGH;
}

void SteerController::disableSteeringMotor() {
    updateClutchState(LOW);
    analogWrite(STEERING_PWM_PIN, LOW);
}

int SteerController::filterPot(int newPot, float filteredPot) {
    int filtered = (int) (POT_ALPHA * newPot + (1.0 - POT_ALPHA) * filteredPot);
    if (abs(filtered - potStable) <= POT_HOLD_THRESHOLD) return potStable;
    
    potStable = filtered;
    return filtered;
}

float SteerController::filterPid(float newPid, float oldPid) {
    return PID_FILTER_BETA * oldPid + PID_FILTER_ALPHA * newPid;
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

void SteerController::onLoop() {
    unsigned long now = millis();
    int raw = findSteerRaw();
    bool validSample = (raw != 0) && checkSignal(raw);

    if (validSample && potFiltered >= POT_RAW_LOW) { //Filtering 0-signals or signals outside of ranges while still enabling timer
        steerRaw = raw;
        signal = true;
        lastValidSignalTime = now;
    }
    else signal = false;
    
    if (now - lastValidSignalTime > STEER_SIGNAL_TIMEOUT_MS) { 
        Serial.println(now - lastValidSignalTime);
        handleNoSignal();
        return;
    }

    if (!validSample) return;
    if (now - lastTime < STEER_MOTOR_DELAY) return;

    float dt = (now - lastTime) / 1000.0;
    lastTime = now;
    if (!lastClutchState) updateClutchState(HIGH); 

    //Find pot position, normalize potentiometer and steering
    potRaw = findPotRaw();
    potFiltered = filterPot(potRaw, potFiltered);
    potNormalized = mapToClamped(potFiltered, POT_RAW_LOW, POT_RAW_HIGH, NORMALIZED_NEG, NORMALIZED_POS);
    steerNormalized = mapToClamped(steerRaw, SERVO_LOW, SERVO_HIGH, NORMALIZED_NEG, NORMALIZED_POS);
    
    float pidTarget = calculatePID(steerNormalized, potNormalized, dt);
    pidFiltered = filterPid(pidTarget, pidFiltered);
    updateMotorToPIDTarget(pidFiltered);
}