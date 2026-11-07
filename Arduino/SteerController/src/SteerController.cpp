#include "SteerController.h"
#include "ControllerUtils.h"
#include "Arduino.h"
#include "SteeringConstants.h"
#include "HandlerConstants.h"

void SteerController::init() {
    pinMode(POTENTIOMETER_PIN, INPUT);
    pinMode(STEERING_INPUT_RAW_PIN, INPUT);

    pinMode(STEERING_PWM_PIN, OUTPUT);
    pinMode(STEERING_DIR_PIN, OUTPUT);
    pinMode(CLUTCH_PIN, OUTPUT);

    instance = this;
    attachInterrupt(digitalPinToInterrupt(STEERING_INPUT_RAW_PIN), SteerController::steerISR, CHANGE);
    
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
    for (int& reading : potRecentReadings) {
        reading = firstPot;
    }

    disableSteeringMotor();
}

void SteerController::handleNoSignal() {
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

bool SteerController::checkSignal(int steerRaw) {
    return steerRaw >= SERVO_LOW && steerRaw <= SERVO_HIGH;
}

void SteerController::disableSteeringMotor(bool clutch = true) {
    if (clutch) updateClutchState(LOW);
    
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

void SteerController::onLoop() {
    unsigned long now = millis();
    steerRaw = getSteerRaw();
    bool validSample = checkSignal(steerRaw);
    
    if (now - lastValidSignalTime > STEER_SIGNAL_TIMEOUT_MS) { 
        Serial.println(now - lastValidSignalTime);
        handleNoSignal();
        return;
    }

    if (!validSample) return;
    //if (now - lastTime < STEER_MOTOR_DELAY) return; use for delay if needed for motor ramping

    float dt = (now - lastTime) / 1000.0;
    lastTime = now;
    if (!lastClutchState) updateClutchState(HIGH); 

    //Find pot position, normalize potentiometer and steering
    int potRaw = findPotRaw();
    pushFixedArray(potRaw, potRecentReadings, sizeof(potRecentReadings));
    int avgClosestPot = averageClosest(
        potRecentReadings[0], 
        potRecentReadings[1], 
        potRecentReadings[2]
    );

    potStable = filterPot(avgClosestPot, potStable);
    potNormalized = mapToClamped(potStable, POT_RAW_LOW, POT_RAW_HIGH, NORMALIZED_NEG, NORMALIZED_POS);
    steerNormalized = mapToClamped(steerRaw, SERVO_LOW, SERVO_HIGH, NORMALIZED_NEG, NORMALIZED_POS);
    
    float pidTarget = calculatePID(steerNormalized, potNormalized, dt);
    pidFiltered = filterPid(pidTarget, pidFiltered);
    
    updateMotorToPIDTarget(pidFiltered);
    //Debugging
    Serial.print(potNormalized);
    Serial.print(" ");
    Serial.print(potNormalized + pidFiltered);
}