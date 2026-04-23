#include "SteerController.h"
#include "ControllerUtils.h"
#include "Arduino.h"

void SteerController::init() {
    Serial.begin(115200);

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

    analogWrite(STEERING_PWM_PIN, 0);
    updateClutchState(LOW);
}

/** Resets PID built values and turns off the clutch/steering motor.*/
void SteerController::handleNoSignal() {
    signal = false;
    integral = 0.0;
    lastError = 0.0;

    analogWrite(STEERING_PWM_PIN, 0);

    //Sending no power to clutch (should) never cause it to randomly re-activate
    updateClutchState(LOW);
}

/** Blocking, stately clutch updates to prevent attempting to set the clutch to on if already on.
* @param {bool} state - The state to attempt to set the clutch to (LOW/HIGH).
* @note Attempted fix to an issue where the clutch would repeatedly turn on/off despite only sending a HIGH signal repeatedly.
*/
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

/** Determines if the steering controller has signal from the RC controller by checking an acceptable range.
* @param {number} steerRaw - The raw RC PWM signal from the back motor Arduino.
* @returns {bool} Whether an acceptable signal is curently being received via the back motor Arduino.
*/
bool SteerController::checkSignal(int steerRaw) {
    return steerRaw >= RC_RAW_LOW && steerRaw <= RC_RAW_HIGH;
}

/** Filters potentiometer using weighted (Alpha/Beta weightings) old and new values.
* @param {int} newPot - The new raw potentiometer value being read.
* @param {float} filteredPot - The old filtered potentiometer value considered stable.
* @returns The last stable potentiometer value, or the filtered value if it was above the threshold.
*/
int SteerController::filterPot(int newPot, float filteredPot) {
    int filtered = (int) (POT_ALPHA * newPot + (1.0 - POT_ALPHA) * filteredPot);

    if (abs(filtered - potStable) <= POT_HOLD_THRESHOLD) return potStable;
    
    potStable = filtered;
    return filtered;
}

/** Filters PID using weighted (Alpha/Beta weightings) old and new values.
* @param {float} newPid - The new calculated value of PID.
* @param {float} oldPid - The previous accepted value of PID.
* @returns {float} The filtered PID value.
*/
float SteerController::filterPid(float newPid, float oldPid) {
    return PID_FILTER_BETA * oldPid + PID_FILTER_ALPHA * newPid;
}

/** Calculates PID (Proportion-Integral-Derivative) for more accurate steering tuning.
* @param {float} target - The target/"wanted" normalized value the potentiometer should be at.
* @param {float} actual - The current normalized value of the potentiometer.
* @param {float} dt - The last time that PID was calculated (used in derivative calculation).
*/
float SteerController::calculatePID(float target, float actual, float dt) {
    float error = target - actual;
    if (abs(error) < ERROR_THRES) error = 0;

    integral = clamp(integral += error * dt, NORMALIZED_NEG, NORMALIZED_POS);

    float derivative = dt > 0 ? (error - lastError) / dt : 0;
    derivative *= min(1.0f, abs(error) / 100.0f); //smooth derivative when near target (less jitter)
    lastError = error;

    return clamp(KP * error + KI * integral + KD * derivative, NORMALIZED_NEG, NORMALIZED_POS);
}

/** Updates the motor based on the next PID target, unless it falls within the deadband region.
* @param {float} pidTarget - The target potentiometer to move the wheel to.
* @note If the target is less than the deadband, the motor is disengaged (to prevent small motor movements that may disconnect wires due to vibrations).
*/
void SteerController::updateMotor(float pidTarget) {
    if (abs(pidTarget) < PID_DEADBAND) {
        updateClutchState(LOW); //Determine if this is necessary in testing
        analogWrite(STEERING_PWM_PIN, LOW);
        return;
    }

    int steerPWM = clamp(map(abs((int) pidTarget), PID_RAW_LOW, PID_RAW_HIGH, PWM_9_BIT_LOW, PWM_9_BIT_HIGH), PWM_9_BIT_LOW, PWM_9_BIT_HIGH);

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
    
    if (now - lastValidSignalTime > SIGNAL_TIMEOUT_MS) { 
        Serial.println(now - lastValidSignalTime);
        handleNoSignal();
        return;
    }

    if (!validSample) return;
    if (now - lastTime < DELAY) return;

    float dt = (now - lastTime) / 1000.0;
    lastTime = now;

    if (!lastClutchState) updateClutchState(HIGH); 

    //Find pot position, normalize potentiometer and steering
    potRaw = findPotRaw();
    potFiltered = filterPot(potRaw, potFiltered);
    potNormalized = clamp(map(potFiltered, POT_RAW_LOW, POT_RAW_HIGH, NORMALIZED_NEG, NORMALIZED_POS), NORMALIZED_NEG, NORMALIZED_POS);
    steerNormalized = clamp(map(steerRaw, RC_RAW_LOW, RC_RAW_HIGH, NORMALIZED_NEG, NORMALIZED_POS), NORMALIZED_NEG, NORMALIZED_POS);
    
    float pidTarget = calculatePID(steerNormalized, potNormalized, dt);
    pidFiltered = filterPid(pidTarget, pidFiltered);
    updateMotor(pidFiltered);
}