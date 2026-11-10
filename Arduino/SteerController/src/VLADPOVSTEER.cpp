#include <SoftwareWire.h>

// ===== PINS =====
const int RC_STEER_PIN = 2;
const int POT_PIN = A0;

const int DIR_PIN = 8;
const int STEER_PWM_PIN = 10;

// ===== STEERING WHEEL ENCODER =====
SoftwareWire wheelEncoder(4, 5); // SDA D4, SCL D5

const byte MT6701_ADDR = 0x06;

const float WHEEL_CENTER_DEG = 257.37;
const float WHEEL_DEADBAND_DEG = 2.0;
const float WHEEL_LIMIT_DEG = 13.0;

const int WHEEL_DIRECTION = 1;

// ===== WHEEL P CONTROLLER =====
float KpWheel = 20000.0;

float wheelAngle = 0.0;
float wheelRate = 0.0;

float manualTarget = 0.0;
float activeTarget = 0.0;

bool encoderOK = false;

unsigned long lastEncoderRead = 0;

const unsigned long ENCODER_READ_MS = 5;

// ===== RC =====
volatile unsigned long riseTimeSteer = 0;
volatile unsigned long lastValidPulseUs = 0;
volatile int pulseSteer = 0;

const int RC_MIN_US = 1100;
const int RC_MAX_US = 1900;

const int MANUAL_MIN_US = 750;
const int MANUAL_MAX_US = 850;

const unsigned long RC_TIMEOUT_US = 100000UL;

int steerMapped = 0;
int steerFiltered = 0;

// ===== MODE DETECTION =====
const int AVG_COUNT = 20;

int pulseBuffer[AVG_COUNT];

int pulseIndex = 0;
long pulseSum = 0;

bool pulseBufferFilled = false;

bool previousSignalOK = false;
bool previousManualActive = false;

// ===== POT =====
int potRaw = 0;
int potFilteredRaw = 0;

int potMappedBeforeFilter = 0;
int potMappedAfterFilter = 0;

// ===== POT FILTER HISTORY =====
int pot1 = 0;
int pot2 = 0;
int lastStablePot = 0;

// ===== PID =====
float Kp = 10.0;
float Ki = 0.1;
float Kd = 0.5;

float integral = 0.0;
float lastError = 0.0;

int motorCommand = 0;

// ===== FILTER SETTINGS =====
const int FILTER_THRESHOLD = 10;
const int POT_HOLD_THRESHOLD = 5;

// ===== MOTOR PWM =====
int currentPWM = 0;
int maxPWM = 0;

// ===== TIMERS =====
unsigned long lastPidTimeUs = 0;

const unsigned long PID_INTERVAL_US = 1000UL;

// ============================================
// MAP RC
// ============================================

int mapRC(int pulse) {

  pulse = constrain(
    pulse,
    RC_MIN_US,
    RC_MAX_US
  );

  return map(
    pulse,
    RC_MIN_US,
    RC_MAX_US,
    -1000,
    1000
  );
}

// ============================================
// MAP POT
// ============================================

int mapPot(int value) {

  value = constrain(value, 137, 824);

  return map(
    value,
    137,
    824,
    -1000,
    1000
  );
}

// ============================================
// HOLD FILTER
// ============================================

int holdFilter(
  int newValue,
  int oldValue,
  int threshold
) {

  if (abs(newValue - oldValue) <= threshold) {
    return oldValue;
  }

  return newValue;
}

// ============================================
// POT FILTER: CLOSEST TWO OF THREE
// ============================================

int filterPot3(int a, int b, int c) {

  if (abs(a - b) <= abs(a - c) &&
      abs(a - b) <= abs(b - c)) {

    return (a + b + 1) / 2;
  }

  if (abs(a - c) <= abs(b - c)) {

    return (a + c + 1) / 2;
  }

  return (b + c + 1) / 2;
}

// ============================================
// RC MOVING AVERAGE
// ============================================

void addPulseToAverage(int newPulse) {

  pulseSum -= pulseBuffer[pulseIndex];

  pulseBuffer[pulseIndex] = newPulse;

  pulseSum += newPulse;

  pulseIndex++;

  if (pulseIndex >= AVG_COUNT) {

    pulseIndex = 0;
    pulseBufferFilled = true;
  }
}

int getPulseAverage() {

  if (pulseBufferFilled) {
    return pulseSum / AVG_COUNT;
  }

  if (pulseIndex == 0) {
    return 0;
  }

  return pulseSum / pulseIndex;
}

void resetPulseAverage() {

  pulseIndex = 0;
  pulseSum = 0;
  pulseBufferFilled = false;

  for (int i = 0; i < AVG_COUNT; i++) {
    pulseBuffer[i] = 0;
  }
}

// ============================================
// RC INTERRUPT
// FIXED: IGNORE INVALID PULSES
// ============================================

void isrSteer() {

  if (digitalRead(RC_STEER_PIN) == HIGH) {

    riseTimeSteer = micros();

  } else {

    unsigned long nowUs = micros();

    unsigned long width =
      nowUs - riseTimeSteer;

    // ===== MANUAL MODE: 750...850 us =====
    bool validManual =
      width >= MANUAL_MIN_US &&
      width <= MANUAL_MAX_US;

    // ===== RC MODE: 1100...1900 us =====
    bool validRC =
      width >= RC_MIN_US &&
      width <= RC_MAX_US;

    // ===== ACCEPT ONLY VALID MODES =====
    if (validManual || validRC) {

      pulseSteer = (int)width;

      lastValidPulseUs = nowUs;
    }

    // All other pulse widths are ignored.
    // The previous valid value is preserved.
  }
}

// ============================================
// READ MT6701 REGISTER
// ============================================

bool readWheelRegister(byte reg, byte &value) {

  wheelEncoder.beginTransmission(MT6701_ADDR);

  wheelEncoder.write(reg);

  if (wheelEncoder.endTransmission(false) != 0) {
    return false;
  }

  if (wheelEncoder.requestFrom(
        MT6701_ADDR, (byte)1) != 1) {

    return false;
  }

  value = wheelEncoder.read();

  return true;
}

// ============================================
// UPDATE WHEEL ENCODER
// ============================================

bool updateWheelEncoder() {

  byte highByte;
  byte lowByte;

  if (!readWheelRegister(0x03, highByte)) {
    return false;
  }

  if (!readWheelRegister(0x04, lowByte)) {
    return false;
  }

  int raw =
    ((int)highByte << 6) |
    (lowByte >> 2);

  float absoluteDeg =
    raw * (360.0 / 16384.0);

  float difference =
    absoluteDeg - WHEEL_CENTER_DEG;

  // Handle 0/360 crossing
  if (difference > 180.0) {
    difference -= 360.0;
  }

  if (difference < -180.0) {
    difference += 360.0;
  }

  wheelAngle =
    difference * WHEEL_DIRECTION;

  return true;
}

// ============================================
// QUADRATIC WHEEL RATE
// ============================================

float calculateWheelRate(float angle) {

  float magnitude = abs(angle);

  // ===== DEADBAND +/-2 DEGREES =====
  if (magnitude <= WHEEL_DEADBAND_DEG) {
    return 0.0;
  }

  // ===== LIMIT +/-13 DEGREES =====
  magnitude = constrain(
    magnitude,
    WHEEL_DEADBAND_DEG,
    WHEEL_LIMIT_DEG
  );

  // ===== NORMALIZE 2...13 TO 0...1 =====
  float normalized =
    (magnitude - WHEEL_DEADBAND_DEG) /
    (WHEEL_LIMIT_DEG - WHEEL_DEADBAND_DEG);

  // ===== QUADRATIC CURVE =====
  float rate =
    KpWheel * normalized * normalized;

  // ===== DIRECTION =====
  if (angle < 0.0) {
    rate = -rate;
  }

  return rate;
}

// ============================================
// STOP MOTOR
// ============================================

void stopMotor() {

  analogWrite(STEER_PWM_PIN, 0);

  currentPWM = 0;
  motorCommand = 0;

  integral = 0.0;
  lastError = 0.0;

  wheelRate = 0.0;
}

// ============================================
// SETUP
// ============================================

void setup() {

  // ===== PINS =====
  pinMode(RC_STEER_PIN, INPUT);
  pinMode(POT_PIN, INPUT);

  pinMode(DIR_PIN, OUTPUT);
  pinMode(STEER_PWM_PIN, OUTPUT);

  digitalWrite(DIR_PIN, LOW);
  analogWrite(STEER_PWM_PIN, 0);

  // ===== ENCODER =====
  wheelEncoder.begin();
  wheelEncoder.setClock(100000);

  encoderOK = updateWheelEncoder();

  // ===== RC INTERRUPT =====
  attachInterrupt(
    digitalPinToInterrupt(RC_STEER_PIN),
    isrSteer,
    CHANGE
  );

  // ===== INITIALIZE POT FILTERS =====
  int firstPotRaw = analogRead(POT_PIN);

  pot1 = firstPotRaw;
  pot2 = firstPotRaw;

  potRaw = firstPotRaw;
  potFilteredRaw = firstPotRaw;

  potMappedBeforeFilter =
    mapPot(firstPotRaw);

  potMappedAfterFilter =
    mapPot(firstPotRaw);

  lastStablePot = potMappedAfterFilter;

  // ===== INITIALIZE RC AVERAGE =====
  resetPulseAverage();

  // ===== TIMERS =====
  lastPidTimeUs = micros();
  lastEncoderRead = millis();
}

// ============================================
// MAIN LOOP
// ============================================

void loop() {

  // ==========================================
  // READ RC
  // ==========================================

  noInterrupts();

  int pulseNow = pulseSteer;

  unsigned long pulseTime =
    lastValidPulseUs;

  interrupts();

  bool rcSignalOk =
    (pulseTime != 0 &&
     (unsigned long)(micros() - pulseTime)
       <= RC_TIMEOUT_US);

  // ==========================================
  // RC MOVING AVERAGE
  // 20 LOOP ITERATIONS
  // ==========================================

  if (rcSignalOk &&
      ((pulseNow >= MANUAL_MIN_US &&
        pulseNow <= MANUAL_MAX_US) ||
       (pulseNow >= RC_MIN_US &&
        pulseNow <= RC_MAX_US))) {

    addPulseToAverage(pulseNow);
  }

  if (!rcSignalOk && previousSignalOK) {
    resetPulseAverage();
  }

  previousSignalOK = rcSignalOk;

  int pulseAvg = getPulseAverage();

  // ==========================================
  // MODE DETECTION
  // ==========================================

  bool manualMode =
    rcSignalOk &&
    pulseAvg >= MANUAL_MIN_US &&
    pulseAvg <= MANUAL_MAX_US;

  bool rcMode =
    rcSignalOk &&
    pulseAvg >= RC_MIN_US &&
    pulseAvg <= RC_MAX_US;

  // ==========================================
  // ORIGINAL RC MAP + HOLD FILTER
  // ==========================================

  if (rcMode &&
      pulseNow >= RC_MIN_US &&
      pulseNow <= RC_MAX_US) {

    steerMapped = mapRC(pulseNow);

    steerFiltered = holdFilter(
      steerMapped,
      steerFiltered,
      FILTER_THRESHOLD
    );
  }

  // ==========================================
  // ORIGINAL POT RAW
  // ==========================================

  potRaw = analogRead(POT_PIN);

  // ==========================================
  // ORIGINAL POT FILTER
  // ==========================================

  potFilteredRaw = filterPot3(
    pot1,
    pot2,
    potRaw
  );

  pot1 = pot2;
  pot2 = potRaw;

  // ==========================================
  // ORIGINAL POT MAPPING
  // ==========================================

  potMappedBeforeFilter =
    mapPot(potRaw);

  int potMappedClean =
    mapPot(potFilteredRaw);

  potMappedAfterFilter = holdFilter(
    potMappedClean,
    lastStablePot,
    POT_HOLD_THRESHOLD
  );

  lastStablePot = potMappedAfterFilter;

  // ==========================================
  // READ STEERING ENCODER EVERY 5 MS
  // ==========================================

  unsigned long nowMs = millis();

  if (nowMs - lastEncoderRead >= ENCODER_READ_MS) {

    lastEncoderRead = nowMs;

    encoderOK = updateWheelEncoder();
  }

  // ==========================================
  // ENTER MANUAL MODE
  // ==========================================

  bool manualActive =
    manualMode && encoderOK;

  if (manualActive && !previousManualActive) {

    manualTarget = potMappedAfterFilter;

    integral = 0.0;
    lastError = 0.0;
  }

  previousManualActive = manualActive;

  // ==========================================
  // PID TIME USING MICROSECONDS
  // ==========================================

  unsigned long nowUs = micros();

  unsigned long deltaUs =
    nowUs - lastPidTimeUs;

  bool controlOK =
    rcMode || manualActive;

  // ==========================================
  // MOTOR SAFETY
  // ==========================================

  if (!controlOK) {

    stopMotor();

    lastPidTimeUs = nowUs;

  } else if (deltaUs >= PID_INTERVAL_US) {

    // ===== UPDATE TIMER =====
    lastPidTimeUs = nowUs;

    // ===== MICROSECONDS TO SECONDS =====
    float dt = deltaUs / 1000000.0f;

    // ========================================
    // TARGET SELECTION
    // ========================================

    if (manualActive) {

      // ===== QUADRATIC RATE =====
      wheelRate =
        calculateWheelRate(wheelAngle);

      // ===== INTEGRATE TARGET =====
      manualTarget += wheelRate * dt;

      // ===== TARGET LIMITS =====
      manualTarget = constrain(
        manualTarget,
        -1000.0,
        1000.0
      );

      activeTarget = manualTarget;

    } else {

      wheelRate = 0.0;

      activeTarget = steerFiltered;
    }

    // ========================================
    // ORIGINAL PID
    // ========================================

    float target = activeTarget;

    float actual = potMappedAfterFilter;

    float error = target - actual;

    // ===== INTEGRAL =====
    integral += error * dt;

    integral = constrain(
      integral,
      -1000.0,
      1000.0
    );

    // ===== DERIVATIVE =====
    float derivative =
      (error - lastError) / dt;

    lastError = error;

    // ===== PID OUTPUT =====
    float pidOutput =
      Kp * error +
      Ki * integral +
      Kd * derivative;

    pidOutput = constrain(
      pidOutput,
      -1000.0,
      1000.0
    );

    motorCommand = (int)pidOutput;

    // ========================================
    // ORIGINAL MOTOR DIRECTION
    // ========================================

    digitalWrite(
      DIR_PIN,
      (motorCommand >= 0) ? LOW : HIGH
    );

    // ========================================
    // ORIGINAL MOTOR PWM
    // ========================================

    currentPWM = map(
      abs(motorCommand),
      0,
      1000,
      0,
      255
    );

    currentPWM = constrain(
      currentPWM,
      0,
      255
    );

    analogWrite(STEER_PWM_PIN, currentPWM);

    // ===== TRACK MAXIMUM PWM =====
    if (currentPWM > maxPWM) {
      maxPWM = currentPWM;
    }
  }
}