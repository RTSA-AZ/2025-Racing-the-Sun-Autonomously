
#include <SoftwareWire.h>

// ===== PINS =====
const int RC_STEER_PIN = 2;
const int POT_PIN = A0;

const int DIR_PIN = 8;
const int STEER_PWM_PIN = 10;
const int CLUTCH_PIN = 12;

const bool CLUTCH_ENABLED = true;

// ===== STEERING WHEEL ENCODER =====
SoftwareWire encoder(4, 5); // SDA D4, SCL D5

const byte MT6701_ADDR = 0x06;

const float WHEEL_CENTER = 257.37;
const float WHEEL_LIMIT = 13.0;
const float WHEEL_DEADBAND = 2.0;

// Separate P gain for steering wheel
float KpWheel = 200.0;

const int WHEEL_DIRECTION = 1;

float wheelAbsolute = 0;
float wheelAngle = 0;
float wheelRate = 0;

float manualTarget = 0;
float steeringTarget = 0;

bool encoderOK = false;
bool previousManualMode = false;

unsigned long lastEncoderRead = 0;

// ===== RC =====
volatile unsigned long riseTimeSteer = 0;
volatile unsigned long lastValidPulseUs = 0;
volatile int pulseSteer = 0;

const int RC_MIN_US = 1100;
const int RC_MAX_US = 1900;

const int RELAY_OFF_MIN_US = 750;
const int RELAY_OFF_MAX_US = 850;

const unsigned long RC_TIMEOUT_US = 100000UL;

int steerMapped = 0;
int steerFiltered = 0;

bool manualMode = false;
bool rcMode = false;
bool rcSignalOk = false;

// ===== POT =====
int potRaw = 0;
int potMappedBeforeFilter = 0;
int potMappedAfterFilter = 0;

int POT_HOLD_THRESHOLD = 3;
int lastStablePot = 0;

// ===== PID =====
float Kp = 15.0;
float Ki = 0.0;
float Kd = 0.0;

float integral = 0.0;
float lastError = 0.0;

int motorCommand = 0;

// ===== FILTER SETTINGS =====
const int FILTER_THRESHOLD = 12;

// ===== TIMERS =====
unsigned long lastPidTime = 0;
unsigned long lastPrint = 0;

// ===== MOVING AVERAGE =====
const int AVG_COUNT = 20;

int pulseBuffer[AVG_COUNT];
int pulseIndex = 0;
long pulseSum = 0;
bool pulseBufferFilled = false;

// ===== SERIAL COMMAND BUFFER =====
String serialLine = "";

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

  value = constrain(value, 197, 895);

  return map(
    value,
    197,
    895,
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
// POT FILTER
// ============================================
int filterPotMapped(int newMappedValue) {

  int filtered = holdFilter(
    newMappedValue,
    lastStablePot,
    POT_HOLD_THRESHOLD
  );

  lastStablePot = filtered;

  return filtered;
}

// ============================================
// MOVING AVERAGE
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

// ============================================
// RC INTERRUPT
// ============================================
void isrSteer() {

  if (digitalRead(RC_STEER_PIN) == HIGH) {

    riseTimeSteer = micros();

  } else {

    unsigned long nowUs = micros();

    unsigned long width =
      nowUs - riseTimeSteer;

    if (width >= RELAY_OFF_MIN_US &&
        width <= RC_MAX_US) {

      pulseSteer = (int)width;
      lastValidPulseUs = nowUs;
    }
  }
}

// ============================================
// READ ENCODER REGISTER
// ============================================
bool readRegister(byte reg, byte &value) {

  encoder.beginTransmission(MT6701_ADDR);
  encoder.write(reg);

  if (encoder.endTransmission(false) != 0) {
    return false;
  }

  if (encoder.requestFrom(
        MT6701_ADDR, (byte)1) != 1) {
    return false;
  }

  value = encoder.read();

  return true;
}

// ============================================
// READ MT6701
// ============================================
bool readAngle(int &angle) {

  byte highByte;
  byte lowByte;

  if (!readRegister(0x03, highByte)) {
    return false;
  }

  if (!readRegister(0x04, lowByte)) {
    return false;
  }

  angle =
    ((int)highByte << 6) |
    (lowByte >> 2);

  return true;
}

// ============================================
// WRAP ANGLE
// ============================================
float wrapAngle(float angle) {

  if (angle > 180.0) {
    angle -= 360.0;
  }

  if (angle < -180.0) {
    angle += 360.0;
  }

  return angle;
}

// ============================================
// UPDATE STEERING WHEEL ENCODER
// ============================================
bool updateWheelEncoder() {

  int raw;

  if (!readAngle(raw)) {
    return false;
  }

  wheelAbsolute =
    raw * 360.0 / 16384.0;

  wheelAngle = wrapAngle(
    wheelAbsolute - WHEEL_CENTER
  );

  wheelAngle *= WHEEL_DIRECTION;

  return true;
}

// ============================================
// MANUAL STEERING RATE
// ============================================
float calculateWheelRate(float angle) {

  float absAngle = abs(angle);

  // Deadband +/-2 degrees
  if (absAngle <= WHEEL_DEADBAND) {
    return 0.0;
  }

  // Limit to 13 degrees
  absAngle = constrain(
    absAngle,
    WHEEL_DEADBAND,
    WHEEL_LIMIT
  );

  // Normalize 2...13 degrees to 0...1
  float normalized =
    (absAngle - WHEEL_DEADBAND) /
    (WHEEL_LIMIT - WHEEL_DEADBAND);

  // P control
  float rate = KpWheel * normalized;

  if (angle < 0) {
    rate = -rate;
  }

  return rate;
}

// ============================================
// SERIAL SETTINGS
// ============================================
void printSettings() {

  Serial.println("=== CURRENT SETTINGS ===");

  Serial.print("PID=");
  Serial.print(Kp, 6);
  Serial.print(",");
  Serial.print(Ki, 6);
  Serial.print(",");
  Serial.println(Kd, 6);

  Serial.print("POTHOLD=");
  Serial.println(POT_HOLD_THRESHOLD);

  Serial.print("WHEEL KP=");
  Serial.println(KpWheel);

  Serial.println("========================");
}

void printHelp() {

  Serial.println("Commands:");
  Serial.println("PID=15,0,0");
  Serial.println("POTHOLD=3");
  Serial.println("SHOW");
  Serial.println("HELP");
}

// ============================================
// PROCESS PID COMMAND
// ============================================
void processPidCommand(String values) {

  int firstComma = values.indexOf(',');

  int secondComma =
    values.indexOf(',', firstComma + 1);

  if (firstComma == -1 || secondComma == -1) {

    Serial.println(
      "Bad PID format. Use: PID=15,0,0"
    );

    return;
  }

  String kpText =
    values.substring(0, firstComma);

  String kiText =
    values.substring(
      firstComma + 1,
      secondComma
    );

  String kdText =
    values.substring(secondComma + 1);

  Kp = kpText.toFloat();
  Ki = kiText.toFloat();
  Kd = kdText.toFloat();

  integral = 0.0;
  lastError = 0.0;

  Serial.print("New PID = ");
  Serial.print(Kp, 6);
  Serial.print(", ");
  Serial.print(Ki, 6);
  Serial.print(", ");
  Serial.println(Kd, 6);
}

// ============================================
// PROCESS SERIAL COMMAND
// ============================================
void processCommand(String cmd) {

  cmd.trim();

  if (cmd.length() == 0) {
    return;
  }

  String upperCmd = cmd;
  upperCmd.toUpperCase();

  if (upperCmd == "SHOW") {
    printSettings();
    return;
  }

  if (upperCmd == "HELP") {
    printHelp();
    return;
  }

  if (upperCmd.startsWith("PID=")) {

    processPidCommand(
      cmd.substring(4)
    );

    return;
  }

  if (upperCmd.startsWith("POTHOLD=")) {

    int value = cmd.substring(8).toInt();

    if (value < 0) {
      value = 0;
    }

    POT_HOLD_THRESHOLD = value;

    Serial.print("New POTHOLD = ");
    Serial.println(POT_HOLD_THRESHOLD);

    return;
  }

  Serial.print("Unknown command: ");
  Serial.println(cmd);
}

// ============================================
// READ SERIAL COMMANDS
// ============================================
void readSerialCommands() {

  while (Serial.available() > 0) {

    char c = Serial.read();

    if (c == '\n' || c == '\r') {

      if (serialLine.length() > 0) {

        processCommand(serialLine);
        serialLine = "";
      }

    } else {

      serialLine += c;
    }
  }
}

// ============================================
// STOP MOTOR
// ============================================
void stopMotor() {

  analogWrite(STEER_PWM_PIN, 0);

  motorCommand = 0;

  integral = 0.0;
  lastError = 0.0;

  digitalWrite(CLUTCH_PIN, LOW);
}

// ============================================
// SETUP
// ============================================
void setup() {

  Serial.begin(115200);

  pinMode(RC_STEER_PIN, INPUT);
  pinMode(POT_PIN, INPUT);

  pinMode(DIR_PIN, OUTPUT);
  pinMode(STEER_PWM_PIN, OUTPUT);
  pinMode(CLUTCH_PIN, OUTPUT);

  digitalWrite(DIR_PIN, LOW);

  analogWrite(STEER_PWM_PIN, 0);
  digitalWrite(CLUTCH_PIN, LOW);

  // ===== ENCODER =====
  encoder.begin();
  encoder.setClock(100000);

  // ===== RC INTERRUPT =====
  attachInterrupt(
    digitalPinToInterrupt(RC_STEER_PIN),
    isrSteer,
    CHANGE
  );

  // ===== INITIALIZE POT =====
  int firstPot =
    mapPot(analogRead(POT_PIN));

  lastStablePot = firstPot;
  potMappedAfterFilter = firstPot;

  // ===== INITIALIZE RC AVERAGE =====
  for (int i = 0; i < AVG_COUNT; i++) {
    pulseBuffer[i] = 0;
  }

  lastPidTime = millis();
  lastPrint = millis();

  printHelp();
  printSettings();
}

// ============================================
// MAIN LOOP
// ============================================
void loop() {

  readSerialCommands();

  // ==========================================
  // READ RC
  // ==========================================
  noInterrupts();

  int pulseNow = pulseSteer;
  unsigned long pulseTime = lastValidPulseUs;

  interrupts();

  rcSignalOk =
    pulseTime != 0 &&
    (unsigned long)(micros() - pulseTime)
      <= RC_TIMEOUT_US;

  // ==========================================
  // ORIGINAL MOVING AVERAGE
  // ==========================================
  if (rcSignalOk &&
      pulseNow >= RELAY_OFF_MIN_US &&
      pulseNow <= RC_MAX_US) {

    addPulseToAverage(pulseNow);
  }

  int pulseAvg = getPulseAverage();

  // ==========================================
  // ORIGINAL MODE DETECTION
  // ==========================================

  // Previously called relayOffMode.
  // Now this is MANUAL MODE.

  manualMode =
    rcSignalOk &&
    pulseAvg >= RELAY_OFF_MIN_US &&
    pulseAvg <= RELAY_OFF_MAX_US;

  // Normal RC mode
  rcMode =
    rcSignalOk &&
    pulseAvg >= RC_MIN_US &&
    pulseAvg <= RC_MAX_US;

  // ==========================================
  // READ POTENTIOMETER
  // ==========================================
  potRaw = analogRead(POT_PIN);

  potMappedBeforeFilter =
    mapPot(potRaw);

  potMappedAfterFilter =
    filterPotMapped(potMappedBeforeFilter);

  // ==========================================
  // READ WHEEL ENCODER
  // ==========================================
  unsigned long nowMs = millis();

  if (nowMs - lastEncoderRead >= 20) {

    lastEncoderRead = nowMs;

    encoderOK = updateWheelEncoder();
  }

  // ==========================================
  // NORMAL RC TARGET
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
  // MANUAL MODE ENTRY
  // ==========================================
  if (manualMode && !previousManualMode) {

    // Start from actual wheel position
    // to avoid a sudden Target jump.

    manualTarget = potMappedAfterFilter;
  }

  previousManualMode = manualMode;

  // ==========================================
  // PID TIME
  // ==========================================
  nowMs = millis();

  float dt =
    (nowMs - lastPidTime) / 1000.0;

  if (dt > 0.0) {

    lastPidTime = nowMs;

    // ========================================
    // SELECT TARGET
    // ========================================

    if (manualMode && encoderOK) {

      wheelRate =
        calculateWheelRate(wheelAngle);

      manualTarget += wheelRate * dt;

      manualTarget = constrain(
        manualTarget,
        -1000.0,
        1000.0
      );

      steeringTarget = manualTarget;

    } else if (rcMode) {

      wheelRate = 0.0;

      steeringTarget = steerFiltered;

    } else {

      wheelRate = 0.0;
    }

    // ========================================
    // MOTOR SAFETY
    // ========================================

    bool controlOK =
      rcMode ||
      (manualMode && encoderOK);

    if (!controlOK) {

      stopMotor();

    } else {

      digitalWrite(
        CLUTCH_PIN,
        CLUTCH_ENABLED ? HIGH : LOW
      );

      // ======================================
      // ORIGINAL PID
      // ======================================

      float target = steeringTarget;
      float actual = potMappedAfterFilter;

      float error = target - actual;

      integral += error * dt;

      integral = constrain(
        integral,
        -1000.0,
        1000.0
      );

      float derivative =
        (error - lastError) / dt;

      lastError = error;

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

      // ======================================
      // MOTOR DIRECTION
      // ======================================

      digitalWrite(
        DIR_PIN,
        (motorCommand >= 0) ? HIGH : LOW
      );

      // ======================================
      // MOTOR PWM
      // ======================================

      int pwm = map(
        abs(motorCommand),
        0,
        1000,
        0,
        255
      );

      pwm = constrain(pwm, 0, 255);

      analogWrite(STEER_PWM_PIN, pwm);
    }
  }

  // ==========================================
  // SERIAL PLOTTER
  // ==========================================
  if (millis() - lastPrint >= 20) {

    lastPrint = millis();

    Serial.print("Target:");
    Serial.print(steeringTarget, 1);

    Serial.print("\tActual:");
    Serial.print(potMappedAfterFilter);

    Serial.print("\tWheelDeg:");
    Serial.print(wheelAngle, 2);

    Serial.print("\tRate:");
    Serial.print(wheelRate, 1);

    Serial.print("\tManual:");
    Serial.print(manualMode ? 1 : 0);

    Serial.print("\tRC:");
    Serial.print(rcMode ? 1 : 0);

    Serial.print("\tPulse:");
    Serial.print(rcSignalOk ? pulseNow : 0);

    Serial.print("\tEncoderOK:");
    Serial.println(encoderOK ? 1 : 0);
  }
}
