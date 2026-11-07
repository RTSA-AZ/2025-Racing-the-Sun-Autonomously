
const int RC_STEER_PIN = 2;
const int POT_PIN = A0;

const int DIR_PIN = 8;
const int STEER_PWM_PIN = 10;

// ===== RC =====
volatile unsigned long riseTimeSteer = 0;
volatile unsigned long lastValidPulseUs = 0;
volatile int pulseSteer = 0;

const int RC_MIN_US = 1100;
const int RC_MAX_US = 1900;

const unsigned long RC_TIMEOUT_US = 100000UL;

int steerMapped = 0;
int steerFiltered = 0;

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

// ===== MOTOR PWM MONITOR =====
int currentPWM = 0;
int maxPWM = 0;

// ===== TIMERS =====
unsigned long lastPidTime = 0;
unsigned long lastPrint = 0;

// ===== SERIAL COMMAND BUFFER =====
String serialLine = "";

// ===== MAP RC =====
int mapRC(int pulse) {
  pulse = constrain(pulse, RC_MIN_US, RC_MAX_US);
  return map(pulse, RC_MIN_US, RC_MAX_US, -1000, 1000);
}

// ===== MAP POT =====
int mapPot(int value) {
  value = constrain(value, 137, 824);
  return map(value, 137, 824, -1000, 1000);
}

// ===== HOLD FILTER =====
int holdFilter(int newValue, int oldValue, int threshold) {
  if (abs(newValue - oldValue) <= threshold) {
    return oldValue;
  } else {
    return newValue;
  }
}

// ===== POT FILTER: CLOSEST TWO OF THREE =====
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

// ===== RC INTERRUPT =====
void isrSteer() {
  if (digitalRead(RC_STEER_PIN) == HIGH) {
    riseTimeSteer = micros();
  } else {
    unsigned long nowUs = micros();
    unsigned long width = nowUs - riseTimeSteer;

    if (width >= RC_MIN_US &&
        width <= RC_MAX_US) {
      pulseSteer = (int)width;
      lastValidPulseUs = nowUs;
    }
  }
}

// ===== SERIAL SETTINGS =====
void printSettings() {
  Serial.println("=== CURRENT SETTINGS ===");

  Serial.print("PID=");
  Serial.print(Kp, 6);
  Serial.print(",");
  Serial.print(Ki, 6);
  Serial.print(",");
  Serial.println(Kd, 6);

  Serial.print("RC HOLD=");
  Serial.println(FILTER_THRESHOLD);

  Serial.print("POT HOLD=");
  Serial.println(POT_HOLD_THRESHOLD);

  Serial.print("MAX PWM=");
  Serial.println(maxPWM);

  Serial.println("========================");
}

void printHelp() {
  Serial.println("Commands:");
  Serial.println("PID=10,0.1,0.5");
  Serial.println("RESETMAX");
  Serial.println("SHOW");
  Serial.println("HELP");
}

// ===== PROCESS PID COMMAND =====
void processPidCommand(String values) {
  int firstComma = values.indexOf(',');
  int secondComma = values.indexOf(',', firstComma + 1);

  if (firstComma == -1 || secondComma == -1) {
    Serial.println("Bad PID format. Use: PID=10,0.1,0.5");
    return;
  }

  String kpText = values.substring(0, firstComma);
  String kiText = values.substring(firstComma + 1, secondComma);
  String kdText = values.substring(secondComma + 1);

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

// ===== PROCESS SERIAL COMMAND =====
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

  if (upperCmd == "RESETMAX") {
    maxPWM = 0;
    Serial.println("MAX PWM RESET");
    return;
  }

  if (upperCmd.startsWith("PID=")) {
    String values = cmd.substring(4);
    processPidCommand(values);
    return;
  }

  Serial.print("Unknown command: ");
  Serial.println(cmd);
}

// ===== READ SERIAL =====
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

// ===== SETUP =====
void setup() {
  Serial.begin(115200);

  pinMode(RC_STEER_PIN, INPUT);
  pinMode(POT_PIN, INPUT);

  pinMode(DIR_PIN, OUTPUT);
  pinMode(STEER_PWM_PIN, OUTPUT);

  digitalWrite(DIR_PIN, LOW);
  analogWrite(STEER_PWM_PIN, 0);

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

  potMappedBeforeFilter = mapPot(firstPotRaw);
  potMappedAfterFilter = mapPot(firstPotRaw);

  lastStablePot = potMappedAfterFilter;

  lastPidTime = millis();

  printHelp();
  printSettings();
}

// ===== MAIN LOOP =====
void loop() {
  readSerialCommands();

  // ===== READ RC =====
  noInterrupts();
  int pulseNow = pulseSteer;
  unsigned long pulseTime = lastValidPulseUs;
  interrupts();

  bool rcSignalOk =
    (pulseTime != 0 &&
     micros() - pulseTime <= RC_TIMEOUT_US);

  // ===== RC MAP + HOLD FILTER =====
  if (rcSignalOk &&
      pulseNow >= RC_MIN_US &&
      pulseNow <= RC_MAX_US) {

    steerMapped = mapRC(pulseNow);

    steerFiltered = holdFilter(
      steerMapped,
      steerFiltered,
      FILTER_THRESHOLD
    );
  }

  // ===== POT RAW =====
  potRaw = analogRead(POT_PIN);

  // ===== POT FILTER 1: CLOSEST TWO OF THREE =====
  potFilteredRaw = filterPot3(
    pot1,
    pot2,
    potRaw
  );

  pot1 = pot2;
  pot2 = potRaw;

  // ===== POT MAPPING =====
  potMappedBeforeFilter = mapPot(potRaw);

  int potMappedClean = mapPot(potFilteredRaw);

  // ===== POT FILTER 2: HOLD 10 =====
  potMappedAfterFilter = holdFilter(
    potMappedClean,
    lastStablePot,
    POT_HOLD_THRESHOLD
  );

  lastStablePot = potMappedAfterFilter;

  // ===== PID =====
  unsigned long nowMs = millis();
  float dt = (nowMs - lastPidTime) / 1000.0;

  if (!rcSignalOk) {

    // Stop motor if RC signal is lost
    analogWrite(STEER_PWM_PIN, 0);

    currentPWM = 0;
    motorCommand = 0;

    integral = 0.0;
    lastError = 0.0;

    lastPidTime = nowMs;

  } else if (dt > 0.0) {

    lastPidTime = nowMs;

    float target = steerFiltered;
    float actual = potMappedAfterFilter;
    float error = target - actual;

    integral += error * dt;
    integral = constrain(integral, -1000, 1000);

    float derivative = (error - lastError) / dt;
    lastError = error;

    float pidOutput =
      Kp * error +
      Ki * integral +
      Kd * derivative;

    pidOutput = constrain(pidOutput, -1000, 1000);

    motorCommand = (int)pidOutput;

    // ===== MOTOR DIRECTION =====
    digitalWrite(
      DIR_PIN,
      (motorCommand >= 0) ? LOW : HIGH
    );

    // ===== MOTOR PWM =====
    currentPWM = map(
      abs(motorCommand),
      0, 1000,
      0, 255
    );

    currentPWM = constrain(currentPWM, 0, 255);

    analogWrite(STEER_PWM_PIN, currentPWM);

    // ===== TRACK MAXIMUM PWM =====
    if (currentPWM > maxPWM) {
      maxPWM = currentPWM;
    }
  }

  // ===== SERIAL PLOTTER =====
  if (millis() - lastPrint >= 20) {
    lastPrint = millis();

    Serial.print("Target:");
    Serial.print(steerFiltered);

    Serial.print("\tActual:");
    Serial.print(potMappedAfterFilter);

    Serial.print("\tPWM:");
    Serial.print(currentPWM);

    Serial.print("\tMaxPWM:");
    Serial.print(maxPWM);

    Serial.print("\tMaxPercent:");
    Serial.println(maxPWM * 100.0 / 255.0, 1);
  }
}