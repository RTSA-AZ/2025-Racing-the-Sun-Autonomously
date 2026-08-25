// Back Motor Controller written by Vladimir Derkasch 
// with the use of ChatGPT 
// for testing purposes in the back motor
// Minor revisions by Alex Melde (readability, constant labelling)
#include <Servo.h>
#include <Arduino.h> //if not defined, may need to be removed for functionality on Arduino IDE/use IFDEF

// ===== RC INPUT PINS =====
const int RC_THROTTLE_PIN = 2;
const int RC_STEER_PIN    = 3;
const int RC_ACTUATOR_PIN = 4;
const int RC_MODE_PIN     = 5;

// ===== ANALOG INPUT =====
const int PEDAL_PIN = A0;

// ===== OUTPUT PINS =====
const int STEER_OUT_PIN      = 6;
const int GAS_OUT_PIN        = 7;
const int ACTUATOR_OUT_PIN   = 9;  

// ===== SERVO OBJECTS =====
Servo steerOut;
Servo gasOut;
Servo actuatorOut; // <-- новый

// ===== SERVO SIGNAL CONSTANTS ====
const unsigned long SERVO_ABS_MAX = 2100;
const unsigned long SERVO_ABS_MIN = 900;

// ===== RC VARIABLES =====
volatile unsigned long riseTimeThrottle = 0;
volatile int pulseThrottle = 1500;

volatile unsigned long riseTimeSteer = 0;
volatile int pulseSteer = 1500;

int pulseActuator = 1500;
int pulseMode = 1500;

// ===== FILTERED CHANNELS =====
int throttleFiltered = 0;
int steerFiltered = 0;

// ===== SETTINGS =====
const int RC_HOLD_THRESHOLD = 10;

// ===== TIMER =====
unsigned long lastPrint = 0;

// =====================================================
int mapRC(int pulse) {
  pulse = constrain(pulse, 1100, 1900);
  return map(pulse, 1100, 1900, -1000, 1000);
}

int gas01000ToMicros(int value) {
  value = constrain(value, 0, 1000);
  return map(value, 0, 1000, 1500, 1900);
}

int signed1000ToMicros(int value) {
  value = constrain(value, -1000, 1000);
  return map(value, -1000, 1000, 1100, 1900);
}

int holdFilter(int newValue, int oldValue, int threshold) {
  if (abs(newValue - oldValue) <= threshold) return oldValue;
  else return newValue;
}

// ===== INTERRUPTS =====
void isrThrottle() {
  if (digitalRead(RC_THROTTLE_PIN) == HIGH) {
    riseTimeThrottle = micros();
  } else {
    pulseThrottle = micros() - riseTimeThrottle;
  }
}

void isrSteer() {
  if (digitalRead(RC_STEER_PIN) == HIGH) {
    riseTimeSteer = micros();
  } else {
    pulseSteer = micros() - riseTimeSteer;
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(RC_THROTTLE_PIN, INPUT);
  pinMode(RC_STEER_PIN, INPUT);
  pinMode(RC_ACTUATOR_PIN, INPUT);
  pinMode(RC_MODE_PIN, INPUT);
  pinMode(PEDAL_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(RC_THROTTLE_PIN), isrThrottle, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_STEER_PIN), isrSteer, CHANGE);

  steerOut.attach(STEER_OUT_PIN);
  gasOut.attach(GAS_OUT_PIN);
  actuatorOut.attach(ACTUATOR_OUT_PIN);

  steerOut.writeMicroseconds(1500);
  gasOut.writeMicroseconds(1500);
  actuatorOut.writeMicroseconds(1100);

  throttleFiltered = mapRC(pulseThrottle);
  steerFiltered = mapRC(pulseSteer);
}

void loop() {
  // ===== READ ACTUATOR AND MODE =====
  int estopIn = pulseIn(RC_ACTUATOR_PIN, HIGH, 25000);
  int modeIn = pulseIn(RC_MODE_PIN, HIGH, 25000);

  if (estopIn > 900 && estopIn < 2100) pulseActuator = estopIn;
  if (modeIn > 900 && modeIn < 2100) pulseMode = modeIn;

  // ===== MAP =====
  int throttleRaw = mapRC(pulseThrottle);
  int steerRaw    = mapRC(pulseSteer);

  // ===== FILTER =====
  throttleFiltered = holdFilter(throttleRaw, throttleFiltered, RC_HOLD_THRESHOLD);
  steerFiltered    = holdFilter(steerRaw, steerFiltered, RC_HOLD_THRESHOLD);

  // ===== THROTTLE CHECK =====
  bool throttleSignalOk = (pulseThrottle > 1000);

  // ===== ACTUATOR / CH3 =====
  bool actuatorActive = false;  
  if (pulseActuator < 1500) actuatorActive = false;
  if (!throttleSignalOk) actuatorActive = true; 

  // ===== MODE / CH4 =====
  int selectedMode = 2;
  if (pulseActuator < 1300) selectedMode = 0;
  else if (pulseMode < 1700) selectedMode = 1;

  // ===== PEDAL =====
  int pedalRaw = analogRead(PEDAL_PIN);
  pedalRaw = constrain(pedalRaw, 170, 640);
  int pedal = map(pedalRaw, 170, 640, 0, 1000);

  // ===== COMMANDS =====
  int steerCommand = 0;
  int gasCommandSigned = 0;
  int gasCommandPedal = 0;

  int steerOutMicros = 1500;
  int gasOutMicros = 1500;

  // ===== MANUAL / MODE 0 =====
  if (selectedMode == 0) {
    steerCommand = 0;
    gasCommandPedal = pedal;

    steerOutMicros = 800;
    gasOutMicros = gas01000ToMicros(gasCommandPedal);
  }

  // ===== REMOTE / MODE 1 =====
  else if (selectedMode == 1) {
    steerCommand = steerFiltered;
    gasCommandSigned = throttleFiltered;

    steerOutMicros = signed1000ToMicros(steerCommand);
    gasOutMicros   = signed1000ToMicros(gasCommandSigned);
  }

  // ===== NO MODE / MODE 2 =====
  else {
    steerOutMicros = 1500;
    gasOutMicros   = 1500;
  }

  // ===== FAILSAFE =====
  if (actuatorActive) {
    gasOutMicros = 1500;
    steerOutMicros = 800;
  }

  // ===== CH3 OUTPUT TO D9 =====
  int actuatorOutMicros = 1200;
  if (actuatorActive) actuatorOutMicros = 1800; //true

  actuatorOut.writeMicroseconds(actuatorOutMicros);

  // ===== WRITE =====
  steerOut.writeMicroseconds(steerOutMicros);
  gasOut.writeMicroseconds(gasOutMicros);

  // ===== SERIAL =====
  if (millis() - lastPrint >= 20) {
    lastPrint = millis();

    Serial.print(pulseThrottle);
    Serial.print(" ");
    Serial.print(throttleFiltered);
    Serial.print(" ");

    Serial.print(pulseSteer);
    Serial.print(" ");
    Serial.print(steerFiltered);
    Serial.print(" ");

    Serial.print(actuatorActive);
    Serial.print(" ");
    Serial.print(actuatorOutMicros);
    Serial.println();
  }
}