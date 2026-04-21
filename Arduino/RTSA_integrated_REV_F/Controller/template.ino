#include <Servo.h>

// ===== RC INPUT PINS =====
const int RC_THROTTLE_PIN = 2;
const int RC_STEER_PIN    = 3;
const int RC_CH3_PIN      = 4;
const int RC_CH4_PIN      = 5;

// ===== ANALOG INPUT =====
const int PEDAL_PIN = A0;

// ===== OUTPUT PINS =====
const int STEER_OUT_PIN = 6;
const int GAS_OUT_PIN   = 7;

// ===== SERVO OBJECTS =====
Servo steerOut;
Servo gasOut;

// ===== RC VARIABLES =====
volatile unsigned long riseTimeThrottle = 0;
volatile int pulseThrottle = 1500;

volatile unsigned long riseTimeSteer = 0;
volatile int pulseSteer = 1500;

int pulseCh3 = 1500;
int pulseCh4 = 1500;

// ===== FILTERED CHANNELS =====
int throttleFiltered = 0;
int steerFiltered = 0;

// ===== SETTINGS =====
const int RC_HOLD_THRESHOLD = 10;

// ===== TIMER =====
unsigned long lastPrint = 0;

// =====================================================
// MAP RC 1100..1900 TO -1000..1000
// =====================================================
int mapRC(int pulse) {
  pulse = constrain(pulse, 1100, 1900);
  return map(pulse, 1100, 1900, -1000, 1000);
}

// =====================================================
// MAP 0..1000 TO ESC 1500..1900
// =====================================================
int gas01000ToMicros(int value) {
  value = constrain(value, 0, 1000);
  return map(value, 0, 1000, 1500, 1900);
}

// =====================================================
// MAP -1000..1000 TO RC 1100..1900
// =====================================================
int signed1000ToMicros(int value) {
  value = constrain(value, -1000, 1000);
  return map(value, -1000, 1000, 1100, 1900);
}

// =====================================================
// HOLD FILTER
// =====================================================
int holdFilter(int newValue, int oldValue, int threshold) {
  if (abs(newValue - oldValue) <= threshold) {
    return oldValue;
  } else {
    return newValue;
  }
}

// =====================================================
// INTERRUPTS
// =====================================================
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

//========================
// Setup + Main Loop
// =======================
void setup() {
  Serial.begin(115200);

  pinMode(RC_THROTTLE_PIN, INPUT);
  pinMode(RC_STEER_PIN, INPUT);
  pinMode(RC_CH3_PIN, INPUT);
  pinMode(RC_CH4_PIN, INPUT);
  pinMode(PEDAL_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(RC_THROTTLE_PIN), isrThrottle, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_STEER_PIN), isrSteer, CHANGE);

  steerOut.attach(STEER_OUT_PIN);
  gasOut.attach(GAS_OUT_PIN);

  steerOut.writeMicroseconds(1500);
  gasOut.writeMicroseconds(1500);

  throttleFiltered = mapRC(pulseThrottle);
  steerFiltered = mapRC(pulseSteer);
}

void loop() {
  int p3 = pulseIn(RC_CH3_PIN, HIGH, 25000);
  int p4 = pulseIn(RC_CH4_PIN, HIGH, 25000);

  if (p3 > 900 && p3 < 2100) pulseCh3 = p3;
  if (p4 > 900 && p4 < 2100) pulseCh4 = p4;

  int throttleRaw = mapRC(pulseThrottle);
  int steerRaw    = mapRC(pulseSteer);

  throttleFiltered = holdFilter(throttleRaw, throttleFiltered, RC_HOLD_THRESHOLD);
  steerFiltered    = holdFilter(steerRaw, steerFiltered, RC_HOLD_THRESHOLD);

  int ch3 = (pulseCh3 < 1500) ? 0 : 1;

  int ch4 = 0;
  if (pulseCh4 > 1300 && pulseCh4 < 1700) ch4 = 1;

  int pedalRaw = analogRead(PEDAL_PIN);
  pedalRaw = constrain(pedalRaw, 170, 640);
  int pedal = map(pedalRaw, 170, 640, 0, 1000);

  int steerCommand = 0;
  int gasCommandSigned = 0;
  int gasCommandPedal = 0;

  int steerOutMicros = 1500;
  int gasOutMicros = 1500;

  if (ch4 == 0) {
    steerCommand = 0;
    gasCommandPedal = pedal;

    if (!steerOut.attached()) {
      steerOut.attach(STEER_OUT_PIN);
    }

    steerOutMicros = 800;
    gasOutMicros = gas01000ToMicros(gasCommandPedal);

    steerOut.writeMicroseconds(steerOutMicros);
    gasOut.writeMicroseconds(gasOutMicros);
  }
  else if (ch4 == 1) {
    steerCommand = steerFiltered;
    gasCommandSigned = throttleFiltered;

    if (!steerOut.attached()) {
      steerOut.attach(STEER_OUT_PIN);
    }

    steerOutMicros = signed1000ToMicros(steerCommand);
    gasOutMicros   = signed1000ToMicros(gasCommandSigned);

    steerOut.writeMicroseconds(steerOutMicros);
    gasOut.writeMicroseconds(gasOutMicros);
  }
  else {
    steerCommand = 0;
    gasCommandSigned = 0;
    gasCommandPedal = 0;

    if (!steerOut.attached()) {
      steerOut.attach(STEER_OUT_PIN);
    }

    steerOutMicros = signed1000ToMicros(0);
    gasOutMicros   = signed1000ToMicros(0);

    steerOut.writeMicroseconds(steerOutMicros);
    gasOut.writeMicroseconds(1500);
  }

  if (millis() - lastPrint >= 100) {
    lastPrint = millis();

    Serial.print("thr=");
    Serial.print(throttleFiltered);
    Serial.print(" ");

    Serial.print("ste=");
    Serial.print(steerFiltered);
    Serial.print(" ");

    Serial.print("ch3=");
    Serial.print(ch3);
    Serial.print(" ");

    Serial.print("ch4=");
    Serial.print(ch4);
    Serial.print(" ");

    Serial.print("ped=");
    Serial.print(pedal);
    Serial.print(" ");

    Serial.print("ste_cmd=");
    Serial.print(steerCommand);
    Serial.print(" ");

    Serial.print("gas_rc=");
    Serial.print(gasCommandSigned);
    Serial.print(" ");

    Serial.print("gas_ped=");
    Serial.print(gasCommandPedal);
    Serial.print(" ");

    Serial.print("ste_out=");
    Serial.print(steerOutMicros);
    Serial.print(" ");

    Serial.print("gas_out=");
    Serial.println(gasOutMicros);
  }
}
