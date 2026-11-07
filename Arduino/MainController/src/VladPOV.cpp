#include <Servo.h>
#include <stdlib.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ===== LCD 1602 I2C =====
LiquidCrystal_I2C lcd(0x27, 16, 2);

unsigned long lastLcdUpdateMs = 0;
const unsigned long LCD_UPDATE_MS = 200;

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
const int CH3_OUT_PIN   = 9;

// ===== STATUS LED OUTPUTS =====
const int GREEN_LED_PIN  = 10;
const int ORANGE_LED_PIN = 11;

// ===== LED SETTINGS =====
const unsigned long LED_BLINK_MS = 1000UL;

unsigned long lastLedToggleMs = 0;

bool blinkGreen = true;
bool eStopWasActive = false;

bool greenLedState = false;
bool orangeLedState = false;

// ===== SERVO OBJECTS =====
Servo steerOut;
Servo gasOut;
Servo ch3Out;

// ===== RC INPUT VALUES =====
volatile unsigned long riseTimeThrottle = 0;
volatile int pulseThrottle = 1500;

volatile unsigned long riseTimeSteer = 0;
volatile int pulseSteer = 1500;

int pulseCh3 = 1500;
int pulseCh4 = 1500;

int throttleFiltered = 0;
int steerFiltered = 0;

const int RC_HOLD_THRESHOLD = 10;

// ===== USB STEERING =====
// Commands: <-400> ... <0> ... <400>

const char START_MARKER = '<';
const char END_MARKER = '>';

const byte USB_BUFFER_SIZE = 12;
char usbBuffer[USB_BUFFER_SIZE];

byte usbIndex = 0;
bool usbReceiving = false;
bool usbOverflow = false;

int usbSteering = 0;

// ===== USB P CONTROLLER =====
float KpUsb = 1.0;

float usbError = 0.0;
float usbPidOutput = 0.0;

int lastMode = -1;

// ===== MAPPING =====
int mapRC(int pulse) {
  pulse = constrain(pulse, 1100, 1900);

  return map(
    pulse,
    1100, 1900,
    -1000, 1000
  );
}

int gas01000ToMicros(int value) {
  value = constrain(value, 0, 1000);

  return map(
    value,
    0, 1000,
    1500, 1900
  );
}

int signed1000ToMicros(int value) {
  value = constrain(value, -1000, 1000);

  return map(
    value,
    -1000, 1000,
    1100, 1900
  );
}

// ===== QUADRATIC RC STEERING =====
int quadraticSteering(int value) {
  value = constrain(value, -1000, 1000);

  long magnitude =
    (long)value * (long)value / 1000L;

  return value < 0 ?
    -(int)magnitude : (int)magnitude;
}

// ===== HOLD FILTER =====
int holdFilter(int newValue, int oldValue, int threshold) {
  if (abs(newValue - oldValue) <= threshold) {
    return oldValue;
  }

  return newValue;
}

// ===== RC INTERRUPTS =====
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

// ===== USB INPUT =====
void readUsbCommands(bool mode2Active) {

  while (Serial.available() > 0) {

    char c = (char)Serial.read();

    if (c == START_MARKER) {
      usbReceiving = true;
      usbOverflow = false;
      usbIndex = 0;
      continue;
    }

    if (!usbReceiving) continue;

    if (c == END_MARKER) {

      usbReceiving = false;

      if (mode2Active &&
          !usbOverflow &&
          usbIndex > 0) {

        usbBuffer[usbIndex] = '\0';

        char *endPtr;

        long value = strtol(
          usbBuffer,
          &endPtr,
          10
        );

        if (endPtr != usbBuffer &&
            *endPtr == '\0' &&
            value >= -400 &&
            value <= 400) {

          usbSteering = (int)value;
        }
      }

      usbIndex = 0;
      continue;
    }

    if (!usbOverflow) {

      if (usbIndex < USB_BUFFER_SIZE - 1) {
        usbBuffer[usbIndex++] = c;
      } else {
        usbOverflow = true;
      }
    }
  }
}

// ===== USB P CONTROLLER =====
void updateUsbSteeringP() {

  // USB range -400...400
  // Convert to -1000...1000

  usbError = -(float)usbSteering * 2.5f;

  // Proportional control
  usbPidOutput = KpUsb * usbError;

  // Output limits
  usbPidOutput = constrain(
    usbPidOutput,
    -1000.0f,
    1000.0f
  );
}

// =====================================================
// STATUS LED CONTROL
// MODE 0: BOTH OFF
// MODE 1: GREEN
// MODE 2: ORANGE
// E-STOP: ALTERNATE EVERY SECOND
// =====================================================

void updateStatusLeds(int mode, bool eStop) {

  unsigned long now = millis();

  bool greenOn = false;
  bool orangeOn = false;

  // ===== E-STOP ACTIVE =====
  if (eStop) {

    if (!eStopWasActive) {

      eStopWasActive = true;
      blinkGreen = true;
      lastLedToggleMs = now;
    }

    if (now - lastLedToggleMs >= LED_BLINK_MS) {

      lastLedToggleMs = now;
      blinkGreen = !blinkGreen;
    }

    greenOn = blinkGreen;
    orangeOn = !blinkGreen;
  }

  // ===== NORMAL OPERATION =====
  else {

    eStopWasActive = false;

    if (mode == 1) {
      greenOn = true;
    }

    else if (mode == 2) {
      orangeOn = true;
    }
  }

  // ===== TURN OFF FIRST =====
  if (greenLedState && !greenOn) {
    digitalWrite(GREEN_LED_PIN, LOW);
  }

  if (orangeLedState && !orangeOn) {
    digitalWrite(ORANGE_LED_PIN, LOW);
  }

  // ===== TURN ON =====
  if (greenOn && !greenLedState) {
    digitalWrite(GREEN_LED_PIN, HIGH);
  }

  if (orangeOn && !orangeLedState) {
    digitalWrite(ORANGE_LED_PIN, HIGH);
  }

  greenLedState = greenOn;
  orangeLedState = orangeOn;
}

// =====================================================
// LCD UPDATE
// =====================================================

void updateLCD(int steerOutMicros) {

  if (millis() - lastLcdUpdateMs < LCD_UPDATE_MS) {
    return;
  }

  lastLcdUpdateMs = millis();

  char lcdLine[17];

  // ===== LINE 1: USB INPUT =====
  snprintf(
    lcdLine,
    sizeof(lcdLine),
    "USB:%-12d",
    usbSteering
  );

  lcd.setCursor(0, 0);
  lcd.print(lcdLine);

  // ===== LINE 2: STEERING OUTPUT =====
  snprintf(
    lcdLine,
    sizeof(lcdLine),
    "STEER:%4dus    ",
    steerOutMicros
  );

  lcd.setCursor(0, 1);
  lcd.print(lcdLine);
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  // ===== LCD INITIALIZATION =====
  lcd.init();
  lcd.backlight();

  lcd.setCursor(0, 0);
  lcd.print("USB STEERING");

  lcd.setCursor(0, 1);
  lcd.print("SYSTEM READY");

  // ===== RC INPUTS =====
  pinMode(RC_THROTTLE_PIN, INPUT);
  pinMode(RC_STEER_PIN, INPUT);
  pinMode(RC_CH3_PIN, INPUT);
  pinMode(RC_CH4_PIN, INPUT);

  pinMode(PEDAL_PIN, INPUT);

  // ===== LED OUTPUTS =====
  digitalWrite(GREEN_LED_PIN, LOW);
  digitalWrite(ORANGE_LED_PIN, LOW);

  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(ORANGE_LED_PIN, OUTPUT);

  // ===== INTERRUPTS =====
  attachInterrupt(
    digitalPinToInterrupt(RC_THROTTLE_PIN),
    isrThrottle,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(RC_STEER_PIN),
    isrSteer,
    CHANGE
  );

  // ===== SERVO OUTPUTS =====
  steerOut.attach(STEER_OUT_PIN);
  gasOut.attach(GAS_OUT_PIN);
  ch3Out.attach(CH3_OUT_PIN);

  steerOut.writeMicroseconds(1500);
  gasOut.writeMicroseconds(1500);
  ch3Out.writeMicroseconds(1100);

  throttleFiltered = mapRC(pulseThrottle);
  steerFiltered = mapRC(pulseSteer);
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  // ===== RC CHANNELS 3 AND 4 =====
  int p3 = pulseIn(RC_CH3_PIN, HIGH, 25000);
  int p4 = pulseIn(RC_CH4_PIN, HIGH, 25000);

  if (p3 > 900 && p3 < 2100) {
    pulseCh3 = p3;
  }

  if (p4 > 900 && p4 < 2100) {
    pulseCh4 = p4;
  }

  // ===== RC MAPPING =====
  int throttleRaw = mapRC(pulseThrottle);
  int steerRaw = mapRC(pulseSteer);

  throttleFiltered = holdFilter(
    throttleRaw,
    throttleFiltered,
    RC_HOLD_THRESHOLD
  );

  steerFiltered = holdFilter(
    steerRaw,
    steerFiltered,
    RC_HOLD_THRESHOLD
  );

  // ===== CH3 E-STOP =====
  bool throttleSignalOk =
    (pulseThrottle > 1000);

  int ch3 = (pulseCh3 < 1500) ? 0 : 1;

  if (!throttleSignalOk) {
    ch3 = 1;
  }

  // ===== CH4 MODE SELECTION =====
  int ch4;

  if (pulseCh4 < 1300) {
    ch4 = 0;
  }

  else if (pulseCh4 < 1700) {
    ch4 = 1;
  }

  else {
    ch4 = 2;
  }

  // ===== UPDATE STATUS LEDS =====
  updateStatusLeds(ch4, ch3 == 1);

  // ===== MODE CHANGE =====
  if (ch4 != lastMode) {

    if (ch4 == 2) {
      usbSteering = 0;
      usbError = 0.0;
      usbPidOutput = 0.0;
    }

    usbReceiving = false;
    usbIndex = 0;
    usbOverflow = false;

    lastMode = ch4;
  }

  // ===== USB COMMANDS =====
  readUsbCommands(ch4 == 2);

  // ===== PEDAL =====
  int pedalRaw = analogRead(PEDAL_PIN);

  pedalRaw = constrain(pedalRaw, 170, 640);

  int pedal = map(
    pedalRaw,
    170, 640,
    0, 1000
  );

  int steerOutMicros = 1500;
  int gasOutMicros = 1500;

  // ===== MODE 0: MANUAL =====
  if (ch4 == 0) {

    steerOutMicros = 800;

    gasOutMicros =
      gas01000ToMicros(pedal);
  }

  // ===== MODE 1: RC QUADRATIC =====
  else if (ch4 == 1) {

    int curvedSteer =
      quadraticSteering(steerFiltered);

    steerOutMicros =
      signed1000ToMicros(curvedSteer);

    gasOutMicros =
      signed1000ToMicros(throttleFiltered);
  }

  // ===== MODE 2: USB P + PEDAL GAS =====
  else {

    updateUsbSteeringP();

    steerOutMicros = signed1000ToMicros(
      (int)usbPidOutput
    );

    gasOutMicros =
      gas01000ToMicros(pedal);
  }

  // ===== CH3 FAILSAFE =====
  if (ch3 == 1) {

    gasOutMicros = 1500;
    steerOutMicros = 800;
  }

  // ===== OUTPUTS =====
  ch3Out.writeMicroseconds(
    ch3 == 1 ? 1800 : 1200
  );

  steerOut.writeMicroseconds(steerOutMicros);
  gasOut.writeMicroseconds(gasOutMicros);

  // ===== LCD =====
  updateLCD(steerOutMicros);
}