#include <Arduino.h>

// Pins
const int PIN_STEER_POT = A0;
const int PIN_THROTTLE_PWM = 9;      // PWM -> RC filter -> controller throttle
const int PIN_RC_MODE = 2;           // RC CH5 (PPM) for mode select
const int PIN_MODE_RELAY = 22;       // DPDT relay coil driver (via NPN)
const int PIN_BRAKE_PWM = 6;         // optional: PWM to JRK RC input

// RC capture
volatile uint16_t rcPulse = 1500;
volatile uint32_t rise = 0;

void isrRise(){ rise = micros(); }
void isrFall(){ uint32_t w = micros() - rise; if (w>600 && w<2600) rcPulse = (uint16_t)w; }

uint8_t pctToPWM(float pct){ if(pct<0)pct=0; if(pct>1)pct=1; return (uint8_t)(pct*255.0f+0.5f); }

void setup(){
  pinMode(PIN_MODE_RELAY, OUTPUT);
  pinMode(PIN_THROTTLE_PWM, OUTPUT);
  pinMode(PIN_BRAKE_PWM, OUTPUT);
  pinMode(PIN_RC_MODE, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_RC_MODE), isrRise, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_RC_MODE), isrFall, FALLING);

  Serial.begin(115200);
  analogWrite(PIN_THROTTLE_PWM, 0);
  digitalWrite(PIN_MODE_RELAY, LOW); // RC by default
  Serial.println("ts_ms,adc_steer,mode_auton,throttle_pct,brake_pct");
}

void loop(){
  int steer = analogRead(PIN_STEER_POT);
  bool auton = (rcPulse > 1700);  // CH5 high -> autonomous
  float throttle = auton ? 0.10f : 0.0f;  // placeholder until controller integrated
  analogWrite(PIN_THROTTLE_PWM, pctToPWM(throttle));
  digitalWrite(PIN_MODE_RELAY, auton ? HIGH : LOW);
  analogWrite(PIN_BRAKE_PWM, 0);

  Serial.print(millis()); Serial.print(',');
  Serial.print(steer); Serial.print(',');
  Serial.print(auton ? 1 : 0); Serial.print(',');
  Serial.print(throttle,3); Serial.print(',');
  Serial.println(0);

  delay(20); // 50 Hz
}

