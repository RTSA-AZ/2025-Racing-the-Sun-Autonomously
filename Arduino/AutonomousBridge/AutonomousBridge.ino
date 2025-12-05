// RTS AutonomousBridge – consumes 2 bytes from ROS over Serial and drives motors
// Packet: [0xAA, SPEED_TIER, STEER_BYTE, CHECKSUM] where CHECKSUM = SPEED_TIER ^ STEER_BYTE
// SPEED_TIER: 0=stop,1=low,2=mid,3=high
// STEER_BYTE: 0..180 maps to -45..+45 degrees (90=center)

#include <Arduino.h>

// SyRen (drive) on Serial1
const byte SYREN_ADDR = 128;

// Steering H-bridge pins
const uint8_t sDirPin = 8;    // LOW = left, HIGH = right
const uint8_t sPwmPin = 9;    // 0..255 PWM

// Feedback pot (limits safety)
const uint8_t potPin = A1;
int potLeftThreshold  = 700;  // tune to match hardware
int potRightThreshold = 335;  // tune to match hardware

// Drive speeds (SyRen simplified 0..127 forward)
const int driveStop = 0;
const int driveLow  = 40;
const int driveMid  = 80;
const int driveHigh = 127;

// Ramping and timing
const int rampDelay = 20;       // ms
const int driveStepSize = 2;    // 0..127
const int turnStepSize  = 13;   // 0..255

// State
int currentDrive = 0;
int desiredDrive = 0;
int currentTurnSpeed = 0;   // 0..255
bool currentTurnDir = LOW;  // LOW=left, HIGH=right

// Helpers
void sendSyRenCommand(byte cmd, byte data){
  byte checkSum = (SYREN_ADDR + cmd + data) & 0x7F;
  Serial1.write(SYREN_ADDR);
  Serial1.write(cmd);
  Serial1.write(data);
  Serial1.write(checkSum);
}
void driveForward(byte s){ sendSyRenCommand(0, s); }

void setup(){
  Serial.begin(115200);
  Serial1.begin(9600);
  pinMode(sDirPin, OUTPUT);
  pinMode(sPwmPin, OUTPUT);
  pinMode(potPin, INPUT);
  analogWrite(sPwmPin, 0);
  digitalWrite(sDirPin, LOW);
  driveForward(0);
}

static int mapTierToDrive(uint8_t t){
  switch(t){
    case 1: return driveLow;
    case 2: return driveMid;
    case 3: return driveHigh;
    default: return driveStop;
  }
}

void updateCurrentDrive(){
  if(currentDrive < desiredDrive) currentDrive += driveStepSize;
  else if(currentDrive > desiredDrive) currentDrive -= driveStepSize;
  if(currentDrive < 0) currentDrive = 0; if(currentDrive > 127) currentDrive = 127;
  driveForward((byte)currentDrive);
}

void updateCurrentTurn(bool targetDir, int targetPwm){
  // Change direction only when speed is zero
  if(currentTurnSpeed == 0) currentTurnDir = targetDir;
  if(targetPwm < 0) targetPwm = 0; if(targetPwm > 255) targetPwm = 255;
  if(currentTurnSpeed < targetPwm) currentTurnSpeed += turnStepSize;
  else if(currentTurnSpeed > targetPwm) currentTurnSpeed -= turnStepSize;
  if(currentTurnSpeed < 0) currentTurnSpeed = 0; if(currentTurnSpeed > 255) currentTurnSpeed = 255;
  analogWrite(sPwmPin, currentTurnSpeed);
  digitalWrite(sDirPin, currentTurnDir);
}

void loop(){
  // Receive framed packet
  while(Serial.available() >= 4){
    int b = Serial.read();
    if(b != 0xAA) continue;
    int spd = Serial.read();
    int str = Serial.read();
    int chk = Serial.read();
    if(((spd ^ str) & 0xFF) != (chk & 0xFF)) continue; // bad checksum

    // Apply drive tier target
    desiredDrive = mapTierToDrive((uint8_t)spd);

    // Steering mapping
    int steerByte = (uint8_t)str;                // 0..180
    int deg = steerByte - 90;                    // -90..90 but we use ±45
    if(deg < -45) deg = -45; if(deg > 45) deg = 45;
    int absd = abs(deg);

    // Convert to PWM 0..255 with simple proportional map (tunable)
    int targetPwm = map(absd, 0, 45, 0, 130);
    bool targetDir = (deg >= 0) ? HIGH : LOW;    // RIGHT when deg>0

    // Limit by pot thresholds
    int pot = analogRead(potPin);
    if(targetDir==LOW && pot >= potLeftThreshold)  targetPwm = 0;   // turning left into limit
    if(targetDir==HIGH && pot <= potRightThreshold) targetPwm = 0;  // turning right into limit

    updateCurrentTurn(targetDir, targetPwm);
  }

  updateCurrentDrive();
  delay(rampDelay);
}

