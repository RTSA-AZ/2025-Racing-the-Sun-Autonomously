#include "Handler.h"
#include "ControllerUtils.h"
#include "Arduino.h"

//Driving/Braking Topic
void Handler::updateMotors(unsigned long steerPwm, unsigned long drivePwm, unsigned long time) {
  if (time - lastMotorUpdate < RAMP_DELAY) return;

  lastMotorUpdate = time;
  sendSteer(steerPwm);
  sendDrive(drivePwm);
}

void Handler::setBrakeActuatorTarget(uint16_t target) { //Copied from original RTSA_integrated, unsure if correct.
  if (target > 4095) target = 4095;
  uint8_t cmd[5];
  cmd[0] = 0xAA;            // Start byte
  cmd[1] = DEVICE_NUMBER;   // Device number
  cmd[2] = 0x40;   // lower 5 bits into command
  cmd[3] = target & 0x1F;
  cmd[4] = (target >> 5) & 0x7F;     // higher 7 bits
  Serial2.write(cmd, 5);
  Serial2.flush();

  Serial.print("Target: ");
  Serial.println(target);
}

void Handler::clearEStop() {
  if (!emergencyStopped) return;

  emergencyStopped = false;
  reset();
  setBrakeActuatorTarget(DISENGAGE_BRAKE);
}

void Handler::setupPinsServos() {
  //Manual
  pinMode(PEDAL_PIN, INPUT);

  //Remote
  pinMode(THROTTLE_CMD_PIN, INPUT);
  piMode(STEERING_CMD_PIN, INPUT);
  pinMode(CH4_CMD_PIN, INPUT);

  //Servos
  steerOutServo.attach(STEER_OUT_PIN);
  driveOutServo.attach(DRIVE_OUT_PIN);

  //TODO: Attach Interrupts if not using pulseIn for remote input pins
  
  steerOutServo.writeMicroseconds(SERVO_OFF);
  driveOutServo.writeMicroseconds(SERVO_OFF);

}