#include "Handler.h"
#include "ControllerUtils.h"
#include "Arduino.h"

//We do not wish to clamp these because sometimes we send values outside of the range to disengage the motors
void Handler::sendDrive(unsigned long drivePwm) {
  driveOutServo.writeMicroseconds(drivePwm);
}

void Handler::sendSteer(unsigned long steerPwm) {
  steerOutServo.writeMicroseconds(steerPwm);
}

void Handler::updateMotors(unsigned long steerPwm, unsigned long drivePwm, unsigned long time) {
  if (time - lastMotorUpdate < RAMP_DELAY) return;

  lastMotorUpdate = time;
  sendSteer(steerPwm);
  sendDrive(drivePwm);
}

//Conversion of setBrakeActuatorTarget to match new PWM signal method
//@see https://www.pololu.com/docs/0J38/3.b for input setup docs (requires setup and plugging into jrk controller)
void Handler::setBrakeActuatorTarget(unsigned long target) { 
  brakeOutServo.writeMicroseconds(clamp(target, SERVO_LOW, SERVO_HIGH));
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
  checkServoAttachments();

  //TODO: Attach Interrupts if not using pulseIn for remote input pins
  steerOutServo.writeMicroseconds(SERVO_AWAIT);
  driveOutServo.writeMicroseconds(SERVO_AWAIT);
}

void Handler::checkServoAttachments() {
  if (!steerOutServo.attached()) steerOutServo.attach(STEER_OUT_PIN);
  if (!driveOutServo.attached()) driveOutServo.attach(DRIVE_OUT_PIN);
  if (!brakeOutServo.attached()) brakeOutServo.attach(BRAKE_OUT_PIN);
}