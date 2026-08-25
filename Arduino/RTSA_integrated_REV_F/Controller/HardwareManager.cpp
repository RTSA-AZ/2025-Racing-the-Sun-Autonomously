#include <HardwareManager.h>
#include <Servo.h>
#include <ControllerConstants.h>

void HardwareManager::begin() {
    if (initialized) return;

    checkServoAttachments();
    initialized = true;
}


void HardwareManager::checkServoAttachments() {
  if (!steerOutServo.attached()) steerOutServo.attach(STEER_OUT_PIN);
  if (!driveOutServo.attached()) driveOutServo.attach(DRIVE_OUT_PIN);
  if (!brakeOutServo.attached()) brakeOutServo.attach(BRAKE_OUT_PIN);
}

//We do not wish to clamp these because sometimes we send values outside of the range to disengage the motors
void HardwareManager::sendDrive(unsigned long pwm) {
    if (!initialized) return;
    driveOutServo.writeMicroseconds(pwm);
}

void HardwareManager::sendSteer(unsigned long pwm) {
    if (!initialized) return;
    steerOutServo.writeMicroseconds(pwm);
}

void HardwareManager::setBrakeActuatorTarget(unsigned long pwm) { 
    if (!initialized) return;
    brakeOutServo.writeMicroseconds(pwm);
}