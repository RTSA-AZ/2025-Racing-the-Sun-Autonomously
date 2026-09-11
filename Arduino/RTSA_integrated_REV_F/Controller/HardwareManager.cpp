#include <HardwareManager.h>
#include <Servo.h>
#include <ControllerConstants.h>

void HardwareManager::init() {
    if (initialized) return;

    pinMode(PEDAL_PIN, INPUT);

    //Remote
    pinMode(THROTTLE_CMD_PIN, INPUT);
    pinMode(STEERING_CMD_PIN, INPUT);
    pinMode(ACTUATOR_CMD_PIN, INPUT);
    pinMode(MODE_CMD_PIN, INPUT);

    //Misc
    pinMode(GREEN_LIGHT_PIN, OUTPUT);
    pinMode(RED_LIGHT_PIN, OUTPUT);
    pinMode(HORN_PIN, OUTPUT);

    attachServos();
    initialized = true;
}


void HardwareManager::attachServos() {
  steerOutServo.attach(STEER_OUT_PIN);
  driveOutServo.attach(DRIVE_OUT_PIN);
  brakeOutServo.attach(BRAKE_OUT_PIN);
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