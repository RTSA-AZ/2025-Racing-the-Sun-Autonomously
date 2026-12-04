#include "Handler.h"
#include "HandlerConstants.h"

void Handler::init(long now) {
  lastMotorUpdate = now;
}

void Handler::updateMotors(unsigned long steerPwm, unsigned long drivePwm, unsigned long time) {
  // if (time - lastMotorUpdate < RAMP_DELAY) return;

  lastMotorUpdate = time;
  hardware.publishSteer(steerPwm);
  hardware.sendDrive(drivePwm);
}

void Handler::clearEStop() {
  if (!emergencyStopped) return;

  emergencyStopped = false;
  reset();
  hardware.setBrakeActuatorTarget(DISENGAGE_BRAKE);
}

void Handler::activateEStop() {
  if (emergencyStopped) return;

  emergencyStopped = true;
}

void Handler::onEmergencyStop(unsigned long now) {
    hardware.publishSteer(SERVO_OFF);
    hardware.sendDrive(SERVO_AWAIT);
    hardware.setBrakeActuatorTarget(ENGAGE_BRAKE);
    hardware.blinkLightColors(ESTOP_BLINK_COLORS, now);
}

bool Handler::isEmergencyStopped() {
    return emergencyStopped;
}


