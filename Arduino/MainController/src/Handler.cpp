#include "Handler.h"
#include "ControllerUtils.h"
#include "Arduino.h"
#include "HandlerConstants.h"

void Handler::init(long now) {
  lastMotorUpdate = now;
}

void Handler::updateMotors(unsigned long steerPwm, unsigned long drivePwm, unsigned long time) {
  if (time - lastMotorUpdate < RAMP_DELAY) return;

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
  hardware.setBrakeActuatorTarget(ENGAGE_BRAKE);
}


