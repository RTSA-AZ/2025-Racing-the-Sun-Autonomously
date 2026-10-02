#include "Handler.h"
#include "ControllerUtils.h"
#include "Arduino.h"
#include "HandlerConstants.h"

void Handler::init(long now) {
  lastMotorUpdate = now;
}

/** Sends PWM signals to the steering and driving controllers/motors.
* @param {unsigned long} steerPwm - The PWM signal to be sent to the steering motor.
* @param {unsigned long} drivePwm - The PWM signal to be sent to the driving motor controller.
* @param {unsigned long} time - The current time in milliseconds. Often called via millis() (Arduino.h).
* @note Will not update the motors if the function has been called before the RAMP_DELAY has passed.
*/
void Handler::updateMotors(unsigned long steerPwm, unsigned long drivePwm, unsigned long time) {
  if (time - lastMotorUpdate < RAMP_DELAY) return;

  lastMotorUpdate = time;
  hardware.sendSteer(steerPwm);
  hardware.sendDrive(drivePwm);
}

/** Clears emergency-stop, releases brakes, and resets the handler. Should be called outside the system via a .ino.*/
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

int Handler::findEmergyencyStopSignal() {
  return pulseIn(ACTUATOR_CMD_PIN, HIGH);
}

