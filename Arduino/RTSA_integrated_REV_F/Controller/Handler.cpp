#include "Handler.h"
#include "ControllerUtils.h"
#include "Arduino.h"
#include "ControllerConstants.h"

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

/** Sets up pins and servos to be used by the handler. Should be called in setup() of .ino. */
void Handler::setupPins() {
  //Manual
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

  //TODO: Attach Interrupts if not using pulseIn for remote input pins
  hardware.sendSteer(SERVO_AWAIT);
  hardware.sendDrive(SERVO_AWAIT);
  hardware.setBrakeActuatorTarget(DISENGAGE_BRAKE);
}
