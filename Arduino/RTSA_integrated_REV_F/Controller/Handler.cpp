#include "Handler.h"
#include "ControllerUtils.h"
#include "Arduino.h"

//We do not wish to clamp these because sometimes we send values outside of the range to disengage the motors
/** Sends a PWM signal to the driving motor controller via writeMicroseconds (Servo.h).
* @param {unsigned long} drivePwm - The PWM signal to be sent to the motor controller. 
* @note This should range from 1100-1900 for normal operation, and anything below 1100 to disengage the motor.
*/
void Handler::sendDrive(unsigned long drivePwm) {
  driveOutServo.writeMicroseconds(drivePwm);
}

/** Sends a PWM signal to the steering motor from the back motor controler via writeMicroseconds (Servo.h).
* @param {unsigned long} steerPwm - The PWM signal to be sent to the steering motor. 
* @note This should range from 1100-1900 for normal operation, and anything below 1100 to disengage the motor.
*/
void Handler::sendSteer(unsigned long steerPwm) {
  steerOutServo.writeMicroseconds(steerPwm);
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
  sendSteer(steerPwm);
  sendDrive(drivePwm);
}

//Conversion of setBrakeActuatorTarget to match new PWM signal method
//@see https://www.pololu.com/docs/0J38/3.b for input setup docs (requires setup and plugging into jrk controller)
void Handler::setBrakeActuatorTarget(unsigned long target) { 
  brakeOutServo.writeMicroseconds(clamp(target, SERVO_LOW, SERVO_HIGH));
}

/** Clears emergency-stop, releases brakes, and resets the handler. Should be called outside the system via a .ino.*/
void Handler::clearEStop() {
  if (!emergencyStopped) return;

  emergencyStopped = false;
  reset();
  setBrakeActuatorTarget(DISENGAGE_BRAKE);
}

/** Sets up pins and servos to be used by the handler. Should be called in setup() of .ino. */
void Handler::setupPinsServos() {
  //Manual
  pinMode(PEDAL_PIN, INPUT);

  //Remote
  pinMode(THROTTLE_CMD_PIN, INPUT);
  pinMode(STEERING_CMD_PIN, INPUT);
  pinMode(ACTUATOR_CMD_PIN, INPUT);
  pinMode(CH4_CMD_PIN, INPUT);

  //Servos
  checkServoAttachments();

  //Misc
  pinMode(GREEN_LIGHT_PIN, OUTPUT);
  pinMode(RED_LIGHT_PIN, OUTPUT);
  pinMode(HORN_PIN, OUTPUT);

  //TODO: Attach Interrupts if not using pulseIn for remote input pins
  sendSteer(SERVO_AWAIT);
  sendDrive(SERVO_AWAIT);
  setBrakeActuatorTarget(DISENGAGE_BRAKE);
}

/** Attaches servos to their relevant pins. */
void Handler::checkServoAttachments() {
  if (!steerOutServo.attached()) steerOutServo.attach(STEER_OUT_PIN);
  if (!driveOutServo.attached()) driveOutServo.attach(DRIVE_OUT_PIN);
  if (!brakeOutServo.attached()) brakeOutServo.attach(BRAKE_OUT_PIN);
}