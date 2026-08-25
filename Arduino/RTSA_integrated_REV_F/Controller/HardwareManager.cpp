#include <HardwareManager.h>
#include <Servo.h>
#include <ControllerConstants.h>

void HardwareManager::begin() {
    if (initialized) return;

    checkServoAttachments();
    initialized = true;
}

/** Attaches servos to their relevant pins. */
void HardwareManager::checkServoAttachments() {
  if (!steerOutServo.attached()) steerOutServo.attach(STEER_OUT_PIN);
  if (!driveOutServo.attached()) driveOutServo.attach(DRIVE_OUT_PIN);
  if (!brakeOutServo.attached()) brakeOutServo.attach(BRAKE_OUT_PIN);
}

//We do not wish to clamp these because sometimes we send values outside of the range to disengage the motors
/** Sends a PWM signal to the driving motor controller via writeMicroseconds (Servo.h).
* @param {unsigned long} drivePwm - The PWM signal to be sent to the motor controller. 
* @note This should range from 1100-1900 for normal operation, and anything below 1100 to disengage the motor.
*/
void HardwareManager::sendDrive(unsigned long pwm) {
    if (!initialized) return;
    driveOutServo.writeMicroseconds(pwm);
}

/** Sends a PWM signal to the steering motor from the back motor controler via writeMicroseconds (Servo.h).
* @param {unsigned long} steerPwm - The PWM signal to be sent to the steering motor. 
* @note This should range from 1100-1900 for normal operation, and anything below 1100 to disengage the motor.
*/
void HardwareManager::sendSteer(unsigned long pwm) {
    if (!initialized) return;
    steerOutServo.writeMicroseconds(pwm);
}

//Conversion of setBrakeActuatorTarget to match new PWM signal method
//@see https://www.pololu.com/docs/0J38/all for input setup docs (requires setup and plugging into jrk controller)
void HardwareManager::setBrakeActuatorTarget(unsigned long pwm) { 
    if (!initialized) return;
    brakeOutServo.writeMicroseconds(pwm);
}