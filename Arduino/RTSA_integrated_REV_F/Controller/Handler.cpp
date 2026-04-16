#include "Handler.h"
#include "ControllerUtils.h"
#include "Arduino.h"

//Driving/Braking Topic
//Will likely need revision as the motor driver changes
void Handler::sendSyRenCommand(uint8_t cmd, uint8_t data) {
    uint8_t dataSizeCheck = (SYREN_ADDR + cmd + data) & 0x7F;
    Serial1.write(SYREN_ADDR);
    Serial1.write(cmd);
    Serial1.write(data);
    Serial1.write(dataSizeCheck);
}

void Handler::driveForward(uint8_t speed) {
    this->sendSyRenCommand(0, speed);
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

void Handler::updateMotor(unsigned long time) {
    if (currentDrive == OFF_DRIVE || time - lastMotorUpdate < RAMP_DELAY) return;

    lastMotorUpdate = time;
    driveForward(currentDrive);
}