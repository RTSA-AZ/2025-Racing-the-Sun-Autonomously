#include <Arduino.h>
#include "AutonomousHandler.h"
#include "ManualHandler.h"
#include "RemoteHandler.h"
#include "HardwareManager.h"
#include "HandlerConstants.h"

enum ControlMode {
  MODE_MANUAL,
  MODE_REMOTE,
  MODE_AUTONOMOUS
};

static constexpr uint8_t MODE_SELECT_PIN = 5; //same as Ch4 pin
static constexpr uint8_t CLEAR_ESTOP_PIN = 4;

static constexpr unsigned long RC_PULSE_TIMEOUT_US = 25000;
static constexpr int MODE_REMOTE_LOW_US = 1300;
static constexpr int MODE_REMOTE_HIGH_US = 1700;
static constexpr int ESTOP_ACTIVE_US = 1100;

HardwareManager hardwareManager;
ManualHandler manualHandler(hardwareManager);
RemoteHandler remoteHandler(hardwareManager);
AutonomousHandler autonomousHandler(hardwareManager);

Handler* activeHandler = nullptr;
ControlMode activeMode = MODE_MANUAL;

ControlMode readRequestedMode() {
  const unsigned long pulse = pulseIn(MODE_SELECT_PIN, HIGH, RC_PULSE_TIMEOUT_US);

  if (pulse >= MODE_REMOTE_LOW_US && pulse <= MODE_REMOTE_HIGH_US) {
    return MODE_REMOTE;
  } else if (pulse > MODE_REMOTE_HIGH_US) {
    return MODE_AUTONOMOUS;
  }

  return MODE_MANUAL;
}

int readEStopRequest() {
  const unsigned long pulse = pulseIn(CLEAR_ESTOP_PIN, HIGH, RC_PULSE_TIMEOUT_US);
  return pulse;
}

Handler* handlerForMode(ControlMode mode) {
  if (mode == MODE_REMOTE) return &remoteHandler;
  if (mode == MODE_AUTONOMOUS) return &autonomousHandler;
  return &manualHandler;
}

void setActiveMode(ControlMode newMode) {
  activeMode = newMode;
  activeHandler = handlerForMode(newMode);

  if (activeHandler != nullptr) {
    activeHandler->onChange();
  }
}

void clearAllEStops() {
  manualHandler.clearEStop();
  remoteHandler.clearEStop();
  autonomousHandler.clearEStop();
  hardwareManager.setLightColor(LightColor::GREEN);
}

void activateAllEStops() {
  manualHandler.activateEStop();
  remoteHandler.activateEStop();
  autonomousHandler.activateEStop();
  hardwareManager.setLightColor(LightColor::YELLOW);
}

void setup() {
  Serial.begin(115200);

  pinMode(MODE_SELECT_PIN, INPUT);
  pinMode(CLEAR_ESTOP_PIN, INPUT);

  //Each handler should call the base setup for pins and servos from hardwareManager.init().
  hardwareManager.init();
  hardwareManager.publishSteer(SERVO_AWAIT);
  hardwareManager.sendDrive(SERVO_AWAIT);
  hardwareManager.setBrakeActuatorTarget(DISENGAGE_BRAKE);

  //Other inits based on the current time (for lastMotorUpdate)
  Handler* handlers[] = {&manualHandler, &remoteHandler, &autonomousHandler};
  for (Handler* handler : handlers) {
    handler->init(millis());
  }

  setActiveMode(MODE_MANUAL);
}

void loop() {
  int estopPulse = readEStopRequest();
  if(estopPulse > 0 && estopPulse < ESTOP_ACTIVE_US) {
    clearAllEStops();
  } else if (estopPulse >= ESTOP_ACTIVE_US) {
    activateAllEStops();
  }
  //while LCD is used. remove when using display (e.g. 10.1" Elecrow).
  hardwareManager.updateLCD();

  // handlers should control estop requests in their respective files
  const ControlMode requestedMode = readRequestedMode();
  if (requestedMode != activeMode) {
    setActiveMode(requestedMode);
  }
  

  if (activeHandler != nullptr) {
    activeHandler->handle();
  }
}
