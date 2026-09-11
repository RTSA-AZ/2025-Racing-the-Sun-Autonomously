#include <Arduino.h>
#include "ManualHandler.h"
#include "RemoteHandler.h"
#include "HardwareManager.h"
#include "ControllerConstants.h"

/*
  Draft back-motor Arduino sketch.

  This is based on the control flow from template.ino, but routes behavior
  through ManualHandler and RemoteHandler instead of driving outputs directly.

  Intended behavior:
  - CH4 selects the active mode.
  - Manual mode uses the pedal for drive and sends steering off to the front UNO.
  - Remote mode forwards steering PWM to the front UNO and throttle PWM to drive.
  - CH3 can be used as an "acknowledge / clear e-stop" input.

  Notes:
  - template.ino is intentionally left unchanged.
*/

enum ControlMode {
  MODE_MANUAL,
  MODE_REMOTE
};

static constexpr uint8_t MODE_SELECT_PIN = 5; //same as Ch4 pin
static constexpr uint8_t CLEAR_ESTOP_PIN = 4;

static constexpr unsigned long RC_PULSE_TIMEOUT_US = 25000;
static constexpr int MODE_REMOTE_LOW_US = 1300;
static constexpr int MODE_REMOTE_HIGH_US = 1700;
static constexpr int CLEAR_ESTOP_ACTIVE_US = 1500;

HardwareManager hardwareManager;
ManualHandler manualHandler(hardwareManager);
RemoteHandler remoteHandler(hardwareManager);

Handler* activeHandler = nullptr;
ControlMode activeMode = MODE_MANUAL;

ControlMode readRequestedMode() {
  const unsigned long pulse = pulseIn(MODE_SELECT_PIN, HIGH, RC_PULSE_TIMEOUT_US);

  if (pulse >= MODE_REMOTE_LOW_US && pulse <= MODE_REMOTE_HIGH_US) {
    return MODE_REMOTE;
  }

  return MODE_MANUAL;
}

bool readClearEStopRequest() {
  const unsigned long pulse = pulseIn(CLEAR_ESTOP_PIN, HIGH, RC_PULSE_TIMEOUT_US);
  return pulse >= CLEAR_ESTOP_ACTIVE_US;
}

Handler* handlerForMode(ControlMode mode) {
  if (mode == MODE_REMOTE) {
    return &remoteHandler;
  }

  return &manualHandler;
}

void setActiveMode(ControlMode newMode) {
  activeMode = newMode;
  activeHandler = handlerForMode(newMode);

  if (activeHandler != nullptr) {
    activeHandler->onChange();
  }
}

void clearAllEStopsIfRequested() {
  if (!readClearEStopRequest()) {
    return;
  }

  manualHandler.clearEStop();
  remoteHandler.clearEStop();
}

void setup() {
  Serial.begin(115200);

  pinMode(MODE_SELECT_PIN, INPUT);
  pinMode(CLEAR_ESTOP_PIN, INPUT);

  /*
    Each handler should call the base setup for pins and servos from init().
    Until that is wired in, setup here only covers the top-level router inputs.
  */
  hardwareManager.init();
  hardwareManager.sendSteer(SERVO_AWAIT);
  hardwareManager.sendDrive(SERVO_AWAIT);
  hardwareManager.setBrakeActuatorTarget(DISENGAGE_BRAKE);

  Handler* handlers[] = {&manualHandler, &remoteHandler};
  for (Handler* handler : handlers) {
    handler->initLastMotorUpdate(millis());
  }

  setActiveMode(MODE_MANUAL);
}

void loop() {
  clearAllEStopsIfRequested();
  if (activeHandler != nullptr && activeHandler->emergencyStopped) return;

  const ControlMode requestedMode = readRequestedMode();
  if (requestedMode != activeMode) {
    setActiveMode(requestedMode);
  }
  

  if (activeHandler != nullptr) {
    activeHandler->handle();
  }
}
