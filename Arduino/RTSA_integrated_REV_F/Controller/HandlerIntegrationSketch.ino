#include <Arduino.h>
#include "ManualHandler.h"
#include "RemoteHandler.h"

/*
  Draft integration sketch for the controller handlers.

  Assumptions carried over from template.ino:
  - CH4 selects mode.
  - CH4 in the mid range means "remote".
  - Any other CH4 position means "manual".
  - CH3 can optionally be used as a "clear e-stop" request.

  This sketch is intended as the top-level router. The handlers still need
  cleanup before the project will compile and run correctly.
*/

enum ControlMode {
  MODE_MANUAL,
  MODE_REMOTE
};

static constexpr uint8_t MODE_PIN = 5;
static constexpr uint8_t CLEAR_ESTOP_PIN = 4;
static constexpr unsigned long RC_TIMEOUT_US = 25000;
static constexpr int MODE_REMOTE_LOW = 1300;
static constexpr int MODE_REMOTE_HIGH = 1700;
static constexpr int CLEAR_ESTOP_THRESHOLD = 1500;

ManualHandler manualHandler;
RemoteHandler remoteHandler;

Handler* activeHandler = nullptr;
ControlMode activeMode = MODE_MANUAL;
ControlMode previousMode = MODE_MANUAL;

ControlMode readRequestedMode() {
  const unsigned long pulse = pulseIn(MODE_PIN, HIGH, RC_TIMEOUT_US);

  if (pulse >= MODE_REMOTE_LOW && pulse <= MODE_REMOTE_HIGH) {
    return MODE_REMOTE;
  }

  return MODE_MANUAL;
}

bool readClearEStopRequest() {
  const unsigned long pulse = pulseIn(CLEAR_ESTOP_PIN, HIGH, RC_TIMEOUT_US);
  return pulse >= CLEAR_ESTOP_THRESHOLD;
}

Handler* handlerForMode(ControlMode mode) {
  if (mode == MODE_REMOTE) {
    return &remoteHandler;
  }

  return &manualHandler;
}

void changeMode(ControlMode newMode) {
  activeMode = newMode;
  activeHandler = handlerForMode(activeMode);

  if (activeHandler != nullptr) {
    activeHandler->onChange();
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(MODE_PIN, INPUT);
  pinMode(CLEAR_ESTOP_PIN, INPUT);

  /*
    TODO in handlers:
    - init() should call the base pin/servo setup.
    - init() should leave each handler in a known safe state.
  */
  manualHandler.init();
  remoteHandler.init();

  previousMode = readRequestedMode();
  changeMode(previousMode);
}

void loop() {
  const ControlMode requestedMode = readRequestedMode();

  if (requestedMode != previousMode) {
    previousMode = requestedMode;
    changeMode(requestedMode);
  }

  if (readClearEStopRequest()) {
    manualHandler.clearEStop();
    remoteHandler.clearEStop();
  }

  if (activeHandler != nullptr) {
    activeHandler->handle();
  }
}
