#include <Arduino.h>
#include "ManualHandler.h"
#include "RemoteHandler.h"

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
  - This sketch assumes the handler classes own output safety for their mode.
  - The handler classes still need cleanup before this sketch can compile cleanly.
*/

enum ControlMode {
  MODE_MANUAL,
  MODE_REMOTE
};

static constexpr uint8_t MODE_SELECT_PIN = 5;
static constexpr uint8_t CLEAR_ESTOP_PIN = 4;

static constexpr unsigned long RC_PULSE_TIMEOUT_US = 25000;
static constexpr int MODE_REMOTE_LOW_US = 1300;
static constexpr int MODE_REMOTE_HIGH_US = 1700;
static constexpr int CLEAR_ESTOP_ACTIVE_US = 1500;

ManualHandler manualHandler;
RemoteHandler remoteHandler;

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
  manualHandler.init();
  remoteHandler.init();

  setActiveMode(readRequestedMode());
}

void loop() {
  const ControlMode requestedMode = readRequestedMode();

  if (requestedMode != activeMode) {
    setActiveMode(requestedMode);
  }

  clearAllEStopsIfRequested();

  if (activeHandler != nullptr) {
    activeHandler->handle();
  }
}
