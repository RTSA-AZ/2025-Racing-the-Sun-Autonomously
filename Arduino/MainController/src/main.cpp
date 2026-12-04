#include <Arduino.h>
#include "ControllerUtils.h"
#include "AutonomousHandler.h"
#include "ManualHandler.h"
#include "RemoteHandler.h"
#include "HardwareManager.h"
#include "HandlerConstants.h"

static constexpr uint8_t MODE_SELECT_PIN = 5; //same as Ch4 pin

static constexpr int MODE_REMOTE_LOW_US = 1300;
static constexpr int MODE_REMOTE_HIGH_US = 1700;
static constexpr int ESTOP_ACTIVE_US = 1100;
static constexpr int MANUAL_ESTOP_ACTIVE_US = 5000;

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

unsigned long readRemoteEStopPulse() {
  return pulseIn(ACTUATOR_CMD_PIN, HIGH, RC_PULSE_TIMEOUT_US);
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
}

void activateAllEStops() {
  manualHandler.activateEStop();
  remoteHandler.activateEStop();
  autonomousHandler.activateEStop();
}

void setup() {
  Serial.begin(115200);

  pinMode(MODE_SELECT_PIN, INPUT);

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
  const unsigned long estopPulse = readRemoteEStopPulse();
  const int manualEStopPulse = hardwareManager.readManualEStopPin();

  if (estopPulse >= ESTOP_ACTIVE_US || manualEStopPulse >= MANUAL_ESTOP_ACTIVE_US) {
    activateAllEStops();
  } else if (estopPulse < ESTOP_ACTIVE_US && manualEStopPulse == 0) {
    clearAllEStops();
  }

  // handlers should control estop requests in their respective files
  const ControlMode requestedMode = readRequestedMode();
  if (requestedMode != activeMode) setActiveMode(requestedMode);

  if (activeHandler != nullptr) {
    activeHandler->handle();

    const int throttle = hardwareManager.displayedDrive;
    const int steering = hardwareManager.displayedSteer;
    hardwareManager.sendDisplayText(
      activeMode,
      activeHandler->isEmergencyStopped(),
      throttle,
      mapToClamped(throttle, SERVO_LOW, SERVO_HIGH, NORMALIZED_NEG, NORMALIZED_POS),
      steering,
      mapToClamped(steering, SERVO_LOW, SERVO_HIGH, NORMALIZED_NEG, NORMALIZED_POS)
    );
  }
}
