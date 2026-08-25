#include "RemoteHandler.h"
#include "ControllerUtils.h"
#include "Arduino.h"
#include "Servo.h"
#include "ControllerConstants.h"

void RemoteHandler::init() {
    setupPins();
    //Signals
    throttle = SERVO_AWAIT;
    throttleFiltered = SERVO_AWAIT;
    steering = SERVO_AWAIT;
    steeringFiltered = SERVO_AWAIT;

    emergencyStopSignal = SERVO_LOW;
    signal = false;

    //Driving Topic
    lastMotorUpdate = millis();
    lastSignal = 0;
}

void RemoteHandler::reset() {
    //Signals
    throttle = findThrottle();
    throttleFiltered = SERVO_AWAIT;
    steering = findSteering();
    steeringFiltered = SERVO_AWAIT;

    emergencyStopSignal = findEmergencyStopSignal();
    signal = checkSignal(throttle, emergencyStopSignal, steering);
    lastSignal = signal ? millis() : 0;

    //Driving Topic
    drive = SERVO_AWAIT;
    lastMotorUpdate = millis();
}

/** Sets the steering and driving motors off. */
void RemoteHandler::sendSafeOutputs() {
    hardware.sendSteer(SERVO_OFF);
    hardware.sendDrive(SERVO_AWAIT);
}

//Shutdown/Emergency Stop Topic
//SD/EStop: Finding Signals from Pulsing In Values
int RemoteHandler::findEmergencyStopSignal() {
    return pulseIn(ACTUATOR_CMD_PIN, HIGH);
}

//SD/EStop: Determining Signal Strength
/** Determines if the remote handler has signal from the RC controller by checking acceptable ranges.
* @param {unsigned long} throttle - The RC PWM throttle value from the receiver.
* @param {unsigned long} emergencyStopSIgnal - The RC PWM emergency value from the receiver.
* @param {unsigned long} steering - the RC PWM steering value from the receiver.
* @returns {bool} Whether acceptable signals are currently being received via the receiver.
*/
bool RemoteHandler::checkSignal(unsigned long throttle, unsigned emergencyStopSignal, unsigned long steering) { 
    if (throttle <= SERVO_LOW || steering <= SERVO_LOW) return false;
    return true;
}

//Driving/Braking Topic
//D/B: Finding Signal from Pulsing in from Throttle
unsigned long RemoteHandler::findThrottle() {
    return pulseIn(THROTTLE_CMD_PIN, HIGH);
}

//Steering Topic
//S: Finding Signal from Pulsing in from Steering
unsigned long RemoteHandler::findSteering() {
    return pulseIn(STEERING_CMD_PIN, HIGH);
}

void RemoteHandler::onChange() {
    Serial.println("Changed to Remote Handler");

    unsigned long now = millis();
    reset();
    if (!emergencyStopped) hardware.setBrakeActuatorTarget(DISENGAGE_BRAKE);
    updateMotors(steeringFiltered, drive, now);

    digitalWrite(GREEN_LIGHT_PIN, HIGH);
    digitalWrite(RED_LIGHT_PIN, LOW);

    Serial.println("Remote Handler Outputs Updated.");
}

void RemoteHandler::handle() {
    if (emergencyStopped) {
        sendSafeOutputs();
        hardware.setBrakeActuatorTarget(ENGAGE_BRAKE);
        return;
    }

    unsigned long now = millis();
    //Signals & E-Stop Handling
    emergencyStopSignal = findEmergencyStopSignal();
    if (emergencyStopSignal >= SERVO_AWAIT) {
        emergencyStopped = true;
        sendSafeOutputs();
        hardware.setBrakeActuatorTarget(ENGAGE_BRAKE);
        return;
    }

    steering = findSteering(); 
    throttle = findThrottle();
    signal = checkSignal(throttle, emergencyStopSignal, steering);

    if (!signal) {
        if ((lastSignal != 0 && now - lastSignal > TIMEOUT_MS)) {
            emergencyStopped = true;
            sendSafeOutputs();
            hardware.setBrakeActuatorTarget(ENGAGE_BRAKE);
        }
       
        return;
    }

    lastSignal = now;

    //I believe mapping steering/throttle to signed values and then back to RC values is redundant, since they map directly back to each other. (1100 - 1900) -> (-1000, 1000) -> (1100 - 1900)
    //Steering Topic
    //@see SteerController
    steeringFiltered = holdFilter(steering, steeringFiltered, RC_HOLD_THRES);

    //Driving Topic
    throttleFiltered = holdFilter(throttle, throttleFiltered, RC_HOLD_THRES);
    drive = throttleFiltered;

    updateMotors(steeringFiltered, drive, now);
}

