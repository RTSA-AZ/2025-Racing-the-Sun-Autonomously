#include "RemoteHandler.h"
#include "ControllerUtils.h"
#include "Arduino.h"
#include "Servo.h"
#include "HandlerConstants.h"

RemoteHandler* RemoteHandler::instance = nullptr;

void RemoteHandler::init(long now) {
    lastMotorUpdate = now;
    instance = this;
    
    //Maybe change to map/struct list and attach interrupts that way
    attachInterrupt(digitalPinToInterrupt(THROTTLE_CMD_PIN), RemoteHandler::throttleISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(STEERING_CMD_PIN), RemoteHandler::steerISR, CHANGE);
}

void RemoteHandler::activateEStop() {
    emergencyStopped = true;
    sendSafeOutputs();
}

void RemoteHandler::reset() {
    //Signals
    throttle = getThrottle();
    throttleFiltered = SERVO_AWAIT;

    steering = getSteering();
    steeringFiltered = SERVO_AWAIT;

    signal = checkSignal(throttle, steering);
    lastSignal = signal ? millis() : 0;

    //Driving Topic
    drive = SERVO_AWAIT;
    lastMotorUpdate = millis();
}

/** Sets the steering and driving motors off. */
void RemoteHandler::sendSafeOutputs() {
    hardware.publishSteer(SERVO_OFF);
    hardware.sendDrive(SERVO_AWAIT);
    hardware.setBrakeActuatorTarget(ENGAGE_BRAKE);
}

//SD/EStop: Determining Signal Strength
bool RemoteHandler::checkSignal(int throttle, int steering) { 
    return throttle > SERVO_LOW && throttle < SERVO_HIGH  
                && steering > SERVO_LOW && steering < SERVO_HIGH;
}

int RemoteHandler::filterSteering(int newSteering, int oldSteering) {
    if (abs(newSteering - RC_STEER_CENTER) <= RC_CENTER_THRESHOLD) return oldSteering;

    return holdFilter(newSteering, oldSteering, RC_HOLD_THRES);
}

void RemoteHandler::steerISR() {
    if (instance == nullptr) return;

    if (digitalRead(STEERING_CMD_PIN) == HIGH) {
        instance->riseTimeSteering = micros();
    } else {
        instance->steerPulse = micros() - instance->riseTimeSteering;
    }
}

void RemoteHandler::throttleISR() {
    if (instance == nullptr) return;

    if (digitalRead(THROTTLE_CMD_PIN) == HIGH) {
        instance->riseTimeThrottle = micros();
    } else {
        instance->throttlePulse = micros() - instance->riseTimeThrottle;
    }
}

int RemoteHandler::getSteering() {
    noInterrupts();
    int pulseWidth = steerPulse;
    interrupts();

    return pulseWidth;
}

int RemoteHandler::getThrottle() {
    noInterrupts();
    int pulseWidth = throttlePulse;
    interrupts();

    return pulseWidth;
}

int RemoteHandler::convertToQuadratic(int steerValue) {
    steerValue = mapToClamped(steerValue, SERVO_LOW, SERVO_HIGH, NORMALIZED_NEG, NORMALIZED_POS);
    // centered^2/ (range/2)
    int magnitude = (long)steerValue * (long)steerValue / 1000L;
    int normalizedQuadratic = steerValue < 0 ? -magnitude : magnitude;

    return mapToClamped(normalizedQuadratic, NORMALIZED_NEG, NORMALIZED_POS, SERVO_LOW, SERVO_HIGH);
}

void RemoteHandler::onChange() {
    Serial.println("Changed to Remote Handler");

    unsigned long now = millis();
    reset();
    if (!emergencyStopped) hardware.setBrakeActuatorTarget(DISENGAGE_BRAKE);
    updateMotors(steeringFiltered, SERVO_AWAIT, now);
    hardware.setLightColor(LightColor::YELLOW);

    Serial.println("Remote Handler Outputs Updated.");
}

void RemoteHandler::handle() {
    if (emergencyStopped) return sendSafeOutputs();
    unsigned long now = millis();

    steering = getSteering(); 
    throttle = getThrottle();

    signal = checkSignal(throttle, steering);
    if (!signal) {
        if ((lastSignal != 0 && now - lastSignal > TIMEOUT_MS)) {
            emergencyStopped = true;
        }
       
        return;
    }
    lastSignal = now;

    //I believe mapping steering/throttle to signed values and then back to RC values is redundant, since they map directly back to each other. (1100 - 1900) -> (-1000, 1000) -> (1100 - 1900)
    //Steering Topic
    //@see SteerController
    steeringFiltered = filterSteering(steering, steeringFiltered);
    //can be skipped and used steeringFiltered instead if necessary, added per request of team
    int quadraticSteer = convertToQuadratic(steeringFiltered);
    
    //Driving Topic
    throttleFiltered = holdFilter(throttle, throttleFiltered, RC_HOLD_THRES);
    drive = throttleFiltered;

    // hardware.updateLCD(
    //     String("RSteer: ") + String(steeringFiltered),
    //     String("Quad: ") + String(quadraticSteer)
    // );

    updateMotors(quadraticSteer, drive, now);
}

