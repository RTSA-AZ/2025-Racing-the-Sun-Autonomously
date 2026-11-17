#include "RemoteHandler.h"
#include "ControllerUtils.h"
#include "Arduino.h"
#include "Servo.h"
#include "HandlerConstants.h"

// RemoteHandler* RemoteHandler::instance = nullptr;

void RemoteHandler::init(long now) {
    lastMotorUpdate = now;
    
    //Maybe change to map/struct list and attach interrupts that way
    // attachInterrupt(digitalPinToInterrupt(THROTTLE_CMD_PIN), RemoteHandler::throttleISR, CHANGE);
    // attachInterrupt(digitalPinToInterrupt(STEERING_CMD_PIN), RemoteHandler::steerISR, CHANGE);
}

void RemoteHandler::reset() {
    //Signals
    throttle = hardware.getThrottle();
    throttleFiltered = SERVO_AWAIT;

    steering = hardware.getSteering();
    steeringFiltered = SERVO_AWAIT;

    signal = checkSignal(throttle, steering);
    lastSignal = signal ? millis() : 0;

    //Driving Topic
    drive = SERVO_AWAIT;
    lastMotorUpdate = millis();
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

    Serial.println("Remote Handler Outputs Updated.");
}

void RemoteHandler::handle() {
    unsigned long now = millis();
    if (emergencyStopped) return onEmergencyStop(now);

    //Light Color
    hardware.setLightColor(LightColor::YELLOW);
    
    int steering = hardware.getSteering(); 
    int throttle = hardware.getThrottle();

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
    int quadraticSteer = convertToQuadratic(steeringFiltered);
    
    //Driving Topic
    throttleFiltered = holdFilter(throttle, throttleFiltered, RC_HOLD_THRES);
    drive = throttleFiltered;

    hardware.setLCDText(
        (String("RSteer: ") + String(steeringFiltered)).c_str(),
        (String("Quad: ") + String(quadraticSteer)).c_str()
    );
    
    updateMotors(quadraticSteer, drive, now);
}

