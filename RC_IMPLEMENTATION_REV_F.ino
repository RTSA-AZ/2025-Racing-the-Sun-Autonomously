/////////////// PINS + ADDRESSES ///////////////
//PINS
const uint8_t sDirPin = 8;  //STEERING MOTOR DIRECTION PIN
const uint8_t sPwmPin = 9;  //STEERING MOTOR PWM PIN
const uint8_t clutchPin = 10;

//DRIVING MOTOR ADDRESS
const byte SYREN_ADDR = 128;

//ACTUATOR DEVICE NUMBER
const byte DEVICE_NUMBER = 0x0B; // 11 decimal

/////////////// DELAYS + STEPSIZES ///////////////

//DELAYS
const int rampDelay = 20;

//STEPSIZES
const int turnStepSize = 10;
const int driveStepSize = 1;

/////////////// DRIVING MOTOR ///////////////

//DRIVES
int currDrive = 0;         
int targDrive = 0;

//DRIVING MOTOR SPEEDS
const int noDrive = 0;
const int lowDrive = 20;
const int midDrive = 50;
const int highDrive = 80;

/////////////// POTENTIOMETER ///////////////

//POT (0 - 1023)5V (true center 480)
int potPos = 1;

//THRESHOLDS
const int potLeftThreshold = 800;
const int potRightThreshold = 200;
const int potCenter = 480;

//STEPSIZES + NUMBER OF STEPS
const int potStepSize = 10;
const int numTurnSteps = (potLeftThreshold - potRightThreshold) / potStepSize;

/////////////// STEERING ///////////////

//HEADINGS + TURN DIRECTIONS
int currHeading = 0;
int targHeading = 0;
bool targTurnDir = LOW;
bool currTurnDir = LOW;

//TURN SPEEDS + SPEED THRESHOLD
int currTurnSpeed = 0;
int targTurnSpeed = 0;
const int maxTurnSpeed = 130;
const int slowTurnSpeed = 40;
const int noTurnSpeed = 0;
const int fastStepThresh = 10;

/////////////// REMOTE CONTROLLER ///////////////

//DRIVING RC
unsigned long throttle = 0;

//THROTTLE RANGES
const int noSigCeil = 1050;
const int noDriveCeil = 1275;
const int lowDriveCeil = 1400;
const int midDriveCeil = 1700;
const int highDriveCeil = 1920; //extra slack

//STEERING RC
unsigned long steering = 0;
const int steerDZRadius = 10;
const int steerCenter = 1490;
const int steerMaxLeft = steerCenter + steerDZRadius * (numTurnSteps / 2);
const int steerMaxRight = steerCenter - steerDZRadius * (numTurnSteps / 2);

//ESTOP RC
unsigned long eStop = 1800;

/////////////// DEBUGS + ERROR STATEMENTS ///////////////

//TIMEOUT
unsigned long currTime = 0;
unsigned long prevHit = 0;
int timeoutDurationMs = 3000;

//POTENTIAL ERRORS
bool isShutdown = false;
bool isNoSignal = false;

//DEBUG
int sysPrintUpdateCount = 0;

//ERROR STATEMENT
String ERROR = "";

/////////////// ESTOP ///////////////
uint16_t actBrakeEngage = 200;  //brake length for actuator
uint16_t actBrakeDisengage = 0;       //no braking actuator

void setup() {
  Serial.begin(9600);
  Serial1.begin(9600);    
  Serial2.begin(9600);   // to Jrk
  delay(2000);

  pinMode(sDirPin, OUTPUT);
  pinMode(sPwmPin, OUTPUT);
  pinMode(clutchPin, OUTPUT);
  pinMode(18, INPUT_PULLUP);
  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  pinMode(4, INPUT_PULLUP);
  pinMode(A1, INPUT_PULLUP);

  digitalWrite(sDirPin, currTurnDir);
  analogWrite(sPwmPin, currTurnSpeed);
  Serial1.write(noDrive);
  setActuatorTarget(actBrakeDisengage);
  digitalWrite(clutchPin, LOW); //CLUTCH ON

  delay(2000);
  Serial.println("SYSTEM ONLINE");

}

void loop() {
  //VARIABLES
  eStop = pulseIn(2, HIGH);
  steering = pulseIn(3, HIGH);
  throttle = pulseIn(4, HIGH);
  targDrive = checkTargetDrive(throttle, currDrive);
  potPos = analogRead(A1);
  currTime = millis();

  //CHECK ESTOP CONDITIONS
  checkEStop(eStop, throttle);
  checkSignal(throttle);

  //STEERING
  updateCurrentHeading();
  updateTargetHeading();
  updateTargetTurnDir();
  updateTargetTurnSpeed();
  updateCurrentTurnDir();
  updateCurrentTurnSpeed();

  //DRIVING
  updateCurrentDrive(currDrive, targDrive, isShutdown);

  //UPDATE MOTORS
  updateMotors();

  //SYSTEM PRINT
  if(sysPrintUpdateCount == 25){
    //INPUTS
    Serial.println("INPUTS");
    Serial.print("E STOP "); Serial.println(eStop);
    Serial.print("Steering "); Serial.println(steering);
    Serial.print("Throttle "); Serial.println(throttle);
    Serial.println("--------------");

    //DRIVING
    Serial.println("DRIVING");
    Serial.print("Current Drive "); Serial.println(currDrive);
    Serial.println("--------------");

    //STEERING
    Serial.println("STEERING");
    Serial.print("POT POS "); Serial.println(potPos);
    Serial.print("Current Turn Speed "); Serial.println(currTurnSpeed);
    Serial.print("Current Turn Dir "); Serial.println(currTurnDir);
    Serial.print("Current Heading "); Serial.println(currHeading);
    Serial.print("Target Turn Speed "); Serial.println(targTurnSpeed);
    Serial.print("Target Turn Dir "); Serial.println(targTurnDir);
    Serial.print("Target Heading "); Serial.println(targHeading);
    Serial.println("--------------");;
    sysPrintUpdateCount = 0;
  }
  sysPrintUpdateCount++;

}

/////////////// SAFETY ///////////////

void checkEStop(unsigned long ESTOP, unsigned long THROTTLE){
  if((ESTOP > 1500) || (ESTOP == 0) || (THROTTLE < 10)){
    Serial.print("ESTOP "); Serial.println(THROTTLE);
    ERROR = "checkEStop";
    isShutdown = true;
    eStopProtocol();
  } else {
    isShutdown = false;
  }
}

void checkSignal(unsigned long THROTTLE){
  if(THROTTLE < noSigCeil){
    Serial.print("SIGNAL "); Serial.println(THROTTLE);
    isNoSignal = true;
    checkTimeout();
  }else{
    isNoSignal = false;
    prevHit = currTime;
  }
}

void checkTimeout(){
  if(currTime - prevHit > timeoutDurationMs){
    ERROR = "RC TIMED OUT";
    eStopProtocol();
  }
}

void checkThrottle(){
    unsigned long THROTTLE = pulseIn(2, HIGH);
  while(THROTTLE > noDriveCeil){
    Serial.println("WARNING, THROTTLE HIGH");
    Serial.println(THROTTLE);
    delay(1000);
    THROTTLE = pulseIn(2, HIGH);
  }
}

/////////////// DRIVING MOTOR ///////////////

//DRIVES THE DRIVING MOTOR, ALSO CHECKS FOR SHUTDOWN CONDITION
void updateCurrentDrive(int CURRENT_DRIVE, int DESIRED_DRIVE, bool ISSHUTDOWN){
  //ESTOP CONDITION
  if(!ISSHUTDOWN){
    //RAMP UP OR DOWN
    if(CURRENT_DRIVE < DESIRED_DRIVE){
        currDrive = currDrive + driveStepSize;
    } else if (CURRENT_DRIVE > DESIRED_DRIVE){
        currDrive = currDrive - driveStepSize;
    } else if (CURRENT_DRIVE == DESIRED_DRIVE){
        //Do Nothing
    }
  }else{
    eStopProtocol();
  }

}

//THROTTLE SPEEDS
//NO THROTTLE       (< 1100)
//LOW SPEED     (1101 < x < 1300)
//MID SPEED     (1301 < x < 1700)
//HIGH SPEED    (1701 < x < 1900)
//ESTOP MALSPEED    (> 1900)
int checkTargetDrive(unsigned long THROTTLE, int CURRENT_DRIVE){
  int DESIRED_DRIVE;

  if(isNoSignal){
    DESIRED_DRIVE = CURRENT_DRIVE;   //no signal (keep same pace until timeout condition)
  }else if(THROTTLE < noDriveCeil){
    DESIRED_DRIVE = noDrive;        //off
  }else if(THROTTLE < lowDriveCeil){
    DESIRED_DRIVE = lowDrive;       //low
  }else if(THROTTLE < midDriveCeil){
    DESIRED_DRIVE = midDrive;       //mid
  }else if(THROTTLE < highDriveCeil){
    DESIRED_DRIVE = highDrive;      //high
  }else{
    ERROR = "checkDesiredDrive :: Throttle Too High";
    isShutdown = true;
    eStopProtocol();
  }

  return DESIRED_DRIVE;
}

void sendSyRenCommand(byte cmd, byte data){
  byte checkSum = (SYREN_ADDR + cmd + data) & 0x7F;
  Serial1.write(SYREN_ADDR);
  Serial1.write(cmd);
  Serial1.write(data);
  Serial1.write(checkSum);
}

void driveForward(byte s){
  sendSyRenCommand(0, s);
}

/////////////// STEERING MOTOR ///////////////

void updateCurrentHeading(){
  currHeading = (int)((potPos - potCenter) / potStepSize);  //returns the step of current heading
}

void updateTargetHeading(){
  int updatedSteer = steering;

  if(steering > steerMaxLeft){
    updatedSteer = steerMaxLeft;
  } else if(steering < steerMaxRight){
    updatedSteer = steerMaxRight;
  }

  targHeading = (int)((updatedSteer - steerCenter) / steerDZRadius);  //returns the step of target heading
}

void updateTargetTurnDir(){
  int heading_diff = currHeading - targHeading;

  if(currHeading > targHeading){
    targTurnDir = HIGH;     //RIGHT
  } else {
    targTurnDir = LOW;    //LEFT
  }

}

void updateTargetTurnSpeed(){
  int heading_diff = currHeading - targHeading;

  if(currHeading == targHeading){
    targTurnSpeed = noTurnSpeed;
  } else if (targHeading > currHeading){
    targTurnSpeed = slowTurnSpeed;
    if(heading_diff < (fastStepThresh * -1)){
      targTurnSpeed = maxTurnSpeed;
    }
  } else if (targHeading < currHeading) {
    targTurnSpeed = slowTurnSpeed;
    if(heading_diff > fastStepThresh){
      targTurnSpeed = maxTurnSpeed;
    }
  }

  //Conflicts
  if((targTurnDir != currTurnDir) && (currTurnSpeed > 0)){
    targTurnSpeed = 0;
  }

  if((targTurnDir == LOW) && (potPos >= potLeftThreshold)){                    //If I want to turn left but I've reached the threshold
    targTurnSpeed = 0;            //Stop
    Serial.println("LEFT LIMIT");
  } else if((targTurnDir == HIGH) && (potPos <= potRightThreshold)){             //If I want to turn right but I've reached the threshold
    targTurnSpeed = 0;            //Stop
    Serial.println("RIGHT LIMIT");
  }

}

void updateCurrentTurnDir(){
  //If the motor is now stopped and I want to go either left or right, set direction pin
  if(currTurnSpeed == 0){
    if(targTurnDir == LOW){
      currTurnDir = LOW;   //Turn Left
    } else if(targTurnDir == HIGH){
      currTurnDir = HIGH;  //Turn Right
    }
  }
}

void updateCurrentTurnSpeed(){
  switch(targTurnSpeed){
    case noTurnSpeed:
      if(currTurnSpeed > 0){
        currTurnSpeed = currTurnSpeed - turnStepSize;
      }else{
        currTurnSpeed = 0;
      }
      break;
    case slowTurnSpeed:
      if(currTurnSpeed < slowTurnSpeed){
        currTurnSpeed = currTurnSpeed + turnStepSize;
      }else{
        currTurnSpeed = slowTurnSpeed;
      }
      break;
    case maxTurnSpeed:
      if(currTurnSpeed < maxTurnSpeed){
        currTurnSpeed = currTurnSpeed + turnStepSize;
      }else{
        currTurnSpeed = maxTurnSpeed;
      }
      break;
    default:
      currTurnSpeed = currTurnSpeed - turnStepSize;
      break;
  }
}

/////////////// BOTH MOTORS ///////////////

void updateMotors(){
  analogWrite(sPwmPin, currTurnSpeed);
  digitalWrite(sDirPin, currTurnDir);
  driveForward(currDrive);
  delay(rampDelay);
}

/////////////// ESTOP PROTOCOL ///////////////
void setActuatorTarget(uint16_t target)
{
  if (target > 4095) target = 4095;
  uint8_t cmd[6];
  cmd[0] = 0xAA;            // Start byte
  cmd[1] = DEVICE_NUMBER;   // Device number
  cmd[2] = 0x40 + (target & 0x1F);   // lower 5 bits into command
  cmd[3] = (target >> 5) & 0x7F;     // higher 7 bits
  Serial2.write(cmd, 4);
  Serial2.flush();

  Serial.print("Target: ");
  Serial.println(target);
}


void eStopProtocol(){
  setActuatorTarget(actBrakeEngage);
  while((currDrive > noDrive) || (currTurnSpeed > 0)){
    
    //DRIVING
    if(currDrive > noDrive){
      currDrive = currDrive - driveStepSize;
      driveForward(currDrive);
    }

    //STEERING
    if(currTurnSpeed > 0){
      currTurnSpeed = currTurnSpeed - turnStepSize;
      analogWrite(sPwmPin, currTurnSpeed);  //speed(0-255): PWM (currentSpeed -> targetSpeed)
    }

    delay(rampDelay);
  }
  lockedLoop();
}

void lockedLoop(){
  while(true){
    Serial.println(ERROR);
    delay(3000);
  }
}