//STEERING MOTOR PINS
const uint8_t sDirPin = 8; // Direction Pin Steering
const uint8_t sPwmPin = 9; // PWM Pin Steering
const uint8_t motorSwitchPin = 13; //physically connects and disconnects arduino's signal to motors

//DRIVING MOTOR ADDRESS
const byte SYREN_ADDR = 128;

//ERROR STRING
String ERROR = "";

//DRIVING MOTOR DRIVES
int currentDrive = 0;
int desiredDrive = 0;

//THROTTLE RANGES
const int noSigCeil = 1050;
const int noDriveCeil = 1275;
const int lowDriveCeil = 1400;
const int midDriveCeil = 1700;
const int highDriveCeil = 1920; //extra slack

//DRIVING MOTOR SPEEDS
const int noDrive = 0;
const int lowDrive = 40;
const int midDrive = 80;
const int highDrive = 127;

//Potentiometer (0-1023)5V
int potPos = 1;
int potLeftThreshold = 700;
int potRightThreshold = 335;
int potCenterFloor = 460;
int potCenterCeil = 550;

//STEERING RC
int centerHeadingFloor = 1420;
int centerHeadingCeil = 1560;

//STEERING MOTOR
int targetHeading = 0;
bool targetTurnDir = LOW;
int currentHeading = 0;
int currentTurnSpeed = 0;
bool currentTurnDir = LOW;
int targetTurnSpeed = 0;
const int maxTurnSpeed = 130;

//SHUTDOWN / NO SIGNAL
bool isShutdown = false;
bool isNoSignal = false;

//TIMEOUT
unsigned long currentTime = 0;
unsigned long previousHit = 0;
int timeoutDurationMs = 3000;

//Delays + stepSize
const int rampDelay = 20; // delay(ms) for ramping motor speed
const int turnStepSize = 13;
const int driveStepSize = 2;
int sysPrintUpdateCount = 0;

void setup() {
  Serial.begin(9600);
  Serial1.begin(9600);
  delay(2000);

  pinMode(sDirPin, OUTPUT);
  pinMode(sPwmPin, OUTPUT);
  pinMode(18, INPUT_PULLUP);
  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  pinMode(4, INPUT_PULLUP);
  pinMode(A1, INPUT_PULLUP);

  digitalWrite(sDirPin, currentTurnDir);
  analogWrite(sPwmPin, currentTurnSpeed);
  Serial1.write(noDrive);

  delay(2000);
  Serial.println("SYSTEM ONLINE");

}

void loop() {
  //VARIABLES
  unsigned long eStop = pulseIn(2, HIGH);
  unsigned long steering = pulseIn(3, HIGH);
  unsigned long throttle = pulseIn(4, HIGH);
  int desiredDrive = checkDesiredDrive(throttle, currentDrive);
  potPos = analogRead(A1);
  currentTime = millis();
  int buttonstate = digitalRead(18);

  //CHECK ESTOP CONDITIONS
  checkEStop(eStop, throttle);
  checkSignal(throttle);

  //STEERING
  checkCurrentHeading();
  updateTargetHeading(steering);
  calculateTargetTurnSpeed();
  updateCurrentTurnDir();
  updateCurrentTurnSpeed();

  //DRIVING
  updateCurrentDrive(currentDrive, desiredDrive, isShutdown);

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
    Serial.print("Current Drive "); Serial.println(currentDrive);
    Serial.println("--------------");

    //STEERING
    Serial.println("STEERING");
    Serial.print("POT POS "); Serial.println(potPos);
    Serial.print("Current Turn Speed "); Serial.println(currentTurnSpeed);
    Serial.print("Current Turn Dir "); Serial.println(currentTurnDir);
    Serial.print("Current Heading "); Serial.println(currentHeading);
    Serial.print("Target Turn Speed "); Serial.println(targetTurnSpeed);
    Serial.print("Target Turn Dir "); Serial.println(targetTurnDir);
    Serial.print("Target Heading "); Serial.println(targetHeading);
    Serial.println("--------------");
    Serial.println(buttonstate);
    sysPrintUpdateCount = 0;
  }
  sysPrintUpdateCount++;
}

////////////////// UDFs /////////////////////////

///DRIVING///
void checkThrottle(){
    unsigned long THROTTLE = pulseIn(2, HIGH);
  while(THROTTLE > noDriveCeil){
    Serial.println("WARNING, THROTTLE HIGH");
    Serial.println(THROTTLE);
    delay(1000);
    THROTTLE = pulseIn(2, HIGH);
  }
}

void checkSignal(unsigned long THROTTLE){
  if(THROTTLE < noSigCeil){
    Serial.print("SIGNAL "); Serial.println(THROTTLE);
    isNoSignal = true;
    checkTimeout();
  }else{
    isNoSignal = false;
    previousHit = currentTime;
  }
}


void checkTimeout(){
  if(currentTime - previousHit > timeoutDurationMs){
    ERROR = "RC TIMED OUT";
    eStopProtocol();
  }
}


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


//DRIVES THE DRIVING MOTOR, ALSO CHECKS FOR SHUTDOWN CONDITION
void updateCurrentDrive(int CURRENT_DRIVE, int DESIRED_DRIVE, bool ISSHUTDOWN){
  //ESTOP CONDITION
  if(!ISSHUTDOWN){
    //RAMP UP OR DOWN
    if(CURRENT_DRIVE < DESIRED_DRIVE){
        currentDrive = currentDrive + driveStepSize;
    } else if (CURRENT_DRIVE > DESIRED_DRIVE){
        currentDrive = currentDrive - driveStepSize;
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
int checkDesiredDrive(unsigned long THROTTLE, int CURRENT_DRIVE){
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

///STEERING///

void updateMotors(){
  analogWrite(sPwmPin, currentTurnSpeed);
  digitalWrite(sDirPin, currentTurnDir);
  driveForward(currentDrive);
  delay(rampDelay);
}

void checkCurrentHeading(){
  if((potPos == 0) || (potPos == 1023)){
    eStopProtocol();
  }
  if(potPos < potCenterFloor){                  //HEADING RIGHT
    currentHeading = 1;
  } else if (potPos > potCenterCeil){           //HEADING LEFT
    currentHeading = -1;
  } else {                                      //HEADING STRAIGHT
    currentHeading = 0;
  }
}

void updateCurrentTurnDir(){
  //If the motor is now stopped and I want to go either left or right, set direction pin
  if(currentTurnSpeed == 0){
    if(targetTurnDir == LOW){
      currentTurnDir = LOW;   //Turn Left
    } else if(targetTurnDir == HIGH){
      currentTurnDir = HIGH;  //Turn Right
    }
  }
}

void updateCurrentTurnSpeed(){
  switch(targetTurnSpeed){
    case 0:
      if(currentTurnSpeed > 0){
      currentTurnSpeed = currentTurnSpeed - turnStepSize;
    }else{
      currentTurnSpeed = 0;
    }
      break;
    case maxTurnSpeed:
    if(currentTurnSpeed < maxTurnSpeed){
      currentTurnSpeed = currentTurnSpeed + turnStepSize;
    }else{
      currentTurnSpeed = maxTurnSpeed;
    }
      break;
    default:
      currentTurnSpeed = currentTurnSpeed - turnStepSize;
      break;
  }
}

void updateTargetHeading(unsigned long STEERING){
  //UPDATE HEADING AND DIRECTION
  if(STEERING < 500){
    eStopProtocol();
  } if(STEERING < centerHeadingFloor){           //HEAD RIGHT
    targetTurnDir = HIGH;
    targetHeading = 1;
  } else if (STEERING > centerHeadingCeil){    //HEAD LEFT
    targetTurnDir = LOW;
    targetHeading = -1;
  } else {                                      //HEAD STRAIGHT
    targetHeading = 0;
    //STRAIGHTEN OUT
    if(currentHeading == -1){
      targetTurnDir = HIGH;
    }else if(currentHeading == 1){
      targetTurnDir = LOW;
    }
  }
}

void calculateTargetTurnSpeed(){
  //Update Target Speed of Turn
  if((targetHeading == 0) && (currentHeading == 0)){                            //If I want to go straight and I'm going straight
    targetTurnSpeed = 0;            //Hold
  } else if (((targetTurnDir - currentTurnDir) != 0) && (currentTurnSpeed > 0)){  //If I want to go in different direction + there is currently motor speed
    targetTurnSpeed = 0;            //Slow Down
  } else {                                                                      //If I want to go either left or right
    targetTurnSpeed = maxTurnSpeed; //Speed Up
  }

  //Check Conflicts
  if((targetHeading == -1) && (potPos >= potLeftThreshold)){                    //If I want to turn left but I've reached the threshold
    targetTurnSpeed = 0;            //Stop
    Serial.println("LEFT LIMIT");
  } else if((targetHeading == 1) && (potPos <= potRightThreshold)){             //If I want to turn right but I've reached the threshold
    targetTurnSpeed = 0;            //Stop
    Serial.println("RIGHT LIMIT");
  }
}

///ESTOP///
void eStopProtocol(){
  while((currentDrive > noDrive) || (currentTurnSpeed > 0)){
    
    //DRIVING
    if(currentDrive > noDrive){
      currentDrive = currentDrive - driveStepSize;
      driveForward(currentDrive);
    }

    //STEERING
    if(currentTurnSpeed > 0){
      currentTurnSpeed = currentTurnSpeed - turnStepSize;
      analogWrite(sPwmPin, currentTurnSpeed);  //speed(0-255): PWM (currentSpeed -> targetSpeed)
    }

    delay(rampDelay);
  }
  lockedLoop();
}

void lockedLoop(){
  while(true){
    Serial.println(ERROR);
    Serial.println("LOCK LOOP");
    Serial.println();
    delay(3000);

    //DRIVING
    Serial.println("DRIVING");
    Serial.print("Current Drive "); Serial.println(currentDrive);
    Serial.println("--------------");

    //STEERING
    Serial.println("STEERING");
    Serial.print("POT POS "); Serial.println(potPos);
    Serial.print("Current Turn Speed "); Serial.println(currentTurnSpeed);
    Serial.print("Current Turn Dir "); Serial.println(currentTurnDir);
    Serial.print("Current Heading "); Serial.println(currentHeading);
    Serial.print("Target Turn Speed "); Serial.println(targetTurnSpeed);
    Serial.print("Target Turn Dir "); Serial.println(targetTurnDir);
    Serial.print("Target Heading "); Serial.println(targetHeading);
    Serial.println("--------------");
    Serial.println();
  }
}
