////TESTING RESULTS
///ESTOP
  //ARDUINO ON BEFORE RC : INPUT = 0    (ONLY AFTER ARDUINO WAS PREVIOUSLY DISCONNECTED FROM POWER, ELSE ARDUINO USES LAST RECORDED VALUE FROM RC DURING RESETS/REUPLOADS)
  //RC Controller POWERED OFF AFTER BEING CONNECTED : INPUT = 985-986 (ESTOP OFF, activation of estop will happen after 3 seconds of no communication)
  //RC DISCONNECTED FROM ARDUINO AT RC-END (REGARDLESS OF RC) : INPUT = 0
  //RC DISCONNECTED FROM ARDUINO AT ARDUINO-END (REGARDLESS OF RC): INPUT = 0

///THROTTLE
  //ARDUINO ON BEFORE RC : INPUT = 0
  //RC POWERED OFF AFTER BEING CONNECTED : INPUT < 1050 (refer to noDriveSigCeil)
  //RC DISCONNECTED FROM ARDUINO AT RC-END (REGARDLESS OF RC) : INPUT = 0
  //RC DISCONNECTED FROM ARDUINO AT ARDUINO-END (REGARDLESS OF RC) : INPUT = 0

///STEERING (TANK OR MODERN?)
  //ARDUINO ON BEFORE RC : INPUT = 0
  //RC POWERED OFF AFTER BEING CONNECTED : 1460 < INPUT < 1520 (refer to noSteer)
  //RC DISCONNECTED FROM ARDUINO AT RC-END (REGARDLESS OF RC) : INPUT = 0
  //RC DISCONNECTED FROM ARDUINO AT ARDUINO-END (REGARDLESS OF RC) : INPUT = 0

///POTENTIOMETER (TRY TO MAP OUT TURNING ON POTENTIOMETER WITH STEERING MOTOR)
  //LEFT LIMIT OUTPUT     xxxx
  //RIGHT LIMIT OUTPUT    xxxx
  //CENTER RANGE          xxxx < CENTER < xxxx
  //POTENTIOMETER DISCONNECTED (void checkSteeringFeedback(int POT))
      //5V
      //GND
      //WIPER

///ELECTROMAGNETIC CLUTCH
  //HOW TO TELL IF CLUTCH IS DISCONNECTED
    //IF STEERING MOTOR TURNS AND NOTHING HAPPENS TO POTENTIOMETER (void checkClutch())
  //HOW TO TELL IF CLUTCH IS ON/OFF
    //SET TO ON/OFF WITH BOOL (isClutchEngaged)
  



#include <Servo.h>

//SABERTOOTH 2x25 V2 MOTOR DRIVER
Servo dMotor;
Servo sMotor;

//ERROR STRING
String ERROR = "";

//DELAYS
int loopingDelay = 10;
int stoppingDelay = 10;

//DRIVES
int currentDrive = 90;
int desiredDrive = 90;

//THROTTLE RANGES
const int noDriveSigCeil = 1050;
const int noDriveCeil = 1275;
const int lowDriveCeil = 1400;
const int midDriveCeil = 1700;
const int highDriveCeil = 1920; //extra slack

//DRIVING MOTOR SPEEDS
const int dMotorStop = 90;
const int lowDrive = 100;
const int midDrive = 120;
const int highDrive = 150;

//STEERING
//(think in terms of speed, positive is Right, negative is Left)
int currentHeading = 1;
int desiredHeading = 1;
int maxSpeedTurnRight = 95;
int maxSpeedTurnLeft = 81;
int headingCenterFloor = 1450;
int headingCenterCeil = 1520;
int sMotorStop = 88;
int currentTurn = sMotorStop;

//potentiometer
int prevPotPos = 0;
int potPos = 0;
int potCenterFloor = 460;
int potCenterCeil = 550;
int potLeftLimit = 900;
int potRightLimit = 135;

//SHUTDOWN / NO SIGNAL
bool isShutdown = false;
bool isNoSignal = false;
bool turnConflict = false;

//Timeout
unsigned long currentTime = 0;
unsigned long previousHit = 0;
int timeoutDurationMs = 3000;

//Clutch
bool isClutchEngaged = false;
bool isClutchConnected = false;

void setup() {
  Serial.begin(9600);
  pinMode(3, INPUT_PULLUP); //Steering (LEFT MOST : 1895, AT REST : 1460 - 1516, RIGHT MOST : 1080)
  pinMode(4, INPUT_PULLUP); //Throttle
  pinMode(2, INPUT_PULLUP); //eStop
  dMotor.attach(9);  //DRIVING MOTOR
  sMotor.attach(10); //STEERING MOTOR
  dMotor.write(dMotorStop);
  sMotor.write(sMotorStop); //Stopping SMotor

  delay(2000);

  straightenKart();
  checkThrottle();      //do not start until throttle is down
}


void loop() {
  //VARIABLES
  unsigned long throttle = pulseIn(4, HIGH);
  unsigned long steering = pulseIn(3, HIGH);
  unsigned long eStop = pulseIn(2, HIGH);
  potPos = analogRead(A1);
  int desiredDrive = checkDesiredDrive(throttle, currentDrive);
  desiredHeading = checkDesiredHeading(steering);
  currentTime = millis();

  //SAFETY
  checkSignal(throttle);
  checkEStop(eStop, throttle);

  //STEERING
  checkCurrentHeading();
  checkTurnConflicts();
  steerMotor();

  //DRIVING
  checkEStop(eStop, throttle);
  driveMotor(currentDrive, desiredDrive, isShutdown);

  //APPLY TO MOTOR
  dMotor.write(currentDrive);

  //PRINT FOR DEBUGGING
    Serial.print("THROTTLE : "); Serial.print(throttle);
    Serial.print(", CURRENT SPEED : "); Serial.print(currentDrive);
    Serial.print(", DESIRED SPEED : "); Serial.println(desiredDrive);

    Serial.print("STEERING : "); Serial.print(steering);
    Serial.print(", CURRENT SPEED : "); Serial.print(currentTurn);
    Serial.print(", POT POSITION : "); Serial.println(potPos);

  delay(loopingDelay);

}


////////////////// UDFs /////////////////////////

///DRIVING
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
  if(THROTTLE < noDriveSigCeil){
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
    stopMotors();
  }
}


void checkEStop(unsigned long ESTOP, unsigned long THROTTLE){
  if((ESTOP > 1500) || (ESTOP == 0) || (THROTTLE < 10)){
    Serial.print("ESTOP "); Serial.println(THROTTLE);
    ERROR = "checkEStop";
    isShutdown = true;
    stopMotors();
  } else {
    isShutdown = false;
  }
}


//RAMPS DOWNWARD AT ANY DESIRED SPEED, CONTROLLED WITH THE stoppingDelay VARIABLE
void stopDrivingMotor(){
  while(currentDrive > dMotorStop){
    currentDrive--;
    dMotor.write(currentDrive);
    Serial.println(currentDrive);
    delay(stoppingDelay);
  }
  lockedLoop();
}


//DRIVES THE DRIVING MOTOR, ALSO CHECKS FOR SHUTDOWN CONDITION
void driveMotor(int CURRENT_DRIVE, int DESIRED_DRIVE, bool ISSHUTDOWN){
  //ESTOP CONDITION
  if(!ISSHUTDOWN){
    //RAMP UP OR DOWN
    if(CURRENT_DRIVE < DESIRED_DRIVE){
        currentDrive++;
    } else if (CURRENT_DRIVE > DESIRED_DRIVE){
        currentDrive--;
    } else if (CURRENT_DRIVE == DESIRED_DRIVE){
        //Do Nothing
    }
  }else{
    stopMotors();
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
    DESIRED_DRIVE = dMotorStop;        //off
  }else if(THROTTLE < lowDriveCeil){
    DESIRED_DRIVE = lowDrive;       //low
  }else if(THROTTLE < midDriveCeil){
    DESIRED_DRIVE = midDrive;       //mid
  }else if(THROTTLE < highDriveCeil){
    DESIRED_DRIVE = highDrive;      //high
  }else{
    ERROR = "checkDesiredDrive :: Throttle Too High";
    isShutdown = true;
    stopMotors();
  }

  return DESIRED_DRIVE;
}

///STEERING
void straightenKart(){
  potPos = analogRead(A1);
  if(potPos > potCenterCeil){           //need to turn right
    while(potPos > potCenterCeil){
      potPos = analogRead(A1);
      sMotor.write(92);
      Serial.println("TURNING RIGHT");
    }
  } else if(potPos < potCenterFloor){    //need to turn left
    while(potPos < potCenterFloor){
      potPos = analogRead(A1);
      sMotor.write(85);
      Serial.println("TURNING LEFT");
    }
  }
  sMotor.write(sMotorStop);
}

int checkDesiredHeading(unsigned long STEERING){
    if (STEERING < headingCenterFloor) {
      return 2; //2 is right
    } else if (STEERING > headingCenterCeil){
      return 0; //0 is left
    } else {
      return 1; //1 is straight
    }
}

void checkCurrentHeading(){
  if(potPos < potCenterFloor){          //current heading is right
    currentHeading = 2;
  } else if (potPos > potCenterCeil){   //current heading is left
    currentHeading = 0;
  } else {
    currentHeading = 1;
  }
  Serial.print("CURRENT HEADING : "); Serial.println(currentHeading);
}

void checkTurnConflicts(){
  //CHECK POT LIMITS
  if((desiredHeading == 0) && (potPos >= potLeftLimit)){
    Serial.println("POT LEFT LIMIT");
    stopSteeringMotor();
    turnConflict = true;
  } else if ((desiredHeading == 2) && (potPos <= potRightLimit)){
    Serial.println("POT RIGHT LIMIT");
    stopSteeringMotor();
    turnConflict = true;
  } else {
    turnConflict = false;
  }
}

void steerMotor(){
  if(turnConflict == false){
    if((desiredHeading == 1) && (currentHeading == 1)){
      stopSteeringMotor();
    } else if ((desiredHeading == 0) || (desiredHeading < currentHeading)){
      if(currentTurn > maxSpeedTurnLeft){
        currentTurn--;
      } else {
        currentTurn = maxSpeedTurnLeft;
      }
    } else if ((desiredHeading == 2) || (desiredHeading > currentHeading)){
      if(currentTurn < maxSpeedTurnRight){
        currentTurn++;
      } else {
        currentTurn = maxSpeedTurnRight;
      }
  } else {
    currentTurn = sMotorStop;
  }
  sMotor.write(currentTurn);
  }
}

//Stops steering motor
void stopSteeringMotor(){
  if(currentTurn < sMotorStop){
    while(currentTurn < sMotorStop){
      currentTurn++;
      sMotor.write(currentTurn);
      Serial.println(currentTurn);
      delay(stoppingDelay);
    }
  }else if(currentTurn > sMotorStop) {
    while(currentTurn > sMotorStop){
      currentTurn--;
      sMotor.write(currentTurn);
      Serial.println(currentTurn);
      delay(stoppingDelay);
    }
  }
}

void stopMotors(){
    while((currentDrive > dMotorStop) || (currentTurn != sMotorStop)){

      currentDrive--;

      if(currentTurn > sMotorStop){
        currentTurn--;
      } else if(currentTurn < sMotorStop){
        currentTurn++;
      }

      dMotor.write(currentDrive);
      sMotor.write(currentTurn);
      Serial.print(currentDrive); Serial.print(", "); Serial.println(currentTurn);
      delay(stoppingDelay);
    }
  lockedLoop();
}

///Only way out is to hit the reset on arduino
void lockedLoop(){

  while(true){
    Serial.println(ERROR);
    Serial.println(currentDrive);
    delay(5000);
  }

}