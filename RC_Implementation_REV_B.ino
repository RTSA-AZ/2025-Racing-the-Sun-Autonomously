////TESTING RESULTS
///ESTOP
  //ARDUINO ON BEFORE RC : INPUT = 0    (ONLY AFTER ARDUINO WAS PREVIOUSLY DISCONNECTED FROM POWER, ELSE ARDUINO USES LAST RECORDED VALUE FROM RC DURING RESETS/REUPLOADS)
  //RC Controller POWERED OFF AFTER BEING CONNECTED : INPUT = 985-986 (ESTOP OFF, activation of estop will happen after 3 seconds of no communication)
  //RC DISCONNECTED FROM ARDUINO AT RC-END (REGARDLESS OF RC) : INPUT = 0
  //RC DISCONNECTED FROM ARDUINO AT ARDUINO-END (REGARDLESS OF RC): INPUT = 0

///THROTTLE
  //ARDUINO ON BEFORE RC : INPUT = 0
  //RC POWERED OFF AFTER BEING CONNECTED : INPUT < 1050 (refer to noSigCeil)
  //RC DISCONNECTED FROM ARDUINO AT RC-END (REGARDLESS OF RC) : INPUT = 0
  //RC DISCONNECTED FROM ARDUINO AT ARDUINO-END (REGARDLESS OF RC) : INPUT = 0



#include <Servo.h>

//SABERTOOTH 2x25 V2 MOTOR DRIVER
Servo ST1, ST2;

//ERROR STRING
String ERROR = "";

//DELAYS
int startingDelay = 10;
int stoppingDelay = 10;

//DRIVES
int currentDrive = 90;
int desiredDrive = 90;

//THROTTLE RANGES
const int noSigCeil = 1050;
const int noDriveCeil = 1275;
const int lowDriveCeil = 1400;
const int midDriveCeil = 1700;
const int highDriveCeil = 1920; //extra slack

//DRIVING MOTOR SPEEDS
const int noDrive = 90;
const int lowDrive = 110;
const int midDrive = 130;
const int highDrive = 150;

//SHUTDOWN / NO SIGNAL
bool isShutdown = false;
bool isNoSignal = false;

//Timeout
unsigned long currentTime = 0;
unsigned long previousHit = 0;
int timeoutDurationMs = 3000;

void setup() {
  Serial.begin(9600);
  pinMode(2, INPUT_PULLUP); //Throttle (NO THROTTLE : 1100-1110, HIGH THROTTLE : 1865-1886)
  //pinMode(3, INPUT); //Steering (LEFT MOST : 1890, AT REST : 1495 - 1501, RIGHT MOST : 1099)
  pinMode(4, INPUT_PULLUP); //EStop  (Down : 1886-1892, Up : 1094) //BEFORE RC IS ON = 0 //PHYSICALLY DISCONNECTED ~ 10000 //RECONNECTED = NORMAL
  ST1.attach( 9, 1000, 2000); //MOTOR 1
  ST2.attach(10, 1000, 2000); //MOTOR 2

  checkThrottle();  //Safety on startup

  delay(100);
}

void loop() {
  unsigned long throttle = pulseIn(2, HIGH);
  //unsigned long steering = pulseIn(3, HIGH);
  unsigned long eStop = pulseIn(4, HIGH);
  int desiredDrive = checkDesiredDrive(throttle, currentDrive);
  currentTime = millis();

  checkEStop(eStop, throttle);
  checkSignal(throttle);
  driveMotor(currentDrive, desiredDrive, isShutdown);

  //APPLY TO MOTOR
  ST1.write(currentDrive);
  //PRINT FOR DEBUGGING
    Serial.print("THROTTLE : "); Serial.print(throttle);
    Serial.print(", CURRENT SPEED : "); Serial.print(currentDrive);
    Serial.print(", DESIRED SPEED : "); Serial.println(desiredDrive);

  delay(startingDelay);

}


////////////////// UDFs /////////////////////////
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
    stopDrivingMotor();
  }
}


void checkEStop(unsigned long ESTOP, unsigned long THROTTLE){
  if((ESTOP > 1500) || (ESTOP == 0) || (THROTTLE < 10)){
    Serial.print("ESTOP "); Serial.println(THROTTLE);
    ERROR = "checkEStop";
    isShutdown = true;
    stopDrivingMotor();
  } else {
    isShutdown = false;
  }
}


//RAMPS DOWNWARD AT ANY DESIRED SPEED, CONTROLLED WITH THE stoppingDelay VARIABLE
void stopDrivingMotor(){
  while(currentDrive > 90){
    currentDrive--;
    ST1.write(currentDrive);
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
    stopDrivingMotor();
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
    stopDrivingMotor();
  }

  return DESIRED_DRIVE;
}

///Only way out is to hit the reset on arduino
void lockedLoop(){

  while(true){
    Serial.println(ERROR);
    Serial.println(currentDrive);
    delay(5000);
  }

}
