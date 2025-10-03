///STEERING (TANK OR MODERN?)
  //ARDUINO ON BEFORE RC : INPUT = 0
  //RC POWERED OFF AFTER BEING CONNECTED : 1460 < INPUT < 1520 (refer to noSteer)
  //RC DISCONNECTED FROM ARDUINO AT RC-END (REGARDLESS OF RC) : INPUT = 0
  //RC DISCONNECTED FROM ARDUINO AT ARDUINO-END (REGARDLESS OF RC) : INPUT = 0

///POTENTIOMETER (TRY TO MAP OUT TURNING ON POTENTIOMETER WITH STEERING MOTOR)
  //CW LIMIT OUTPUT       5V 0
  //CCW LIMIT OUTPUT      5V 1023
  //CENTER RANGE          490 < CENTER < 521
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

Servo dMotor;
Servo sMotor;

String ERROR = "";

//steering (think in terms of speed, positive is Right, negative is Left)
int currentHeading = 1;
int desiredHeading = 1;
int currentTurn = 90;
int maxSpeedTurnRight = 100;
int maxSpeedTurnLeft = 80;
int headingCenterFloor = 1450;
int headingCenterCeil = 1520;

//potentiometer
int prevPotPos = 0;
int potPos = 0;
int potCenterFloor = 490;
int potCenterCeil = 520;
int potLeftLimit = 900;
int potRightLimit = 135;


//delays
int updateDelay = 10;
int stoppingDelay = 10;

//shutdown
bool isShutdown = false;
bool isNoSignal = false;

//delays
int turnMotor = 10;
int updateScript = 500;


void setup() {
  Serial.begin(9600);
  pinMode(3, INPUT_PULLUP); //Steering (LEFT MOST : 1895, AT REST : 1460 - 1516, RIGHT MOST : 1080)
  dMotor.attach(9);  //DRIVING MOTOR
  sMotor.attach(10); //STEERING MOTOR
  dMotor.write(90);
  sMotor.write(90);
  straightenKart();
  delay(2000);
}

void loop() {
  unsigned long steering = pulseIn(3, HIGH);
  unsigned long eStop = pulseIn(4, HIGH);
  potPos = analogRead(A1);
  desiredHeading = checkDesiredHeading(steering, isShutdown);
  checkCurrentHeading();
  checkTurnConflicts();


  Serial.print("STEERING : "); Serial.println(steering);
  Serial.print("POT : "); Serial.println(potPos);

  delay(updateDelay);

}

void straightenKart(){
  potPos = analogRead(A1);
  if(potPos > potCenterCeil){           //need to turn right
    while(potPos > potCenterCeil){
      potPos = analogRead(A1);
      sMotor.write(95);
      Serial.println("TURNING RIGHT");
    }
  } else if(potPos < potCenterFloor){    //need to turn left
    while(potPos < potCenterFloor){
      potPos = analogRead(A1);
      sMotor.write(85);
      Serial.println("TURNING LEFT");
    }
  }
  sMotor.write(90);
}

int checkDesiredHeading(unsigned long STEERING, bool isShutdown){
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
  //check currentHeading
  if((desiredHeading == 0) && (potPos >= potLeftLimit)){
    Serial.println("POT LEFT LIMIT");
    stopSteeringMotor();
    currentHeading = 0; //left
  } else if ((desiredHeading == 2) && (potPos <= potRightLimit)){
    Serial.println("POT RIGHT LIMIT");
    stopSteeringMotor();
    currentHeading = 2; //right
  }

    //check changing direction
  if((currentHeading - desiredHeading) > 0){  //steering LEFT
    rampTurning(0); //TURN LEFT
    Serial.println("TURNING LEFT");
  } else if((currentHeading - desiredHeading) < 0){  //steering RIGHT
    rampTurning(1); //TURN RIGHT
    Serial.println("TURNING RIGHT");
  }

    //unique case (heading straight)
  if ((currentHeading == 1) && (desiredHeading == 1)){
    stopSteeringMotor();
    Serial.println("FORWARD");

  } else {
      Serial.println("Continuing Turn");
  }

}

//Slow steering motor to 90
void stopSteeringMotor(){
  if(currentTurn < 90){
    while(currentTurn < 90){
      currentTurn++;
      sMotor.write(currentTurn);
      Serial.println(currentTurn);
      delay(turnMotor);
    }
  }else if(currentTurn > 90) {
    while(currentTurn > 90){
      currentTurn--;
      sMotor.write(currentTurn);
      Serial.println(currentTurn);
      delay(turnMotor);
    }
  }

}

//TURNING
void rampTurning(int DIR){
  if(DIR == 0){   //turn left
    while(currentTurn > maxSpeedTurnLeft){
      currentTurn--;
      sMotor.write(currentTurn);
      Serial.println(currentTurn);
      delay(turnMotor);
    }
  }else if(DIR == 1) {    // turn right
    while(currentTurn < maxSpeedTurnRight){
      currentTurn++;
      sMotor.write(currentTurn);
      Serial.println(currentTurn);
      delay(turnMotor);
    }
  }
}

