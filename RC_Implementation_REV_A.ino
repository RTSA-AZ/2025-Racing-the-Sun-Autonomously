#include <Servo.h>

//SABERTOOTH 2x25 V2 MOTOR DRIVER
Servo ST1, ST2;

//DELAYS
int startingDelay = 10;
int stoppingDelay = 10;

//DRIVES
int currentDrive = 90;
int desiredDrive = 90;

//DRIVING MOTOR SPEEDS
const int noDrive = 90;
const int lowDrive = 110;
const int midDrive = 130;
const int highDrive = 150;

//SHUTDOWN
bool shutdown = false;

void setup() {
  Serial.begin(9600);
  pinMode(2, INPUT); //Throttle (NO THROTTLE : 988-1002, HIGH THROTTLE : 1865-1886)
  //pinMode(3, INPUT); //Steering (LEFT MOST : 1890, AT REST : 1495 - 1501, RIGHT MOST : 1099)
  pinMode(4, INPUT); //EStop  (Down : 1886-1892, Up : 1094)
  ST1.attach( 9, 1000, 2000); //MOTOR 1
  ST2.attach(10, 1000, 2000); //MOTOR 2
}

void loop() {
  unsigned long throttle = pulseIn(2, HIGH);
  //unsigned long steering = pulseIn(3, HIGH);
  unsigned long eStop = pulseIn(4, HIGH);
  int desiredDrive = checkDesiredDrive(throttle);

  if(eStop < 1500){
    shutdown = true;
  } else {
    shutdown = false;
  }

  driveMotor(currentDrive, desiredDrive, shutdown);


  //APPLY TO MOTOR
  ST1.write(currentDrive);
  //PRINT FOR DEBUGGING
  if(!shutdown){
    Serial.print("THROTTLE : "); Serial.print(throttle);
    Serial.print(", CURRENT SPEED : "); Serial.print(currentDrive);
    Serial.print(", DESIRED SPEED : "); Serial.println(desiredDrive);
  }else{
    Serial.println("ESTOP ACTIVATED");
    Serial.print("CURRENT SPEED : "); Serial.println(currentDrive);
  }

  delay(startingDelay);

}


////////////////// UDFs /////////////////////////


//RAMPS DOWNWARD AT ANY DESIRED SPEED, CONTROLLED WITH THE stoppingDelay VARIABLE
void emergencyStopRamping(){
  while(currentDrive > 90){
    currentDrive--;
    Serial.println(currentDrive);
    delay(stoppingDelay);
  }
}


//DRIVES THE DRIVING MOTOR, ALSO CHECKS FOR SHUTDOWN CONDITION
void driveMotor(int CURRENT_DRIVE, int DESIRED_DRIVE, bool SHUTDOWN){
  //ESTOP CONDITION
  if(!SHUTDOWN){
    //RAMP UP OR DOWN
    if(CURRENT_DRIVE < DESIRED_DRIVE){
        currentDrive++;
    } else if (CURRENT_DRIVE > DESIRED_DRIVE){
        currentDrive--;
    } else if (CURRENT_DRIVE == DESIRED_DRIVE){
        //Do Nothing
    } else {
        //emergency shutdown
    }
  }else{
    emergencyStopRamping();
  }

}

//THROTTLE SPEEDS
//NO THROTTLE       (< 1100)
//LOW SPEED     (1101 < x < 1300)
//MID SPEED     (1301 < x < 1700)
//HIGH SPEED    (1701 < x < 1900)
//ESTOP MALSPEED    (> 1900)
int checkDesiredDrive(int THROTTLE){
  int DESIRED_DRIVE;

  if(THROTTLE < 1100){
    DESIRED_DRIVE = noDrive;       //off
  }else if(THROTTLE < 1300){
    DESIRED_DRIVE = lowDrive;      //low
  }else if(THROTTLE < 1700){
    DESIRED_DRIVE = midDrive;      //mid
  }else if(THROTTLE < 1900){
    DESIRED_DRIVE = highDrive;     //high
  }else{
    DESIRED_DRIVE = 90;            //off
  }

  return DESIRED_DRIVE;
}
