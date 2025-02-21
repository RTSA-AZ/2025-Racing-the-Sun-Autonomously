//Measured input from pedal : 169 - 861 (let's have some overhead safety so make the top value 900)
  // stages
  // off    30%     375
  // low    35%              
  // high   35%     
  // off

#include <Servo.h>

Servo ST1, ST2;

int currentDrive = 90;           //90-180
int desiredDrive = 90;           //90-180
bool shutDownDrive = false;

void setup() {
  Serial.begin(9600);
  ST1.attach( 9, 1000, 2000); //MOTOR 1
  ST2.attach(10, 1000, 2000); //MOTOR 2
}

//CHECKING STAGES
int checkDesiredDrive(int PEDAL_VAL){
  int DESIRED_DRIVE;

  if(PEDAL_VAL < 376){
    DESIRED_DRIVE = 90;       //off
  }else if(PEDAL_VAL < 618){
    DESIRED_DRIVE = 130;      //mid
  }else if(PEDAL_VAL < 900){
    DESIRED_DRIVE = 150;      //high
  }else{
    DESIRED_DRIVE = 90;       //off
  }

  return DESIRED_DRIVE;
}

//EMERGENCY SHUTDOWN
bool emergencyDriveDown(int CURRDRIVE){
  int N = abs(CURRDRIVE - 90);
  bool SHUTDOWNDRIVE = true;

  for(int i = 0; i < N; i++){
    if(CURRDRIVE > 90){
        CURRDRIVE--;
      } else if(CURRDRIVE < 90){
        CURRDRIVE++;
      } else {
        CURRDRIVE = 90;
      }
    ST1.write(CURRDRIVE);
    delay(100);
  }

  return SHUTDOWNDRIVE;
}

void loop() {
  //VARIABLES
  int pedalVal = analogRead(A0);  //163-863
  
  //CHECK WHAT STAGE WE WANT
  desiredDrive = checkDesiredDrive(pedalVal);

  //RAMP UP OR DOWN
  if(desiredDrive != 90){
    if(currentDrive < desiredDrive){
      currentDrive++;
    } else if (currentDrive > desiredDrive){
      currentDrive--;
    } else if (currentDrive == desiredDrive){
      //Do Nothing
    } else {
      shutDownDrive = emergencyDriveDown(currentDrive);
    }
  } else {
    ///IF WE HAVE A FLY WHEEL SCRAP THE REST
    ///currentDrive = 90;
    if(currentDrive > 90){
      currentDrive = currentDrive - 2;
    } else if(currentDrive < 90){
      currentDrive = currentDrive - 2;
    } else {
      currentDrive = 90;
    }
  }

  //IF EMERGENCY SHUTDOWN OCCURRED
  if(shutDownDrive == true){
    currentDrive = 90;
  }

  //APPLY TO MOTOR
  ST1.write(currentDrive);
  //PRINT FOR DEBUGGING
  Serial.print("PEDAL : ");
  Serial.print(pedalVal);
  Serial.print(", CURRENT SPEED : ");
  Serial.print(currentDrive);
  Serial.print(", DESIRED SPEED : ");
  Serial.println(desiredDrive);
}
