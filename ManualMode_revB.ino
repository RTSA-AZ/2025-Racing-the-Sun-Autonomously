//Measured input from pedal : 169 - 861 (let's have some overhead safety so make the top value 900)
  // stages
  // off    30%     375
  // low    35%              
  // high   35%     
  // off

//DRIVING MOTOR ADDRESS
const byte SYREN_ADDR = 128;

int currentDrive = 0;         
int desiredDrive = 0;           
bool shutDownDrive = false;

//DRIVING MOTOR SPEEDS
const int noDrive = 0;
const int midDrive = 80;
const int highDrive = 125;

//delay times
const int rampDelay = 20;


//Driving Motor Step Size
const int dMotorStepSize = 5;

void setup() {
  Serial.begin(9600);
  Serial1.begin(9600);
  delay(2000);
  
  Serial1.write(noDrive);
}

void loop() {
  //VARIABLES
  int pedalVal = analogRead(A0);  //163-863
  
  //CHECK WHAT STAGE WE WANT
  desiredDrive = checkDesiredDrive(pedalVal);

  //PRINT FOR DEBUGGING
  Serial.print("PEDAL : ");
  Serial.print(pedalVal);
  Serial.print(", CURRENT SPEED : ");
  Serial.print(currentDrive);
  Serial.print(", DESIRED SPEED : ");
  Serial.println(desiredDrive);
}

//CHECKING STAGES
int checkDesiredDrive(int PEDAL_VAL){
  int DESIRED_DRIVE;

  if(PEDAL_VAL < 376){
    DESIRED_DRIVE = noDrive;       //off
  }else if(PEDAL_VAL < 700){
    DESIRED_DRIVE = midDrive;      //mid
  }else if(PEDAL_VAL < 900){
    DESIRED_DRIVE = highDrive;      //high
  }else{
    DESIRED_DRIVE = noDrive;       //off
  }

  return DESIRED_DRIVE;
}

int updateCurrentDrive(){
    //RAMP UP OR DOWN
  if(currentDrive < desiredDrive){
      currentDrive = currentDrive + dMotorStepSize;
  } else if (currentDrive > desiredDrive){
      currentDrive = currentDrive - dMotorStepSize;
  } else if (currentDrive == desiredDrive){
      //Do Nothing
  } else {
      stopDrivingMotor();
  }
  driveForward(currentDrive);
  delay(rampDelay);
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

//EMERGENCY SHUTDOWN
int stopDrivingMotor(){
  while(currentDrive > 0){
    currentDrive = currentDrive - 5;
    driveForward(currentDrive);
  }
}
