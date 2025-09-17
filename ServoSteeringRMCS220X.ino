#include <Wire.h>
#include <SoftwareSerial.h>


#define motorS 105
#define serA 1000

SoftwareSerial mySerial(19,18);
SoftwareSerial servoSerial(15,14);

int i = 0;

void servoturn(int numbers){
  char buffer[15];
  char servoChar[8] = "G";
  sprintf(buffer, "%d", numbers);
  strcat(servoChar, buffer);
  Serial.println(servoChar);
  servoSerial.println(servoChar);
  delay(100);
}

void setup(){
  Serial.begin(9600);
  servoSerial.begin(9600);
  servoSerial.println("S0");
  Serial.println("Position setted");
  servoSerial.println("P0"); //set position 0
  delay(1000);
  servoSerial.println("M80"); //set servo turning speed
  delay(1000);
}

void loop(){

  switch(i){
    case 0:
    Serial.println("Turning Left");
    servoturn(-serA);
    i = 1;
    break;

    case 1:
    Serial.println("Turning To Position 0");
    servoturn(0);
    i = 2;
    break;

    case 2:
    Serial.println("Turning Right");
    servoturn(serA);
    i = 3;
    break;

    case 3:
    Serial.println("Turning To Position 0");
    servoturn(0);
    i = 0;
    break;

  }
  delay(5000);

}