int throttlePin = 2;  // Pin connected to AR620 Channel 1 (Throttle)
int throttleValue;

//Reciever Setup - AR620
// Arduino GND connected to bottom BAT pin on Reciever
// Arduino 5V connected to middle BAT pin on Reciever
// throttlePin (defined above) connected to Top Data1 Pin on Reciever

//Controller Setup - DX6e 
// Move left joystick as far down as it can go 
//Hold power button for 4 seconds
//  if the left joy stick is pushed to far up, the controller will beep, and give an error message that "Throttle too high""


void setup() {
  Serial.begin(9600);
  pinMode(throttlePin, INPUT);
}

void loop() {
  throttleValue = pulseIn(throttlePin, HIGH);  // Read PWM pulse width

  //PWN range expectation: 1000-2000 µs range)
  //Actual Range: 1094 - 1890 µs 
  Serial.print("Throttle PWM: ");
  Serial.println(throttleValue);  

  delay(50);  
}
