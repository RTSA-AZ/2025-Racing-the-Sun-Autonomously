// Sweep Sample
// Copyright (c) 2012 Dimension Engineering LLC
// See license.txt for license details.

#include <Servo.h>

Servo ST1, ST2; // We'll name the Sabertooth servo channel objects ST1 and ST2.
                // For how to configure the Sabertooth, see the DIP Switch Wizard for
                //   http://www.dimensionengineering.com/datasheets/SabertoothDIPWizard/start.htm
                // Be sure to select RC Microcontroller Mode for use with this sample.
                //
                // Connections to make:
                //   Arduino Pin 9  ->  Sabertooth S1
                //   Arduino Pin 10 ->  Sabertooth S2
                //   Arduino GND    ->  Sabertooth 0V
                //   Arduino VIN    ->  Sabertooth 5V (OPTIONAL, if you want the Sabertooth to power the Arduino)
                //
                // Sabertooth accepts servo pulses from 1000 us to 2000 us.
                // We need to specify the pulse widths in attach(). 0 degrees will be full reverse, 180 degrees will be
                // full forward. Sending a servo command of 90 will stop the motor. Whether the servo pulses control
                // the motors individually or control throttle and turning depends on your mixed mode setting.

// Notice these attach() calls. The second and third arguments are important.
// With a single argument, the range is 44 to 141 degrees, with 92 being stopped.
// With all three arguments, we can use 0 to 180 degrees, with 90 being stopped.


//Arduino Pin A0 -> Green wire Pedal
//Arduino Pin 5V -> Red wire Pedal
//Arduino Pin GND -> Black wire Pedal
//LOWEST : 173, HIGHEST : 858  <-- ORIGINALLY BUT MAY CHANGE OVER TIME, KEEP AN EYE OUT

void setup()
{
  Serial.begin(9600);
  ST1.attach( 9, 1000, 2000);
  ST2.attach(10, 1000, 2000);
}

void loop()
{
  
  int pedalVal = analogRead(A0);  //173-858

  int S1_sig;

  if(pedalVal < 375 ){ //Deadzone for consistency
    S1_sig = 90;  //Power Off
  } else if (pedalVal < 515){
    S1_sig = 110; //Low Power
  } else if (pedalVal < 654){
    S1_sig = 130; //Mid Power
  } else if (pedalVal < 890){
    S1_sig = 150; //High Power      NOTE: We probably do not want the motor to run at full power continuously as it could damage the motor. We should try to keep S1_sig below 180.
  } else if (pedalVal > 890){ //if there is a noticable shift in what is read from the pedal then take another look at it to not mess with the speed in the long run
    S1_sig = 90;  //Power Off
  }
  Serial.println(S1_sig);
  //
  // stages
  // off - 30% - <= 375
  // low - 20 % - (376 - 515)
  // medium - 20 % - (516 - 654)
  // high - 30% - (655 - 863) + headroom 
  // off

  // range 163 - 863 + (27 headroom)
  //actual ranges should be 167 - 863, but I added headroom
  ST1.write(S1_sig);  //M1A and M1B Motor

}
