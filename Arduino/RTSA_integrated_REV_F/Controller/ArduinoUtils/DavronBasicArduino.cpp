#include <Arduino.h>
#include <LiquidCrystal.h>

// Initialize the LCD interface pins
const int rs = 12, en = 11, d4 = 5, d5 = 4, d6 = 3, d7 = 2;
LiquidCrystal lcd(rs, en, d4, d5, d6, d7);

const int maxChars = 16;
char receivedChars[maxChars];
boolean newData = false;

// Global variable to store your final parsed integer
int steerValue = 0; 

void recvWithStartEndMarkers();
void showNewData();

void setup() {
  lcd.begin(16, 2);
  lcd.print("Ready...");
  Serial.begin(115200); 
}

void loop() {
  recvWithStartEndMarkers();
  
  // FIX: Only update the data and screen when a full message actually arrives
  if (newData == true) {
    // Convert the text array (e.g., "45") into a real mathematical integer
    steerValue = atoi(receivedChars); 
    
    showNewData();
    
    // Reset the flag so we wait for the next complete message
    newData = false; 
  }
}

void recvWithStartEndMarkers() {
  static boolean recvInProgress = false;
  static byte ndx = 0;
  char startMarker = '<';
  char endMarker = '>';
  char rc;

  while (Serial.available() > 0 && newData == false) {
    rc = Serial.read();

    if (recvInProgress == true) {
      if (rc != endMarker) {
        if (ndx < maxChars - 1) {
          receivedChars[ndx] = rc;
          ndx++;
        }
      }
      else {
        receivedChars[ndx] = '\0'; // Terminate the string safely
        recvInProgress = false;
        ndx = 0;
        newData = true;
      }
    }
    else if (rc == startMarker) {
      recvInProgress = true;
    }
  }
}

void showNewData() {
  lcd.clear();

  // Print Static label on row 1
  lcd.setCursor(0, 0);
  lcd.print("Steer Cmd:");

  // Print the numeric integer on row 2
  lcd.setCursor(0, 1);
  lcd.print(steerValue); 
}
