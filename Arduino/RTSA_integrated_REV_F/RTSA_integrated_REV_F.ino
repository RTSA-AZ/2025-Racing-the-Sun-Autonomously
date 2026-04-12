//  RTSA_integrated.ino 
// Includes
#include <Arduino.h>
#include "Arduino_H7_Video.h"
#include "lvgl.h"
#include "Arduino_GigaDisplayTouch.h"
#include <SDRAM.h>
#include <Wire.h>
#include <Arduino_LSM6DSOX.h>
#include <Ethernet.h>
#include <EthernetUdp.h>

// GUI PINS
const int pinMode0 = 31;
const int pinMode1 = 33;
const int pinRecording = 35;
const int pinCalibration = 37;
#define VOLTAGE_PIN A0

//STEERING MOTOR PINS
const uint8_t sDirPin = 8; // Direction Pin Steering
const uint8_t sPwmPin = 9; // PWM Pin Steering
const uint8_t clutchPin = 47;
const uint8_t redLight = 51;
const uint8_t greenLight = 49;
const uint8_t hornPin = 53;

// === RTSA ETH BEGIN =====================================================
#pragma pack(push, 1)
struct RtsaDataPacket {
  uint32_t magic;        // 'RTSA'
  uint32_t seq;          // sequence number
  uint32_t epoch;        // UNIX time seconds (best-effort)
  uint8_t  mode;         // mirrors currentMode (SelectedMode)
  float    speed;        // sensor speed
  uint8_t  drive_enum;   // 0 idle, 1 fwd, 2 rev
  float    heading_pot;  // currentHeading
  float    target;       // targetHeading
};
#pragma pack(pop)

#pragma pack(push, 1)
struct RtsaAutoCmdPacket {
  uint32_t magic;            // 'AUTO'
  uint32_t epoch;            // unix time
  uint8_t  target_speed;     // 0,1,2,3
  int8_t   target_heading;   // -30 ... 30
};
#pragma pack(pop)


// Network config
static byte RTSA_ETH_MAC[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0x13, 0x71 };
IPAddress RTSA_LOCAL_IP(192,168,137,10);
IPAddress RTSA_GATEWAY (192,168,137,1);
IPAddress RTSA_SUBNET  (255,255,255,0);
IPAddress RTSA_DNS     (192,168,137,1);

// RTSA nodes
IPAddress RTSA_NODE_WINDOWS (192,168,137,1);
IPAddress RTSA_NODE_MANAGER     (192,168,137,2);
IPAddress RTSA_NODE_IMAGE_PROC  (192,168,137,3);
IPAddress RTSA_NODE_DATABASE    (192,168,137,4);

// Ports/tokens
const uint16_t RTSA_UDP_PORT_RUN       = 5006;
const uint16_t RTSA_UDP_PORT_SHUTDOWN  = 5005;
const uint16_t RTSA_UDP_PORT_DATA      = 5007;
const uint16_t RTSA_UDP_PORT_AUTO_CMD = 5008;
const char*    RTSA_RUN_START_TOKEN    = "rtsa_start";
const char*    RTSA_RUN_STOP_TOKEN     = "rtsa_stop";
const char*    RTSA_SHUTDOWN_TOKEN     = "rtsa_shutdown";
const char*    RTSA_AUTO_START_TOKEN     = "rtsa_auto_start";

EthernetUDP RTSA_Udp;

// Command rate limit
const uint32_t RTSA_MIN_RESEND_INTERVAL_MS = 250;
uint32_t rtsa_lastSendMs = 0;
String   rtsa_lastMsgSig;

// 30 Hz scheduler
const uint32_t RTSA_DATA_INTERVAL_MS = 33;
uint32_t rtsa_lastDataMs = 0;
uint32_t rtsa_seq = 0;

// Telemetry staging
float   rtsa_cur_speed = 0.0f;
uint8_t rtsa_cur_drive = 0;
float   rtsa_cur_heading = 0.0f;
float   rtsa_cur_target  = 0.0f;
int driveVal = 0;
bool telemetry_ready = false;



int manualCurrentDrive = 0;           //90-180
int manualDesiredDrive = 0;           //90-180
bool shutDownDrive = false;

//remote vars
//DRIVING MOTOR ADDRESS
const byte SYREN_ADDR = 128;

//ACTUATOR DEVICE NUMBER
const byte DEVICE_NUMBER = 0x0B; // 11 decimal

/////////////// DELAYS + STEPSIZES ///////////////

//DELAYS
const int rampDelay = 20;

//STEPSIZES
const int turnStepSize = 10;
const int driveStepSize = 5;

/////////////// DRIVING MOTOR ///////////////
//DRIVES
int remoteCurrentDrive = 0;         
int remoteDesiredDrive = 0;

//DRIVING MOTOR SPEEDS
const int noDrive = 0;
const int lowDrive = 60;
const int midDrive = 100;
const int highDrive = 120;

/////////////// POTENTIOMETER ///////////////

//POT (0 - 1023)5V (true center 480)
int potPos = 1;

//THRESHOLDS
const int potLeftThreshold = 800;
const int potRightThreshold = 200;
const int potCenter = 480;

//STEPSIZES + NUMBER OF STEPS
const int potStepSize = 10;
const int numTurnSteps = (potLeftThreshold - potRightThreshold) / potStepSize;

/////////////// STEERING ///////////////

//HEADINGS + TURN DIRECTIONS
int currHeading = 0;
int targHeading = 0;
bool targTurnDir = LOW;
bool currTurnDir = LOW;

//TURN SPEEDS + SPEED THRESHOLD
int currTurnSpeed = 0;
int targTurnSpeed = 0;
const int maxTurnSpeed = 130;
const int slowTurnSpeed = 40;
const int noTurnSpeed = 0;
const int fastStepThresh = 10;

/////////////// REMOTE CONTROLLER ///////////////

//DRIVING RC
unsigned long throttle = 0;

//THROTTLE RANGES
const int noSigCeil = 1050;
const int noDriveCeil = 1275;
const int lowDriveCeil = 1400;
const int midDriveCeil = 1700;
const int highDriveCeil = 1920; //extra slack

//STEERING RC
unsigned long steering = 0;
const int steerDZRadius = 10;
const int steerCenter = 1490;
const int steerMaxLeft = steerCenter + steerDZRadius * (numTurnSteps / 2);
const int steerMaxRight = steerCenter - steerDZRadius * (numTurnSteps / 2);

//ESTOP RC
unsigned long eStop = 1800;

// --- E-Stop interrupt state ---
volatile bool estopTriggered = false;

void estopISR() {
  estopTriggered = true;
}

/////////////// DEBUGS + ERROR STATEMENTS ///////////////

//TIMEOUT
unsigned long currTime = 0;
unsigned long prevHit = 0;
int timeoutDurationMs = 3000;

//POTENTIAL ERRORS
bool isShutdown = false;
bool isNoSignal = false;

//DEBUG
int sysPrintUpdateCount = 0;

//ERROR STATEMENT
String errorMsg = "";

/////////////// ESTOP ///////////////
uint16_t actBrakeEngage = 300;  //brake length for actuator
uint16_t actBrakeDisengage = 0;       //no braking actuator

// Autonomous vars
const uint32_t RTSA_AUTO_MAGIC = 0x4155544F;

// Driving
int autoCurrentDrive = 0;        // current PWM in autonomous mode
bool auto_estop_triggered = false;

// Steering State
int auto_currHeading = 0;        // current heading step
int auto_targHeading = 0;        // target heading step

// Steering Turn Direction & Speed
int auto_currTurnSpeed = 0;      // current steering motor PWM
int auto_targTurnSpeed = 0;      // target steering motor PWM
int auto_currTurnDir = LOW;      // current steering direction
int auto_targTurnDir = LOW;      // target steering direction

// Potentiometer position (for steering feedback)
int auto_potPos = 0;

// Incoming AUTO packet fields
int8_t auto_target_heading = 0;  // comes from packet
uint8_t auto_target_speed = 0;   // comes from packet

// Flags
bool auto_cmd_valid = false;

// Autonomous failsafe
const uint32_t RTSA_AUTO_TIMEOUT_MS = 10000;  // 10 seconds
uint32_t auto_last_receive_ms = 0;


//GUI VARS
// --- GUI Code (from RTSA_GUI.ino) ---
Arduino_H7_Video Display(800, 480, GigaDisplayShield);
Arduino_GigaDisplayTouch TouchDetector;

// ---- Application Screens Enum ----
enum AppScreen {
    MODE_SELECT,
    MANUAL,
    REMOTE,
    AUTONOMOUS_SETUP,
    AUTONOMOUS_CALIBRATION,
    AUTONOMOUS_SET_DISTANCE,
    AUTONOMOUS_SET_LAPS,
    AUTONOMOUS_RUNNING_DIST,
    AUTONOMOUS_RUNNING_LAPS,
    ESTOP_SCREEN
};

AppScreen currentScreen = MODE_SELECT;

void switchScreen(AppScreen newScreen);


// ---- LVGL Screen Pointers ----
lv_obj_t* mode_select_screen_obj;
lv_obj_t* manual_screen_obj;
lv_obj_t* remote_screen_obj;
lv_obj_t* autonomous_setup_obj;
lv_obj_t* autonomous_calibration_obj;
lv_obj_t* autonomous_set_distance_obj;
lv_obj_t* autonomous_set_laps_obj;
lv_obj_t* autonomous_dist_obj;
lv_obj_t* autonomous_laps_obj;
lv_obj_t* estop_screen_obj;

enum SelectedMode { NONE, MODE_MANUAL, MODE_REMOTE, MODE_AUTONOMOUS };
SelectedMode selectedMode = NONE;
SelectedMode currentMode = NONE;
SelectedMode prevMode = NONE;

lv_obj_t* btn_manual;
lv_obj_t* btn_remote;
lv_obj_t* btn_autonomous;

//E Stop
int estop = 0;

// Manual/Remote
float accel_value = 0.0;   
float speed_value = 0.0;   
float gps_lat = 0.0;       
float gps_long = 0.0;     
bool recording = false;
float lastUpdateTime = 0.0;
float velocityX = 0.0;
float velocityY = 0.0;
float velocityZ = 0.0;

// Autonomous
float current_distance = 0.0;
float total_distance = 0.0;
int current_lap = 0;
int total_laps = 0;
float set_distance = 0.0;
int set_laps = 0;

// Cali
float left_bound_voltage = 0.0;
float right_bound_voltage = 0.0;
float current_voltage = 0.0;

bool setting_left = false;
bool setting_right = false;


// Text labels
lv_obj_t* lbl_accel;
lv_obj_t* lbl_speed;
lv_obj_t* lbl_gps;
lv_obj_t* btn_record_manual;
lv_obj_t* btn_record_remote;
lv_obj_t* btn_cali_confirm;
lv_obj_t* btn_dist_confirm;
lv_obj_t* btn_laps_confirm;
lv_obj_t* lbl_current_distance;
lv_obj_t* lbl_total_distance;
lv_obj_t* lbl_current_lap;
lv_obj_t* lbl_total_laps;
lv_obj_t *label_left_val;
lv_obj_t *label_right_val;
lv_obj_t *label_info;
lv_obj_t *label_lap_count;
lv_obj_t* label_status;          
lv_obj_t* label_current_lap;     
lv_obj_t* label_total_laps;
lv_obj_t* lbl_slider_value;
lv_obj_t* slider_distance;  
    

void switchScreen(AppScreen newScreen) {
    currentScreen = newScreen;

    switch(newScreen) {
        case MODE_SELECT: 
          lv_scr_load(mode_select_screen_obj); 
          manualCurrentDrive = 0;           
          manualDesiredDrive = 0;   
          remoteCurrentDrive = 0;
          remoteDesiredDrive = 0;   
        break;
        case MANUAL: lv_scr_load(manual_screen_obj); break;
        case REMOTE: lv_scr_load(remote_screen_obj); break;
        case AUTONOMOUS_SETUP: lv_scr_load(autonomous_setup_obj); break;
        case AUTONOMOUS_CALIBRATION: lv_scr_load(autonomous_calibration_obj); break;
        case AUTONOMOUS_SET_DISTANCE: lv_scr_load(autonomous_set_distance_obj); break;
        case AUTONOMOUS_SET_LAPS: lv_scr_load(autonomous_set_laps_obj); break;
        case AUTONOMOUS_RUNNING_DIST: lv_scr_load(autonomous_dist_obj); break;
        case AUTONOMOUS_RUNNING_LAPS: lv_scr_load(autonomous_laps_obj); break;
        case ESTOP_SCREEN: lv_scr_load(estop_screen_obj); break;
    }
}

void mode_button_event(lv_event_t* e) {
    lv_obj_t* btn = (lv_obj_t*)lv_event_get_target(e);

    if(btn == btn_manual) selectedMode = MODE_MANUAL;
    else if(btn == btn_remote) selectedMode = MODE_REMOTE;
    else if(btn == btn_autonomous) selectedMode = MODE_AUTONOMOUS;
    
    lv_obj_set_style_bg_color(btn_manual, selectedMode == MODE_MANUAL ? lv_color_hex(0x00FF00) : lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_set_style_bg_color(btn_remote, selectedMode == MODE_REMOTE ? lv_color_hex(0x00FF00) : lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_set_style_bg_color(btn_autonomous, selectedMode == MODE_AUTONOMOUS ? lv_color_hex(0x00FF00) : lv_color_hex(0xCCCCCC), LV_PART_MAIN);
}

void confirm_mode_event(lv_event_t* e) {
    (void)e;
    switch(selectedMode) {
        case MODE_MANUAL: switchScreen(MANUAL); break;
        case MODE_REMOTE: switchScreen(REMOTE); break;
        case MODE_AUTONOMOUS: switchScreen(AUTONOMOUS_SETUP); break;
        default: break;
    }
}

void back_to_mode_select_event(lv_event_t* e) {
    (void)e;
    selectedMode = NONE;
    switchScreen(MODE_SELECT);
}

void setupModeSelectScreen() {
    mode_select_screen_obj = lv_obj_create(NULL);
    lv_obj_set_size(mode_select_screen_obj, Display.width(), Display.height());

    // Top zone
    lv_obj_t* top_zone = lv_obj_create(mode_select_screen_obj);
    lv_obj_set_size(top_zone, Display.width(), 80);
    lv_obj_align(top_zone, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_opa(top_zone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(top_zone, 0, 0);

    lv_obj_t* top_label = lv_label_create(top_zone);
    lv_label_set_text(top_label, "Please select a mode");
    lv_obj_center(top_label);

    // Middle zone: mode buttons
    lv_obj_t* middle_zone = lv_obj_create(mode_select_screen_obj);
    lv_obj_set_size(middle_zone, Display.width(), 200);
    lv_obj_align(middle_zone, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_flex_flow(middle_zone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(middle_zone, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(middle_zone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(middle_zone, 0, 0);

    // Manual button
    btn_manual = lv_btn_create(middle_zone);
    lv_obj_set_size(btn_manual, 200, 80);
    lv_obj_set_style_bg_color(btn_manual, lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_add_event_cb(btn_manual, mode_button_event, LV_EVENT_CLICKED, NULL);

    //Manual label
    lv_obj_t* lbl_manual = lv_label_create(btn_manual);
    lv_label_set_text(lbl_manual, "Manual");
    lv_obj_center(lbl_manual);
    

    // Remote button
    btn_remote = lv_btn_create(middle_zone);
    lv_obj_set_size(btn_remote, 200, 80);
    lv_obj_set_style_bg_color(btn_remote, lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_add_event_cb(btn_remote, mode_button_event, LV_EVENT_CLICKED, NULL);

    //Remote label
    lv_obj_t* lbl_remote = lv_label_create(btn_remote);
    lv_label_set_text(lbl_remote, "Remote");
    lv_obj_center(lbl_remote);

    // Autonomous button
    btn_autonomous = lv_btn_create(middle_zone);
    lv_obj_set_size(btn_autonomous, 200, 80);
    lv_obj_set_style_bg_color(btn_autonomous, lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_add_event_cb(btn_autonomous, mode_button_event, LV_EVENT_CLICKED, NULL);

    //Autonomous label
    lv_obj_t* lbl_autonomous = lv_label_create(btn_autonomous);
    lv_label_set_text(lbl_autonomous, "Autonomous");
    lv_obj_center(lbl_autonomous);


    // Bottom zone: Confirm button
    lv_obj_t* bottom_zone = lv_obj_create(mode_select_screen_obj);
    lv_obj_set_size(bottom_zone, Display.width(), 80);
    lv_obj_align(bottom_zone, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_opa(bottom_zone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(bottom_zone, 0, 0);

    //Confirm button
    lv_obj_t* btn_confirm = lv_btn_create(bottom_zone);
    lv_obj_set_size(btn_confirm, 200, 60);
    lv_obj_align(btn_confirm, LV_ALIGN_CENTER, 0, 0);
    lv_obj_add_event_cb(btn_confirm, confirm_mode_event, LV_EVENT_CLICKED, NULL);

    //Confirm label
    lv_obj_t* lbl_confirm = lv_label_create(btn_confirm);
    lv_label_set_text(lbl_confirm, "Confirm");
    lv_obj_center(lbl_confirm);
}

void setupManualScreen() {
    manual_screen_obj = lv_obj_create(NULL);

    // --- Top zone ---
    lv_obj_t* top_zone = lv_obj_create(manual_screen_obj);
    lv_obj_set_size(top_zone, Display.width(), 80);
    lv_obj_align(top_zone, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_flex_flow(top_zone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(top_zone, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(top_zone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(top_zone, 0, 0);

    // Back button
    lv_obj_t* btn_back = lv_btn_create(top_zone);
    lv_obj_set_size(btn_back, 120, 50);
    lv_obj_add_event_cb(btn_back, [](lv_event_t* e){
        recording = false;               
        lv_obj_set_style_bg_color(btn_record_manual, lv_color_hex(0xFF0000), LV_PART_MAIN); 
        back_to_mode_select_event(e);
    }, LV_EVENT_CLICKED, NULL);

    //Back Label
    lv_obj_t* lbl_back = lv_label_create(btn_back);
    lv_label_set_text(lbl_back, "Back");
    lv_obj_center(lbl_back);

    // Spacer
    lv_obj_t* spacer = lv_obj_create(top_zone);
    lv_obj_set_width(spacer, 20);
    lv_obj_set_style_bg_opa(spacer, LV_OPA_TRANSP, 0);

    // Mode label
    lv_obj_t* mode_label = lv_label_create(top_zone);
    lv_label_set_text(mode_label, "Current Mode:\nManual");
    lv_obj_set_style_flex_grow(mode_label, 1, LV_PART_MAIN);
    lv_obj_set_style_text_align(mode_label, LV_TEXT_ALIGN_RIGHT, 0);

    // --- Bottom zone ---
    lv_obj_t* bottom_zone = lv_obj_create(manual_screen_obj);
    lv_obj_set_size(bottom_zone, Display.width(), Display.height() - 80);
    lv_obj_align(bottom_zone, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_flex_flow(bottom_zone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bottom_zone, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(bottom_zone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(bottom_zone, 0, 0);

    // Acceleration display
    lv_obj_t* panel_accel = lv_obj_create(bottom_zone);
    lv_obj_set_size(panel_accel, 180, 100);
    lv_obj_set_style_bg_color(panel_accel, lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_set_style_border_width(panel_accel, 2, LV_PART_MAIN);
    lbl_accel = lv_label_create(panel_accel);
    char label_accel[64];
    snprintf(label_accel, sizeof(label_accel), "Accel:\n%.2f", accel_value);
    lv_label_set_text(lbl_accel, label_accel);
    lv_obj_center(lbl_accel);

    // Speed display
    lv_obj_t* panel_speed = lv_obj_create(bottom_zone);
    lv_obj_set_size(panel_speed, 180, 100);
    lv_obj_set_style_bg_color(panel_speed, lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_set_style_border_width(panel_speed, 2, LV_PART_MAIN);
    lbl_speed = lv_label_create(panel_speed);
    char label_speed[64];
    snprintf(label_speed, sizeof(label_speed), "Speed:\n%.2f", speed_value);
    lv_label_set_text(lbl_speed, label_speed);
    lv_obj_center(lbl_speed);

    // GPS display
    lv_obj_t* panel_gps = lv_obj_create(bottom_zone);
    lv_obj_set_size(panel_gps, 200, 100);
    lv_obj_set_style_bg_color(panel_gps, lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_set_style_border_width(panel_gps, 2, LV_PART_MAIN);
    lbl_gps = lv_label_create(panel_gps);
    char label_gps[128];
    snprintf(label_gps, sizeof(label_gps), "Lat:\n%.6f\nLon:\n%.6f", gps_lat, gps_long);
    lv_label_set_text(lbl_gps, label_gps);
    lv_obj_center(lbl_gps);

    // Record button
    btn_record_manual = lv_btn_create(bottom_zone);
    lv_obj_set_size(btn_record_manual, 180, 100); 
    lv_obj_t* lbl_record = lv_label_create(btn_record_manual);
    lv_label_set_text(lbl_record, "Record");
    lv_obj_center(lbl_record);
    lv_obj_add_event_cb(btn_record_manual, [](lv_event_t* e){

      recording = !recording;

      // Update button color
      lv_obj_set_style_bg_color(
          btn_record_manual,
          recording ? lv_color_hex(0x00FF00) : lv_color_hex(0xFF0000),
          LV_PART_MAIN
      );

      updateDigitalOutputs();

      if (recording) {
          Serial.println("[RTSA][MANUAL] Record ON → sending RUN START");
          sendRunStart();
      } else {
          Serial.println("[RTSA][MANUAL] Record OFF → sending RUN STOP");
          sendRunStop();
      }

  }, LV_EVENT_CLICKED, NULL);
    lv_obj_set_style_bg_color(btn_record_manual, lv_color_hex(0xFF0000), LV_PART_MAIN); 
}


void setupRemoteScreen() {
    remote_screen_obj = lv_obj_create(NULL);

    // --- Top zone ---
    lv_obj_t* top_zone = lv_obj_create(remote_screen_obj);
    lv_obj_set_size(top_zone, Display.width(), 80);
    lv_obj_align(top_zone, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_flex_flow(top_zone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(top_zone, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(top_zone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(top_zone, 0, 0);

    // Back button
    lv_obj_t* btn_back = lv_btn_create(top_zone);
    lv_obj_set_size(btn_back, 120, 50);
    lv_obj_t* lbl_back = lv_label_create(btn_back);
    lv_label_set_text(lbl_back, "Back");
    lv_obj_center(lbl_back);
    lv_obj_add_event_cb(btn_back, [](lv_event_t* e){
        recording = false;               
        lv_obj_set_style_bg_color(btn_record_remote, lv_color_hex(0xFF0000), LV_PART_MAIN); 
        back_to_mode_select_event(e);
    }, LV_EVENT_CLICKED, NULL);

    // Spacer
    lv_obj_t* spacer = lv_obj_create(top_zone);
    lv_obj_set_width(spacer, 20);
    lv_obj_set_style_bg_opa(spacer, LV_OPA_TRANSP, 0);

    // Mode label
    lv_obj_t* mode_label = lv_label_create(top_zone);
    lv_label_set_text(mode_label, "Current Mode:\nRemote");
    lv_obj_set_style_flex_grow(mode_label, 1, LV_PART_MAIN);
    lv_obj_set_style_text_align(mode_label, LV_TEXT_ALIGN_RIGHT, 0);

    // --- Bottom zone ---
    lv_obj_t* bottom_zone = lv_obj_create(remote_screen_obj);
    lv_obj_set_size(bottom_zone, Display.width(), Display.height() - 80);
    lv_obj_align(bottom_zone, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_flex_flow(bottom_zone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bottom_zone, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(bottom_zone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(bottom_zone, 0, 0);

    // Acceleration display
    lv_obj_t* panel_accel = lv_obj_create(bottom_zone);
    lv_obj_set_size(panel_accel, 180, 100);
    lv_obj_set_style_bg_color(panel_accel, lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_set_style_border_width(panel_accel, 2, LV_PART_MAIN);
    
    lbl_accel = lv_label_create(panel_accel);
    char label_accel[64];
    snprintf(label_accel, sizeof(label_accel), "Accel:\n%.2f", accel_value);
    lv_label_set_text(lbl_accel, label_accel);
    lv_obj_center(lbl_accel);

    // Speed display
    lv_obj_t* panel_speed = lv_obj_create(bottom_zone);
    lv_obj_set_size(panel_speed, 180, 100);
    lv_obj_set_style_bg_color(panel_speed, lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_set_style_border_width(panel_speed, 2, LV_PART_MAIN);

    lbl_speed = lv_label_create(panel_speed);
    char label_speed[64];
    snprintf(label_speed, sizeof(label_speed), "Speed:\n%.2f", speed_value);
    lv_label_set_text(lbl_speed, label_speed);
    lv_obj_center(lbl_speed);

    // GPS display
    lv_obj_t* panel_gps = lv_obj_create(bottom_zone);
    lv_obj_set_size(panel_gps, 200, 100);
    lv_obj_set_style_bg_color(panel_gps, lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_set_style_border_width(panel_gps, 2, LV_PART_MAIN);

    lbl_gps = lv_label_create(panel_gps);
    char label_gps[128];
    snprintf(label_gps, sizeof(label_gps), "Lat:\n%.6f\nLon:\n%.6f", gps_lat, gps_long);
    lv_label_set_text(lbl_gps, label_gps);
    lv_obj_center(lbl_gps);

    // Record button
    btn_record_remote = lv_btn_create(bottom_zone);
    lv_obj_set_size(btn_record_remote, 180, 100); 
    lv_obj_t* lbl_record = lv_label_create(btn_record_remote);
    lv_label_set_text(lbl_record, "Record");
    lv_obj_center(lbl_record);
    lv_obj_add_event_cb(btn_record_remote, [](lv_event_t* e){

      recording = !recording;

      // Update button color
      lv_obj_set_style_bg_color(
          btn_record_remote,
          recording ? lv_color_hex(0x00FF00) : lv_color_hex(0xFF0000),
          LV_PART_MAIN
      );

      updateDigitalOutputs();

      if (recording) {
          Serial.println("[RTSA][MANUAL] Record ON → sending RUN START");
          sendRunStart();
      } else {
          Serial.println("[RTSA][MANUAL] Record OFF → sending RUN STOP");
          sendRunStop();
      }

    }, LV_EVENT_CLICKED, NULL);

    lv_obj_set_style_bg_color(btn_record_remote, lv_color_hex(0xFF0000), LV_PART_MAIN); 
}

void setupAutonomousSetupScreen() {
    autonomous_setup_obj = lv_obj_create(NULL);

    // --- Top zone ---
    lv_obj_t* top_zone = lv_obj_create(autonomous_setup_obj);
    lv_obj_set_size(top_zone, Display.width(), 80);
    lv_obj_align(top_zone, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_flex_flow(top_zone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(top_zone, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(top_zone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(top_zone, 0, 0);

    // Back button
    lv_obj_t* btn_back = lv_btn_create(top_zone);
    lv_obj_set_size(btn_back, 120, 50);
    lv_obj_t* lbl_back = lv_label_create(btn_back);
    lv_label_set_text(lbl_back, "Back");
    lv_obj_center(lbl_back);
    lv_obj_add_event_cb(btn_back, [](lv_event_t* e){
        switchScreen(MODE_SELECT);  // Go back to mode select
    }, LV_EVENT_CLICKED, NULL);

    // Spacer
    lv_obj_t* spacer = lv_obj_create(top_zone);
    lv_obj_set_width(spacer, 20);
    lv_obj_set_style_bg_opa(spacer, LV_OPA_TRANSP, 0);

    // Mode label
    lv_obj_t* mode_label = lv_label_create(top_zone);
    lv_label_set_text(mode_label, "Current Mode:\nAutonomous Setup");
    lv_obj_set_style_flex_grow(mode_label, 1, LV_PART_MAIN);
    lv_obj_set_style_text_align(mode_label, LV_TEXT_ALIGN_RIGHT, 0);

    // --- Bottom zone ---
    lv_obj_t* bottom_zone = lv_obj_create(autonomous_setup_obj);
    lv_obj_set_size(bottom_zone, Display.width(), Display.height() - 80);
    lv_obj_align(bottom_zone, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_flex_flow(bottom_zone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bottom_zone, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(bottom_zone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(bottom_zone, 0, 0);

    // --- Buttons ---

    // Calibration button
    lv_obj_t* btn_calibration = lv_btn_create(bottom_zone);
    lv_obj_set_size(btn_calibration, 180, 100);
    lv_obj_t* lbl_calibration = lv_label_create(btn_calibration);
    lv_label_set_text(lbl_calibration, "Calibration");
    lv_obj_center(lbl_calibration);
    lv_obj_add_event_cb(btn_calibration, [](lv_event_t* e){
        switchScreen(AUTONOMOUS_CALIBRATION);
    }, LV_EVENT_CLICKED, NULL);

    // Set Laps button
    lv_obj_t* btn_setLaps = lv_btn_create(bottom_zone);
    lv_obj_set_size(btn_setLaps, 180, 100);
    lv_obj_t* lbl_setLaps = lv_label_create(btn_setLaps);
    lv_label_set_text(lbl_setLaps, "Set Laps");
    lv_obj_center(lbl_setLaps);
    lv_obj_add_event_cb(btn_setLaps, [](lv_event_t* e){
        switchScreen(AUTONOMOUS_SET_LAPS);
    }, LV_EVENT_CLICKED, NULL);

    // Set Distance button
    lv_obj_t* btn_setDistance = lv_btn_create(bottom_zone);
    lv_obj_set_size(btn_setDistance, 180, 100);
    lv_obj_t* lbl_setDistance = lv_label_create(btn_setDistance);
    lv_label_set_text(lbl_setDistance, "Set Distance");
    lv_obj_center(lbl_setDistance);
    lv_obj_add_event_cb(btn_setDistance, [](lv_event_t* e){
        switchScreen(AUTONOMOUS_SET_DISTANCE);
    }, LV_EVENT_CLICKED, NULL);
}

void setupAutonomousCalibration() {
    autonomous_calibration_obj = lv_obj_create(NULL);

    // ---------- Top Zone ----------
    lv_obj_t* topZone = lv_obj_create(autonomous_calibration_obj);
    lv_obj_set_size(topZone, Display.width(), 80);
    lv_obj_align(topZone, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_flex_flow(topZone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(topZone, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(topZone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(topZone, 0, 0);

    // Back Button
    lv_obj_t* backBtn = lv_btn_create(topZone);
    lv_obj_set_size(backBtn, 120, 50);
    lv_obj_t* backLabel = lv_label_create(backBtn);
    lv_label_set_text(backLabel, "Back");
    lv_obj_center(backLabel);
    lv_obj_add_event_cb(backBtn, [](lv_event_t* e){
        switchScreen(AUTONOMOUS_SETUP);
    }, LV_EVENT_CLICKED, nullptr);

    // Spacer (wider to push title to right)
    lv_obj_t* spacer = lv_obj_create(topZone);
    lv_obj_set_width(spacer, 300);  // increased width
    lv_obj_set_style_bg_opa(spacer, LV_OPA_TRANSP, 0);

    // Title (will now appear top-right)
    lv_obj_t* titleLabel = lv_label_create(topZone);
    lv_label_set_text(titleLabel, "Autonomous - Calibration");
    lv_obj_set_style_flex_grow(titleLabel, 1, 0);
    lv_obj_set_style_text_align(titleLabel, LV_TEXT_ALIGN_RIGHT, 0);  // align right

    // ---------- Bottom Zone ----------
    lv_obj_t *bottomZone = lv_obj_create(autonomous_calibration_obj);
    lv_obj_set_size(bottomZone, Display.width(), Display.height() - 80); // full width & more height
    lv_obj_align(bottomZone, LV_ALIGN_BOTTOM_MID, 0, 0);

    // Info label
    label_info = lv_label_create(bottomZone);
    lv_label_set_text(label_info, "Select Left or Right Bound to begin...");
    lv_obj_align(label_info, LV_ALIGN_TOP_MID, 0, 5);

    // Left Bound button
    lv_obj_t *btn_left = lv_btn_create(bottomZone);
    lv_obj_set_size(btn_left, 120, 60);
    lv_obj_align(btn_left, LV_ALIGN_LEFT_MID, 40, -20);
    lv_obj_t *lbl_left = lv_label_create(btn_left);
    lv_label_set_text(lbl_left, "Left Bound");
    lv_obj_center(lbl_left);

    // Left bound value label
    label_left_val = lv_label_create(bottomZone);
    lv_label_set_text_fmt(label_left_val, "Voltage: %.2f V", left_bound_voltage);
    lv_obj_align_to(label_left_val, btn_left, LV_ALIGN_OUT_BOTTOM_MID, 0, 5);

    // Right Bound button
    lv_obj_t *btn_right = lv_btn_create(bottomZone);
    lv_obj_set_size(btn_right, 120, 60);
    lv_obj_align(btn_right, LV_ALIGN_RIGHT_MID, -40, -20);
    lv_obj_t *lbl_right = lv_label_create(btn_right);
    lv_label_set_text(lbl_right, "Right Bound");
    lv_obj_center(lbl_right);

    // Right bound value label
    label_right_val = lv_label_create(bottomZone);
    lv_label_set_text_fmt(label_right_val, "Voltage: %.2f V", right_bound_voltage);
    lv_obj_align_to(label_right_val, btn_right, LV_ALIGN_OUT_BOTTOM_MID, 0, 5);

    // Confirm button
    btn_cali_confirm = lv_btn_create(bottomZone);
    lv_obj_set_size(btn_cali_confirm, 180, 50);
    lv_obj_align(btn_cali_confirm, LV_ALIGN_BOTTOM_MID, 0, -10);
    lv_obj_t *lbl_cali_confirm = lv_label_create(btn_cali_confirm);
    lv_label_set_text(lbl_cali_confirm, "Confirm");
    lv_obj_center(lbl_cali_confirm);
    lv_obj_set_style_bg_color(btn_cali_confirm, lv_color_hex(0xFF0000), LV_PART_MAIN);

    // ---- Event Handlers ----
    lv_obj_add_event_cb(btn_left, [](lv_event_t * e){
        setting_left = true;
        setting_right = false;
        lv_label_set_text(label_info, "Reading Left Bound Voltage...");
    }, LV_EVENT_CLICKED, NULL);

    lv_obj_add_event_cb(btn_right, [](lv_event_t * e){
        setting_right = true;
        setting_left = false;
        lv_label_set_text(label_info, "Reading Right Bound Voltage...");
    }, LV_EVENT_CLICKED, NULL);

    lv_obj_add_event_cb(btn_cali_confirm, [](lv_event_t * e){
        if (setting_left) {
            left_bound_voltage = current_voltage;
            lv_label_set_text_fmt(label_left_val, "Voltage: %.2f V", left_bound_voltage);
            lv_label_set_text(label_info, "Left Bound Saved!");
        } else if (setting_right) {
            right_bound_voltage = current_voltage;
            lv_label_set_text_fmt(label_right_val, "Voltage: %.2f V", right_bound_voltage);
            lv_label_set_text(label_info, "Right Bound Saved!");
        } else {
            lv_label_set_text(label_info, "Select a bound first!");
        }
        setting_left = setting_right = false;
    }, LV_EVENT_CLICKED, NULL);
}

void setupAutonomousDistance() {
    autonomous_set_distance_obj = lv_obj_create(NULL);

    // ---------- Top Zone ----------
    lv_obj_t* topZone = lv_obj_create(autonomous_set_distance_obj);
    lv_obj_set_size(topZone, Display.width(), 80);
    lv_obj_align(topZone, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_flex_flow(topZone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(topZone, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(topZone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(topZone, 0, 0);

    // Back Button
    lv_obj_t* backBtn = lv_btn_create(topZone);
    lv_obj_set_size(backBtn, 120, 50);
    lv_obj_t* backLabel = lv_label_create(backBtn);
    lv_label_set_text(backLabel, "Back");
    lv_obj_center(backLabel);
    lv_obj_add_event_cb(backBtn, [](lv_event_t* e){
        switchScreen(AUTONOMOUS_SETUP);
    }, LV_EVENT_CLICKED, nullptr);

    // Spacer (flexible)
    lv_obj_t* spacer = lv_obj_create(topZone);
    lv_obj_set_style_flex_grow(spacer, 1, 0);

    // Title
    lv_obj_t* titleLabel = lv_label_create(topZone);
    lv_label_set_text(titleLabel, "Autonomous - Set Distance");
    lv_obj_set_style_text_align(titleLabel, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_flex_grow(titleLabel, 1, 0);

    // ---------- Bottom Zone ----------
    lv_obj_t* bottomZone = lv_obj_create(autonomous_set_distance_obj);
    lv_obj_set_size(bottomZone, Display.width(), Display.height() - 80);
    lv_obj_align(bottomZone, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_flex_flow(bottomZone, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(bottomZone, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(bottomZone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(bottomZone, 0, 0);

    // ---------- Slider Zone ----------
    lv_obj_t* sliderZone = lv_obj_create(bottomZone);
    lv_obj_set_size(sliderZone, 400, 200);
    lv_obj_align(sliderZone, LV_ALIGN_CENTER, 0, -20);

    lbl_slider_value = lv_label_create(sliderZone);
    lv_label_set_text(lbl_slider_value, "Distance: 0.00 m");
    lv_obj_align(lbl_slider_value, LV_ALIGN_TOP_MID, 0, 10);

    slider_distance = lv_slider_create(sliderZone);
    lv_slider_set_range(slider_distance, 0, 100);
    lv_obj_set_size(slider_distance, 350, 20);
    lv_obj_align(slider_distance, LV_ALIGN_BOTTOM_MID, 0, -20);

    // Slider live update
    lv_obj_add_event_cb(slider_distance, [](lv_event_t* e) {
        lv_obj_t* slider = lv_event_get_target_obj(e);
        int32_t val = lv_slider_get_value(slider);
        set_distance = (float)val;

        char buf[32];
        snprintf(buf, sizeof(buf), "Distance: %.2f m", set_distance);
        lv_label_set_text(lbl_slider_value, buf);
    }, LV_EVENT_VALUE_CHANGED, nullptr);

    // ---------- Confirm Button ----------
    lv_obj_t* btn_confirm = lv_btn_create(bottomZone);
    lv_obj_set_size(btn_confirm, 180, 80);
    lv_obj_align(btn_confirm, LV_ALIGN_CENTER, 0, 10);
    lv_obj_t* lbl_confirm = lv_label_create(btn_confirm);
    lv_label_set_text(lbl_confirm, "Confirm");
    lv_obj_center(lbl_confirm);
    lv_obj_set_style_bg_color(btn_confirm, lv_color_hex(0xFF0000), LV_PART_MAIN);

    lv_obj_add_event_cb(btn_confirm, [](lv_event_t* e){
        current_distance = 0; // transfer slider value
        total_distance = set_distance;   // if total_distance should match

        // Switch to the running distance screen
        switchScreen(AUTONOMOUS_RUNNING_DIST);

        // Update labels on the running distance screen
        char buf_current[64];
        char buf_total[64];
        snprintf(buf_current, sizeof(buf_current), "Current Distance:\n%.2f m", current_distance);
        snprintf(buf_total, sizeof(buf_total), "Total Distance:\n%.2f m", total_distance);
        lv_label_set_text(lbl_current_distance, buf_current);
        lv_label_set_text(lbl_total_distance, buf_total);
        sendAutoStart();
    }, LV_EVENT_CLICKED, nullptr);
}
void setupAutonomousRunningDist() {
    autonomous_dist_obj = lv_obj_create(NULL);

    // ---------- Top Zone ----------
    lv_obj_t* topZone = lv_obj_create(autonomous_dist_obj);
    lv_obj_set_size(topZone, Display.width(), 80);
    lv_obj_align(topZone, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_flex_flow(topZone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(topZone, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(topZone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(topZone, 0, 0);

    // Back Button
    lv_obj_t* backBtn = lv_btn_create(topZone);
    lv_obj_set_size(backBtn, 120, 50);
    lv_obj_t* backLabel = lv_label_create(backBtn);
    lv_label_set_text(backLabel, "Back");
    lv_obj_center(backLabel);
    lv_obj_add_event_cb(backBtn, [](lv_event_t* e){
        lv_timer_t* t = lv_timer_create([](lv_timer_t* timer){
            switchScreen(AUTONOMOUS_SETUP);
            lv_timer_del(timer);
        }, 10, NULL);
    }, LV_EVENT_CLICKED, nullptr);

    // Spacer (flexible)
    lv_obj_t* spacer = lv_obj_create(topZone);
    lv_obj_set_style_flex_grow(spacer, 1, 0);

    // Title
    lv_obj_t* titleLabel = lv_label_create(topZone);
    lv_label_set_text(titleLabel, "Autonomous - Distance Mode");
    lv_obj_set_style_text_align(titleLabel, LV_TEXT_ALIGN_RIGHT, 0);

    // ---------- Bottom Zone ----------
    lv_obj_t *bottomZone = lv_obj_create(autonomous_dist_obj);
    lv_obj_set_size(bottomZone, Display.width(), Display.height() - 80);
    lv_obj_align(bottomZone, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_flex_flow(bottomZone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bottomZone, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(bottomZone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(bottomZone, 0, 0);

    // ---------- Current Distance Panel ----------
    lv_obj_t *panelCurrent = lv_obj_create(bottomZone);
    lv_obj_set_size(panelCurrent, 200, 120);
    lv_obj_set_style_bg_color(panelCurrent, lv_color_hex(0xE0E0E0), LV_PART_MAIN);
    lv_obj_set_style_border_width(panelCurrent, 2, LV_PART_MAIN);
    lv_obj_set_style_border_color(panelCurrent, lv_color_hex(0x888888), LV_PART_MAIN);

    lbl_current_distance = lv_label_create(panelCurrent);
    char buf_current[64];
    snprintf(buf_current, sizeof(buf_current), "Current Distance:\n%.2f m", current_distance);
    lv_label_set_text(lbl_current_distance, buf_current);
    lv_obj_center(lbl_current_distance);

    // ---------- Total Distance Panel ----------
    lv_obj_t *panelTotal = lv_obj_create(bottomZone);
    lv_obj_set_size(panelTotal, 200, 120);
    lv_obj_set_style_bg_color(panelTotal, lv_color_hex(0xE0E0E0), LV_PART_MAIN);
    lv_obj_set_style_border_width(panelTotal, 2, LV_PART_MAIN);
    lv_obj_set_style_border_color(panelTotal, lv_color_hex(0x888888), LV_PART_MAIN);

    lbl_total_distance = lv_label_create(panelTotal);
    char buf_total[64];
    snprintf(buf_total, sizeof(buf_total), "Total Distance:\n%.2f m", total_distance);
    lv_label_set_text(lbl_total_distance, buf_total);
    lv_obj_center(lbl_total_distance);
}


void setupAutonomousLaps() {
    autonomous_set_laps_obj = lv_obj_create(NULL);

    // Top Zone
    lv_obj_t* topZone = lv_obj_create(autonomous_set_laps_obj);
    lv_obj_set_size(topZone, Display.width(), 80);
    lv_obj_align(topZone, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_flex_flow(topZone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(topZone, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(topZone, LV_OPA_TRANSP, 0);

    // Back Button
    lv_obj_t* backBtn = lv_btn_create(topZone);
    lv_obj_set_size(backBtn, 120, 50);
    lv_obj_t* backLabel = lv_label_create(backBtn);
    lv_label_set_text(backLabel, "Back");
    lv_obj_center(backLabel);
    lv_obj_add_event_cb(backBtn, [](lv_event_t* e){
        switchScreen(AUTONOMOUS_SETUP);
    }, LV_EVENT_CLICKED, NULL);

    // Spacer + Title
    lv_obj_t* spacer = lv_obj_create(topZone);
    lv_obj_set_width(spacer, 300);
    lv_obj_set_style_bg_opa(spacer, LV_OPA_TRANSP, 0);

    lv_obj_t* titleLabel = lv_label_create(topZone);
    lv_label_set_text(titleLabel, "Autonomous - Set Laps");
    lv_obj_set_style_flex_grow(titleLabel, 1, 0);
    lv_obj_set_style_text_align(titleLabel, LV_TEXT_ALIGN_RIGHT, 0);

    // Bottom Zone
    lv_obj_t* bottomZone = lv_obj_create(autonomous_set_laps_obj);
    lv_obj_set_size(bottomZone, Display.width(), Display.height() - 80);
    lv_obj_align(bottomZone, LV_ALIGN_BOTTOM_MID, 0, 0);

    // Info Label
    lv_obj_t* infoLabel = lv_label_create(bottomZone);
    lv_label_set_text(infoLabel, "Select number of laps, then confirm");
    lv_obj_align(infoLabel, LV_ALIGN_TOP_MID, 0, 5);

    // Laps Display (specific to this screen)
    lv_obj_t* label_lap_count_setup = lv_label_create(bottomZone);
    lv_label_set_text_fmt(label_lap_count_setup, "%d Laps", total_laps);
    lv_obj_align(label_lap_count_setup, LV_ALIGN_CENTER, 0, -10);

    // Temp variable to mirror slider behavior
    set_laps = total_laps;

    // Decrease Button
    lv_obj_t* btn_decrease = lv_btn_create(bottomZone);
    lv_obj_set_size(btn_decrease, 80, 80);
    lv_obj_align(btn_decrease, LV_ALIGN_LEFT_MID, 40, -10);
    lv_obj_t* lbl_dec = lv_label_create(btn_decrease);
    lv_label_set_text(lbl_dec, "-");
    lv_obj_center(lbl_dec);
    lv_obj_add_event_cb(btn_decrease, [](lv_event_t* e){
        lv_obj_t* lbl = (lv_obj_t*)lv_event_get_user_data(e);
        if(set_laps > 1) set_laps--;
        lv_label_set_text_fmt(lbl, "%d Laps", set_laps);
    }, LV_EVENT_CLICKED, label_lap_count_setup);

    // Increase Button
    lv_obj_t* btn_increase = lv_btn_create(bottomZone);
    lv_obj_set_size(btn_increase, 80, 80);
    lv_obj_align(btn_increase, LV_ALIGN_RIGHT_MID, -40, -10);
    lv_obj_t* lbl_inc = lv_label_create(btn_increase);
    lv_label_set_text(lbl_inc, "+");
    lv_obj_center(lbl_inc);
    lv_obj_add_event_cb(btn_increase, [](lv_event_t* e){
        lv_obj_t* lbl = (lv_obj_t*)lv_event_get_user_data(e);
        set_laps++;
        lv_label_set_text_fmt(lbl, "%d Laps", set_laps);
    }, LV_EVENT_CLICKED, label_lap_count_setup);

    // Confirm Button
    lv_obj_t* btn_confirm_setup = lv_btn_create(bottomZone);
    lv_obj_set_size(btn_confirm_setup, 180, 50);
    lv_obj_align(btn_confirm_setup, LV_ALIGN_BOTTOM_MID, 0, -10);
    lv_obj_t* lbl_confirm = lv_label_create(btn_confirm_setup);
    lv_label_set_text(lbl_confirm, "Confirm");
    lv_obj_center(lbl_confirm);
    lv_obj_add_event_cb(btn_confirm_setup, [](lv_event_t* e){
        current_lap = 0;
        total_laps = set_laps;  // Transfer value from setup to running

        // Switch to running laps screen
        switchScreen(AUTONOMOUS_RUNNING_LAPS);

        // Update running screen labels
        lv_label_set_text_fmt(label_current_lap, "Current Lap:\n%d", current_lap);
        lv_label_set_text_fmt(label_total_laps, "Total Laps:\n%d", total_laps);
    }, LV_EVENT_CLICKED, nullptr);
}

void setupAutonomousRunningLaps() {
    autonomous_laps_obj = lv_obj_create(NULL);

    // ---------- Top Zone ----------
    lv_obj_t* topZone = lv_obj_create(autonomous_laps_obj);
    lv_obj_set_size(topZone, Display.width(), 80);
    lv_obj_align(topZone, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_flex_flow(topZone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(topZone, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(topZone, LV_OPA_TRANSP, 0);

    // Back Button
    lv_obj_t* backBtn = lv_btn_create(topZone);
    lv_obj_set_size(backBtn, 120, 50);
    lv_obj_t* backLabel = lv_label_create(backBtn);
    lv_label_set_text(backLabel, "Back");
    lv_obj_center(backLabel);
    lv_obj_add_event_cb(backBtn, [](lv_event_t* e){
        switchScreen(AUTONOMOUS_SETUP);
    }, LV_EVENT_CLICKED, NULL);

    // Spacer
    lv_obj_t* spacer = lv_obj_create(topZone);
    lv_obj_set_style_flex_grow(spacer, 1, 0);

    // Title
    lv_obj_t* titleLabel = lv_label_create(topZone);
    lv_label_set_text(titleLabel, "Autonomous - Running Laps");
    lv_obj_set_style_text_align(titleLabel, LV_TEXT_ALIGN_RIGHT, 0);

    // ---------- Bottom Zone ----------
    lv_obj_t* bottomZone = lv_obj_create(autonomous_laps_obj);
    lv_obj_set_size(bottomZone, Display.width(), Display.height() - 80);
    lv_obj_align(bottomZone, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_flex_flow(bottomZone, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(bottomZone, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(bottomZone, LV_OPA_TRANSP, 0);

    // Status label
    label_status = lv_label_create(bottomZone);
    lv_label_set_text(label_status, "Laps in progress...");
    lv_obj_set_style_text_align(label_status, LV_TEXT_ALIGN_CENTER, 0);

    // Laps Display Zone
    lv_obj_t* lapsZone = lv_obj_create(bottomZone);
    lv_obj_set_size(lapsZone, Display.width(), 100);
    lv_obj_set_flex_flow(lapsZone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(lapsZone, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(lapsZone, LV_OPA_TRANSP, 0);

    // Current Lap (global)
    label_current_lap = lv_label_create(lapsZone);
    lv_label_set_text_fmt(label_current_lap, "Current Lap:\n%d", current_lap);

    // Total Laps (global)
    label_total_laps = lv_label_create(lapsZone);
    lv_label_set_text_fmt(label_total_laps, "Total Laps:\n%d", total_laps);

}

void setupEstop() {
    // Create the E-Stop screen object
    estop_screen_obj = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(estop_screen_obj, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(estop_screen_obj, LV_OPA_COVER, 0);

    // ---------- Top Zone ----------
    lv_obj_t* top_zone = lv_obj_create(estop_screen_obj);
    lv_obj_set_size(top_zone, 480, 60);
    lv_obj_align(top_zone, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(top_zone, lv_color_hex(0xFF0000), 0); // Red to indicate emergency
    lv_obj_set_style_bg_opa(top_zone, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(top_zone, 0, 0);

    // Title
    lv_obj_t* title_label = lv_label_create(top_zone);
    lv_label_set_text(title_label, "EMERGENCY STOP");
    lv_obj_set_style_text_color(title_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(title_label, LV_ALIGN_CENTER, 0, 0);

    // ---------- Main Warning Zone ----------
    lv_obj_t* warning_zone = lv_obj_create(estop_screen_obj);
    lv_obj_set_size(warning_zone, 440, 200);
    lv_obj_align(warning_zone, LV_ALIGN_CENTER, 0, 20);
    lv_obj_set_style_bg_color(warning_zone, lv_color_hex(0x330000), 0);
    lv_obj_set_style_bg_opa(warning_zone, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(warning_zone, lv_color_hex(0xFF0000), 0);
    lv_obj_set_style_border_width(warning_zone, 4, 0);
    lv_obj_set_style_radius(warning_zone, 10, 0);

    lv_obj_t* warning_label = lv_label_create(warning_zone);
    lv_label_set_text(warning_label, 
        "!! EMERGENCY STOP ACTIVATED !!\n\n"
        "All systems halted.\n\n"
        "Please perform a complete power cycle\n"
        "to reset the cart safely.");
    lv_obj_set_style_text_align(warning_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(warning_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(warning_label, LV_ALIGN_CENTER, 0, 0);

}

void setupScreens() {
    Serial.println("Starting setupScreens()...");

    Serial.println("Setting up Mode Select Screen");
    setupModeSelectScreen();

    Serial.println("Setting up Manual Screen");
    setupManualScreen();

    Serial.println("Setting up Remote Screen");
    setupRemoteScreen();

    Serial.println("Setting up Autonomous Setup Screen");
    setupAutonomousSetupScreen();

    Serial.println("Setting up Autonomous Calibration Screen");
    setupAutonomousCalibration();

    Serial.println("Setting up Autonomous Distance Screen");
    setupAutonomousDistance();

    Serial.println("Setting up Autonomous Laps Screen");
    setupAutonomousLaps();

    Serial.println("Setting up Autonomous Running Distance Screen");
    setupAutonomousRunningDist();

    Serial.println("Setting up Autonomous Running Laps Screen");
    setupAutonomousRunningLaps();

    Serial.println("Setting up E-Stop Screen");
    setupEstop();

    Serial.println("Switching to default Mode Select Screen");
    switchScreen(MODE_SELECT);
    Serial.println("setupScreens() complete");
}


// Update Function
void updateDigitalOutputs() {
    int modeBits = 0;
    switch(selectedMode) {
        case MODE_MANUAL: modeBits = 0b01; break;      // pinMode0 = 1, pinMode1 = 0
        case MODE_REMOTE: modeBits = 0b10; break;      // pinMode0 = 0, pinMode1 = 1
        case MODE_AUTONOMOUS: modeBits = 0b11; break;  // pinMode0 = 1, pinMode1 = 1
        default: modeBits = 0b00; break;              // default both low
    }

    digitalWrite(pinMode0, modeBits & 0b01);       
    digitalWrite(pinMode1, (modeBits >> 1) & 0b01); 

    digitalWrite(pinRecording, recording ? HIGH : LOW);
    digitalWrite(pinCalibration, currentScreen == AUTONOMOUS_CALIBRATION ? HIGH : LOW);
}

void updateManualScreen() {
    if (lbl_accel) {
        char buf[64];
        snprintf(buf, sizeof(buf), "Accel:\n%.2f", accel_value);
        lv_label_set_text(lbl_accel, buf);
        lv_obj_center(lbl_accel);
    }

    if (lbl_speed) {
        char buf[64];
        snprintf(buf, sizeof(buf), "Speed:\n%.2f", speed_value);
        lv_label_set_text(lbl_speed, buf);
        lv_obj_center(lbl_speed);
    }

    if (lbl_gps) {
        char buf[128];
        snprintf(buf, sizeof(buf), "Lat:\n%.6f\nLon:\n%.6f", gps_lat, gps_long);
        lv_label_set_text(lbl_gps, buf);
        lv_obj_center(lbl_gps);
    }
}

void updateRemoteScreen() {
    if (lbl_accel) {
        char buf[64];
        snprintf(buf, sizeof(buf), "Accel:\n%.2f", accel_value);
        lv_label_set_text(lbl_accel, buf);
        lv_obj_center(lbl_accel);
    }

    if (lbl_speed) {
        char buf[64];
        snprintf(buf, sizeof(buf), "Speed:\n%.2f", speed_value);
        lv_label_set_text(lbl_speed, buf);
        lv_obj_center(lbl_speed);
    }

    if (lbl_gps) {
        char buf[128];
        snprintf(buf, sizeof(buf), "Lat:\n%.6f\nLon:\n%.6f", gps_lat, gps_long);
        lv_label_set_text(lbl_gps, buf);
        lv_obj_center(lbl_gps);
    }
}

void updateAutonomousRunningDist() {
    if (!lbl_current_distance || !lbl_total_distance) return; // safety check
    char buf_current[64];
    char buf_total[64];
    snprintf(buf_current, sizeof(buf_current), "Current Distance:\n%.2f m", current_distance);
    snprintf(buf_total, sizeof(buf_total), "Total Distance:\n%.2f m", total_distance);
    lv_label_set_text(lbl_current_distance, buf_current);
    lv_label_set_text(lbl_total_distance, buf_total);
}

void updateAutonomousRunningLaps() {
    if (!label_current_lap || !label_total_laps) return; // safety check
    char buf_current[64];
    char buf_total[64];
    snprintf(buf_current, sizeof(buf_current), "Current Lap:\n%d", current_lap);
    snprintf(buf_total, sizeof(buf_total), "Total Laps:\n%d", total_laps);
    lv_label_set_text(lbl_current_lap, buf_current);
    lv_label_set_text(lbl_total_laps, buf_total);
}

void updateIMU() {
    float ax, ay, az;
    if (IMU.accelerationAvailable()) {
        IMU.readAcceleration(ax, ay, az);

        accel_value = sqrt(ax*ax + ay*ay + az*az);

        float currentTime = millis() / 1000.0;
        float dt = currentTime - lastUpdateTime;
        lastUpdateTime = currentTime;

        velocityX += ax * dt;
        velocityY += ay * dt;
        velocityZ += az * dt;

        speed_value = sqrt(velocityX*velocityX + velocityY*velocityY + velocityZ*velocityZ);
    }
}

void updateAutonomousCalibration() {
    if (setting_left || setting_right) {
        int raw = analogRead(VOLTAGE_PIN);
        current_voltage = (raw / 1023.0) * 5.0;  // adjust for your ADC and reference voltage
        lv_label_set_text_fmt(label_info, "Current Voltage: %.2f V", current_voltage);
    }
}


void setupGUI() {
    delay(100);
    Display.begin();
    TouchDetector.begin();

    setupScreens();

    
    if (!IMU.begin()) {
        Serial.println("Failed to initialize IMU!");
    }
    lastUpdateTime = millis() / 1000.0;


    pinMode(pinMode0, OUTPUT);
    pinMode(pinMode1, OUTPUT);
    pinMode(pinRecording, OUTPUT);
    pinMode(pinCalibration, OUTPUT);

    updateDigitalOutputs();
}

void handleGUI() {
    if (estop == 1){
        selectedMode = NONE;
        switchScreen(ESTOP_SCREEN);
        lv_timer_handler(); 
        delay(100);    

    }else {
        static uint32_t last_ms = 0;
        uint32_t now = millis();
        if (now - last_ms > 5) {   
            lv_tick_inc(now - last_ms);
            last_ms = now;
        }

        //updateIMU();

        if (currentScreen == MANUAL) {
          //updateManualScreen();
          currentMode = MODE_MANUAL; 
        } else if (currentScreen == REMOTE){
          //updateRemoteScreen();
          currentMode = MODE_REMOTE; 
        } else if (currentScreen == AUTONOMOUS_RUNNING_DIST) {
          // updateAutonomousRunningDist();
          currentMode = MODE_AUTONOMOUS; 
        } else if (currentScreen == AUTONOMOUS_RUNNING_LAPS) {
          // updateAutonomousRunningLaps();
          currentMode = MODE_AUTONOMOUS; 
        }else if (currentScreen == AUTONOMOUS_CALIBRATION) {
            //updateAutonomousCalibration();
            currentMode = NONE;
        }else {
          currentMode = NONE;     
        }

        //updateDigitalOutputs();
        lv_timer_handler(); 
        delay(20);          
    }
}


// =======================================================
// --- Manual Code (from SmootherPedalToMotor.ino) ---
// =======================================================
//Measured input from pedal : 169 - 861 (let's have some overhead safety so make the top value 900)
  // stages
  // off    30%     375
  // low    35%              
  // high   35%     
  // off

void setupManual() {
  Serial.println("ENTERING MANUAL");
  
  Serial1.write(noDrive);
  setActuatorTarget(actBrakeDisengage);

  digitalWrite(clutchPin, LOW); //CLUTCH OFF
  digitalWrite(greenLight, LOW);
  digitalWrite(redLight, LOW);
  digitalWrite(hornPin, LOW);

  delay(2000);
  Serial.println("MANUAL ONLINE");
}

//CHECKING STAGES
/**
* MANUALMODE: Updates target drive based on recorded pedal value (off, medium, high) TOPIC: targetDrive Updates TYPE: Target
* @param {number} pedalVal - Current voltage input from the pedal (main numerical input)
* @returns {number} targetDrive - Target drive speed of the kart (off, medium, high)
* @note NEEDS TO BE CHANGED TO OFF, MEDIUM, HIGH
*/
int Manual_CheckDesiredDrive(int PEDAL_VAL){ //should be targetDrive
  int DESIRED_DRIVE;

  if(PEDAL_VAL < 376){
    DESIRED_DRIVE = noDrive;       //off
  }else if(PEDAL_VAL < 800){
    DESIRED_DRIVE = midDrive;      //mid
  }else if(PEDAL_VAL < 1024){
    DESIRED_DRIVE = highDrive;      //high
  }else{
    DESIRED_DRIVE = noDrive;       //off
  }

  return DESIRED_DRIVE;
}

/**
* MANUALMODE: Updates current drive speed based on target TOPIC: currentDrive Updates TYPE: Current
* @param {number} currentDrive - The current drive speed of the kart
* @param {number} targetDrive - The target (wanted) drive speed of the kart
* @returns {int} Increment/decrement currDrive speed with driveStepSize
* @returns {void} Drives forwards at the given drive speed // Should be moved to its own function/area
*/
int Manual_UpdateCurrentDrive(){
    //RAMP UP OR DOWN
  if(manualCurrentDrive  < manualDesiredDrive ){
      manualCurrentDrive  = manualCurrentDrive  + driveStepSize;
  } else if (manualCurrentDrive  > manualDesiredDrive ){
      manualCurrentDrive  = manualCurrentDrive  - driveStepSize;
  } else if (manualCurrentDrive  == manualDesiredDrive){
      //Do Nothing
  } else {
    
  }
  driveForward(manualCurrentDrive);
  delay(rampDelay);
}


void handleManual() {
  potPos = analogRead(A1);
  updateCurrentHeading();
  int pedalVal = analogRead(A0);  //163-863
  manualDesiredDrive = Manual_CheckDesiredDrive(pedalVal);
  Manual_UpdateCurrentDrive();

  Serial.println(pedalVal);
  Serial.println(potPos);
  Serial.println(currHeading);

}

// --- Remote Code (from RC_IMPLEMENTATION_REV_f.ino) ---
void setupRemote() {
  Serial.println("ENTERING REMOTE");
  currTurnSpeed = 0;

  digitalWrite(sDirPin, currTurnDir);
  analogWrite(sPwmPin, currTurnSpeed);
  Serial1.write(noDrive);
  setActuatorTarget(actBrakeDisengage);

  digitalWrite(clutchPin, HIGH); //CLUTCH ON
  digitalWrite(greenLight, HIGH);
  digitalWrite(redLight, LOW);
  delay(2000);
  Serial.println("REMOTE ONLINE");

  digitalWrite(hornPin, HIGH);
  delay(250);
  digitalWrite(hornPin, LOW);
  delay(250);
  digitalWrite(hornPin, HIGH);
  delay(250);
  digitalWrite(hornPin, LOW);

}

void handleRemote() {
  //VARIABLES
  eStop = pulseIn(2, HIGH);
  steering = pulseIn(3, HIGH);
  throttle = pulseIn(4, HIGH);
  remoteDesiredDrive = checkTargetDrive(throttle, remoteCurrentDrive); //Should be under "DRIVING"
  potPos = analogRead(A1);
  currTime = millis();

  //CHECK ESTOP CONDITIONS
  checkEStop(eStop, throttle);
  checkSignal(throttle);

  //STEERING
  updateCurrentHeading(); 
  updateTargetHeading();
  updateTargetTurnDir(); 
  updateTargetTurnSpeed();
  updateCurrentTurnDir();
  updateCurrentTurnSpeed();

  //DRIVING
  updateCurrentDrive(remoteCurrentDrive, remoteDesiredDrive, isShutdown);

  //UPDATE MOTORS
  updateMotors();

  //SYSTEM PRINT
  if(sysPrintUpdateCount == 25){
    //INPUTS
    Serial.println("INPUTS");
    Serial.print("E STOP "); Serial.println(eStop);
    Serial.print("Steering "); Serial.println(steering);
    Serial.print("Throttle "); Serial.println(throttle);
    Serial.println("--------------");

    //DRIVING
    Serial.println("DRIVING");
    Serial.print("Current Drive "); Serial.println(remoteCurrentDrive);
    Serial.println("--------------");

    //STEERING
    Serial.println("STEERING");
    Serial.print("POT POS "); Serial.println(potPos);
    Serial.print("Current Turn Speed "); Serial.println(currTurnSpeed);
    Serial.print("Current Turn Dir "); Serial.println(currTurnDir);
    Serial.print("Current Heading "); Serial.println(currHeading);
    Serial.print("Target Turn Speed "); Serial.println(targTurnSpeed);
    Serial.print("Target Turn Dir "); Serial.println(targTurnDir);
    Serial.print("Target Heading "); Serial.println(targHeading);
    Serial.println("--------------");;
    sysPrintUpdateCount = 0;
  }
  sysPrintUpdateCount++;

}

/////////////// SAFETY ///////////////

void checkEStop(unsigned long ESTOP, unsigned long THROTTLE){
  if((ESTOP > 1500) || (ESTOP == 0) || (THROTTLE < 10)){
    Serial.print("ESTOP "); Serial.println(THROTTLE);
    //ERROR = "checkEStop";
    isShutdown = true;
    switchScreen(ESTOP_SCREEN);
    lv_timer_handler();
    eStopProtocol();
  } else {
    isShutdown = false;
  }
}

void checkSignal(unsigned long THROTTLE){
  if(THROTTLE < noSigCeil){
    Serial.print("SIGNAL "); Serial.println(THROTTLE);
    isNoSignal = true;
    checkTimeout();
  }else{
    isNoSignal = false;
    prevHit = currTime;
  }
}

void checkTimeout(){
  if(currTime - prevHit > timeoutDurationMs){
    //ERROR = "RC TIMED OUT";
    eStopProtocol();
  }
}

void checkThrottle(){
    unsigned long THROTTLE = pulseIn(2, HIGH);
  while(THROTTLE > noDriveCeil){
    Serial.println("WARNING, THROTTLE HIGH");
    Serial.println(THROTTLE);
    delay(1000);
    THROTTLE = pulseIn(2, HIGH);
  }
}

/////////////// DRIVING MOTOR ///////////////

//DRIVES THE DRIVING MOTOR, ALSO CHECKS FOR SHUTDOWN CONDITION
/**
* REMOTEMODE: Updates current drive speed based on target TOPIC: currentDrive Updates TYPE: Current
* @param {boolean} shutdown - Whether signal has been lost @see {@link checkTargetDrive}
* @param {number} currentDrive - The current drive speed of the kart
* @param {number} targetDrive - THe target (wanted) drive speed of the kart
* @returns {void} Increment/decrement currDrive speed with driveStepSize // Should be an int return (probably)
*/
void updateCurrentDrive(int CURRENT_DRIVE, int DESIRED_DRIVE, bool ISSHUTDOWN){ //DESIRED_DRIVE should be targetDrive
  //ESTOP CONDITION
  if(!ISSHUTDOWN){
    //RAMP UP OR DOWN
    if(CURRENT_DRIVE < DESIRED_DRIVE){
        remoteCurrentDrive = remoteCurrentDrive + driveStepSize;
    } else if (CURRENT_DRIVE > DESIRED_DRIVE){
        remoteCurrentDrive = remoteCurrentDrive - driveStepSize;
    } else if (CURRENT_DRIVE == DESIRED_DRIVE){
        //Do Nothing
    }
  }else{
    eStopProtocol();
  }

}

//THROTTLE SPEEDS
//NO THROTTLE       (< 1100)
//LOW SPEED     (1101 < x < 1300)
//MID SPEED     (1301 < x < 1700)
//HIGH SPEED    (1701 < x < 1900)
//ESTOP MALSPEED    (> 1900)
/**
 * REMOTEMODE: Updates the target drive topic (off, low, medium, high) TOPIC: targetDrive Updates TYPE: Target
 * @param {boolean} signal - Whether signal has been received recently from remote
 * @param {number} throttle - Throttle number received from remote (main numerical input)
 * @param {number} currentDrive - Current (actual) drive speed of the kart
 * @returns {int} desiredDrive - Target drive speed of the kart (off, low, medium, high)
 */ 
int checkTargetDrive(unsigned long THROTTLE, int CURRENT_DRIVE){ //should be "updateTargetDrive"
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
    //ERROR = "checkDesiredDrive :: Throttle Too High";
    isShutdown = true;
    eStopProtocol();
  }

  return DESIRED_DRIVE;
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

/////////////// STEERING MOTOR ///////////////

int medianPot(int potPin){
  int N = 5;
  int middleN = (N-1) / 2;
  int v[N];

  for(int i = 0; i < N; i++){
    v[i] = analogRead(potPin);
  }

  for (int i = 0; i < (N-1); i++) {
    for (int j = i + 1; j < N; j++) {
      if (v[j] < v[i]) {
        int t = v[i];
        v[i] = v[j];
        v[j] = t;
      }
    }
  }

  return v[middleN];
}

int avgOfMedians(int potPin){

  int N = 5;
  int sum = 0;
  int avg = 0;

  for(int i = 0; i < N; i++){
    sum += medianPot(potPin);
  }

  avg = sum / N;

  return avg;
}

void updateCurrentHeading(){
  //potPos = avgOfMedians(A1);
  currHeading = (int)((potPos - potCenter) / potStepSize);  //returns the step of current heading
}

/**
 * REMOTEMODE: Updates the heading topic from left to right TOPIC: targetHeading Updates TYPE: Target
 * @param {number} updatedSteer - The updated steering target (left/right) from RC controller
 * @returns {void} Updates targHeading to left/right based on potentiometer reading
 */ 
void updateTargetHeading(){
  int updatedSteer = steering;

  if(steering > steerMaxLeft){
    updatedSteer = steerMaxLeft;
  } else if(steering < steerMaxRight){
    updatedSteer = steerMaxRight;
  }

  targHeading = (int)((updatedSteer - steerCenter) / steerDZRadius);  //returns the step of target heading
}

/**
 * REMOTEMODE: Changes the wheel direction based on the steer topic TOPIC: targetTurnDir Updates TYPE: Target
 * @param {number} currHeading - Current direction read from potentiometer
 * @param {number} targHeading - "Wanted" direction of steering wheel
 * @returns {void} Updates targTurnDir to left/right based on target heading
 */
void updateTargetTurnDir(){
  int heading_diff = currHeading - targHeading;

  if(currHeading > targHeading){
    targTurnDir = HIGH;     //RIGHT
  } else {
    targTurnDir = LOW;    //LEFT
  }

}

/**
* REMOTEMODE: Modifies turn speed based on heading topic TOPIC: targetTurnSpeed Updates TYPE: Target
* @param {number} currHeading - Current direction of steering wheel read from potentiometer
* @param {number} targHeading - "Wanted" direction of steering wheel
* @param {number} potPos - Current reading from potentiometer (raw)
* @param {bool} targTurnDir - Target turn direction (LEFT/RIGHT)
* @param {bool} currTurnDir - Current turn direction (LEFT/RIGHT)
* @param {number} currTurnSpeed - Current speed of the system recorded by the controller
* @returns {int} Updates turn speed to slow, max or none
*/
void updateTargetTurnSpeed(){
  //Main Logic
  int heading_diff = currHeading - targHeading;

  if(currHeading == targHeading){
    targTurnSpeed = noTurnSpeed;
  } else if (targHeading > currHeading){
    targTurnSpeed = slowTurnSpeed;
    if(heading_diff < (fastStepThresh * -1)){
      targTurnSpeed = maxTurnSpeed;
    }
  } else if (targHeading < currHeading) {
    targTurnSpeed = slowTurnSpeed;
    if(heading_diff > fastStepThresh){
      targTurnSpeed = maxTurnSpeed;
    }
  }

  //Conflicts
  //Conflict 1
  if((targTurnDir != currTurnDir) && (currTurnSpeed > 0)){
    targTurnSpeed = 0;
  }

  //Conflict 2&3
  if((targTurnDir == LOW) && (potPos >= potLeftThreshold)){                    //If I want to turn left but I've reached the threshold
    targTurnSpeed = 0;            //Stop
    Serial.println("LEFT LIMIT");
  } else if((targTurnDir == HIGH) && (potPos <= potRightThreshold)){             //If I want to turn right but I've reached the threshold
    targTurnSpeed = 0;            //Stop
    Serial.println("RIGHT LIMIT");
  }

}

/**
 * REMOTEMODE: Updates current "turn direction pin" based on target TOPIC: currentTurnDir Updates TYPE: Current
 * @param {bool} targetTurnDir - Target direction (left/right) to turn
 * @param {bool} currentTurnDir - Current direction (left/right) to turn
 * @param {number} currTurnSpeed - Current speed that wheel is changing direction
 * @returns {bool} currentTurnDir of vehicle
 */
void updateCurrentTurnDir(){
  //If the motor is now stopped and I want to go either left or right, set direction pin
  if(currTurnSpeed == 0){
    if(targTurnDir == LOW){
      currTurnDir = LOW;   //Turn Left
    } else if(targTurnDir == HIGH){
      currTurnDir = HIGH;  //Turn Right
    }
  }
}

/**
* REMOTEMODE: Updates current turn speed based on target TOPIC: currentTurnSpeed Updates TYPE: Current
* @param {number} currTurnSpeed - Current turn speed
* @param {number} targTurnSpeed - Target turn speed (none, slow, max)
* @returns {void} Increment/decrement currTurnSpeed with turnStepSize (prevents too high)
*/
void updateCurrentTurnSpeed(){
  switch(targTurnSpeed){
    case noTurnSpeed:
      if(currTurnSpeed > 0){
        currTurnSpeed = currTurnSpeed - turnStepSize;
      }else{
        currTurnSpeed = 0;
      }
      break;
    case slowTurnSpeed:
      if(currTurnSpeed < slowTurnSpeed){
        currTurnSpeed = currTurnSpeed + turnStepSize;
      }else{
        currTurnSpeed = slowTurnSpeed;
      }
      break;
    case maxTurnSpeed:
      if(currTurnSpeed < maxTurnSpeed){
        currTurnSpeed = currTurnSpeed + turnStepSize;
      }else{
        currTurnSpeed = maxTurnSpeed;
      }
      break;
    default:
      currTurnSpeed = currTurnSpeed - turnStepSize;
      break;
  }
}

/////////////// BOTH MOTORS ///////////////

void updateMotors(){
  analogWrite(sPwmPin, currTurnSpeed);
  digitalWrite(sDirPin, currTurnDir);
  driveForward(remoteCurrentDrive);
  delay(rampDelay);
}

/////////////// ESTOP PROTOCOL ///////////////
void setActuatorTarget(uint16_t target)
{
  if (target > 4095) target = 4095;
  uint8_t cmd[5];
  cmd[0] = 0xAA;            // Start byte
  cmd[1] = DEVICE_NUMBER;   // Device number
  cmd[2] = 0x40;   // lower 5 bits into command
  cmd[3] = target & 0x1F;
  cmd[4] = (target >> 5) & 0x7F;     // higher 7 bits
  Serial2.write(cmd, 5);
  Serial2.flush();

  Serial.print("Target: ");
  Serial.println(target);
}

void eStopProtocol(){
  setActuatorTarget(actBrakeEngage);
  while((remoteCurrentDrive > noDrive) || (currTurnSpeed > 0)){
    
    //DRIVING
    if(remoteCurrentDrive > noDrive){
      remoteCurrentDrive = remoteCurrentDrive - driveStepSize;
      driveForward(remoteCurrentDrive);
    }

    //STEERING
    if(currTurnSpeed > 0){
      currTurnSpeed = currTurnSpeed - turnStepSize;
      analogWrite(sPwmPin, currTurnSpeed);  //speed(0-255): PWM (currentSpeed -> targetSpeed)
    }

    delay(rampDelay);
  }
  lockedLoop();
}

void lockedLoop(){
  while(true){
    Serial.println("LOCKED LOOP");
    digitalWrite(greenLight, HIGH);
    digitalWrite(redLight, LOW);
    delay(2000);
    digitalWrite(greenLight, LOW);
    digitalWrite(redLight, HIGH);
    delay(2000);
  }
}

bool rtsa_ethInit() {
  SPI.begin();
  delay(250);    // Allow W5500 time to wake up before init
  Ethernet.init(10);
  delay(100);

  Ethernet.begin(RTSA_ETH_MAC, RTSA_LOCAL_IP, RTSA_DNS, RTSA_GATEWAY, RTSA_SUBNET);
  delay(200);
  RTSA_Udp.begin(RTSA_UDP_PORT_AUTO_CMD); 
  Serial.print("[NET] IP: ");
  Serial.println(Ethernet.localIP());
  Serial.print("[NET] UDP listening on: ");
  Serial.println(RTSA_UDP_PORT_AUTO_CMD);
  Serial.print("HW STATUS: ");
  Serial.println(Ethernet.hardwareStatus());
  Serial.print("LINK STATUS: ");
  Serial.println(Ethernet.linkStatus());


  return true;
}

static inline void rtsa_sendUdp(const IPAddress& ip, uint16_t port, const char* msg) {
  String sig = String(ip[3]) + ":" + String(port) + ":" + msg;
  uint32_t now = millis();
  if (sig == rtsa_lastMsgSig && (now - rtsa_lastSendMs) < RTSA_MIN_RESEND_INTERVAL_MS) return;
  rtsa_lastMsgSig = sig; rtsa_lastSendMs = now;
  RTSA_Udp.beginPacket(ip, port);
  RTSA_Udp.write((const uint8_t*)msg, strlen(msg));
  RTSA_Udp.endPacket();
}

static inline void rtsa_sendRunToAll(const char* msg) {
  rtsa_sendUdp(RTSA_NODE_MANAGER,    RTSA_UDP_PORT_RUN, msg);
  rtsa_sendUdp(RTSA_NODE_IMAGE_PROC, RTSA_UDP_PORT_RUN, msg);
  rtsa_sendUdp(RTSA_NODE_DATABASE,   RTSA_UDP_PORT_RUN, msg);
  rtsa_sendUdp(RTSA_NODE_WINDOWS,    RTSA_UDP_PORT_RUN, msg);
}
static inline void rtsa_sendShutdownToAll(const char* msg) {
  rtsa_sendUdp(RTSA_NODE_MANAGER,    RTSA_UDP_PORT_SHUTDOWN, msg);
  rtsa_sendUdp(RTSA_NODE_IMAGE_PROC, RTSA_UDP_PORT_SHUTDOWN, msg);
  rtsa_sendUdp(RTSA_NODE_DATABASE,   RTSA_UDP_PORT_SHUTDOWN, msg);
  rtsa_sendUdp(RTSA_NODE_WINDOWS,    RTSA_UDP_PORT_SHUTDOWN, msg);
}

static inline void rtsa_sendAutoToAll(const char* msg) {
  rtsa_sendUdp(RTSA_NODE_MANAGER,    RTSA_UDP_PORT_RUN, msg);
  rtsa_sendUdp(RTSA_NODE_IMAGE_PROC, RTSA_UDP_PORT_RUN, msg);
  rtsa_sendUdp(RTSA_NODE_DATABASE,   RTSA_UDP_PORT_RUN, msg);
  rtsa_sendUdp(RTSA_NODE_WINDOWS,    RTSA_UDP_PORT_RUN, msg);
}

void sendRunStart()  { rtsa_sendRunToAll(RTSA_RUN_START_TOKEN); }
void sendRunStop()   { rtsa_sendRunToAll(RTSA_RUN_STOP_TOKEN); }
void sendShutdown()  { rtsa_sendShutdownToAll(RTSA_SHUTDOWN_TOKEN); }
void sendAutoStart()  { rtsa_sendAutoToAll(RTSA_AUTO_START_TOKEN); }

static inline uint32_t rtsa_epoch() { return millis() / 1000u; }

static inline uint8_t rtsa_driveFromPwm(int pwmVal) {
  if (pwmVal > 95) return 1;
  if (pwmVal < 85) return 2;
  return 0;
}

void rtsa_fillPacket(RtsaDataPacket& pkt) {
  pkt.magic       = 0x52545341u; // 'RTSA'
  pkt.seq         = rtsa_seq++;
  pkt.epoch       = rtsa_epoch();
  pkt.mode        = (uint8_t)currentMode; // uses your SelectedMode
  pkt.speed       = rtsa_cur_speed;
  pkt.drive_enum  = rtsa_cur_drive;
  pkt.heading_pot = rtsa_cur_heading;
  pkt.target      = rtsa_cur_target;
}

void rtsa_sendDataAll(const RtsaDataPacket& pkt) {
  const uint8_t* p = reinterpret_cast<const uint8_t*>(&pkt);
  const size_t   n = sizeof(RtsaDataPacket);
  auto sendOne = [&](const IPAddress& ip){
    RTSA_Udp.beginPacket(ip, RTSA_UDP_PORT_DATA);
    RTSA_Udp.write(p, n);
    RTSA_Udp.endPacket();
  };
  sendOne(RTSA_NODE_DATABASE);
  //sendOne(RTSA_NODE_WINDOWS);
}

bool rtsa_receiveAutoCmd() {
  int packetSize = RTSA_Udp.parsePacket();

  if (packetSize == 0) {
    // No packet this loop
    return false;
  }

  if (packetSize < (int)sizeof(RtsaAutoCmdPacket)) {
    Serial.println("[AUTO] Packet too small, ignoring.");
    return false;
  }

  RtsaAutoCmdPacket cmd;
  int bytesRead = RTSA_Udp.read((uint8_t*)&cmd, sizeof(RtsaAutoCmdPacket));

  if (cmd.magic != RTSA_AUTO_MAGIC) {
    Serial.println("[AUTO] Invalid magic, ignoring packet.");
    return false;
  }

  auto_target_speed    = cmd.target_speed;
  auto_target_heading  = cmd.target_heading;
  auto_last_receive_ms = millis();
  auto_cmd_valid       = true;

  Serial.println("cmd: ");
  Serial.println(auto_target_speed);
  Serial.println(auto_target_heading);
  

  return true;
}

void rtsa_checkAutoFailsafe() {

  // If no valid command has ever been received → don't start failsafe yet

  uint32_t now = millis();

  if (now - auto_last_receive_ms > RTSA_AUTO_TIMEOUT_MS) {

    if (!auto_estop_triggered) {
      Serial.println("[AUTO][FAILSAFE] No commands for 5 seconds → E-STOP ACTIVE!");
    }

    auto_estop_triggered = true;

    auto_target_speed = 0;  // 0 = STOP
    auto_target_heading = map(currHeading, -35, 35, -30, 30);


    estop = 1;
  }
}

int rtsa_autoSpeedToDrivePWM(uint8_t tier) {
  switch (tier) {
    case 0: return noDrive;   // OFF
    case 1: return lowDrive;  // LOW
    case 2: return midDrive;  // MED
    case 3: return highDrive; // HIGH
    default: return noDrive;  // safety fallback
  }
}

int rtsa_autoHeadingToSteps(int8_t headingSteps) {
    if (headingSteps > 30)  headingSteps = 30;
    if (headingSteps < -30) headingSteps = -30;
    return headingSteps;
}


void auto_updateCurrentDrive(int CURRENT_DRIVE, int DESIRED_DRIVE) {

  if (auto_estop_triggered || isShutdown) {
    autoCurrentDrive = noDrive;  
    return;
  }

  if (CURRENT_DRIVE < DESIRED_DRIVE) {
      autoCurrentDrive = CURRENT_DRIVE + driveStepSize;    
  } 
  else if (CURRENT_DRIVE > DESIRED_DRIVE) {
      autoCurrentDrive = CURRENT_DRIVE - driveStepSize;   
  } 
  else {
      // equal → no change
  }
}

void auto_updateCurrentHeading() {
  auto_currHeading = (int)((auto_potPos - potCenter) / potStepSize);
}

/**
 * AUTOMODE: Updates the heading topic from left to right TOPIC: targetHeading Updates TYPE: Target
 * @see {@link rtsa_autoHeadingToSteps}
 * @param {number} auto_target_heading - The current steering target (left/right)
 * @returns {void} Updates auto_targHeading to 30 or -30 (unsure if left or right) based on what it is currently
 */ 
void auto_updateTargetHeading() {
    auto_targHeading = rtsa_autoHeadingToSteps(auto_target_heading);
}


void auto_updateTargetTurnDir() {
  if(auto_currHeading > auto_targHeading){
    auto_targTurnDir = HIGH;
  } else {
    auto_targTurnDir = LOW;
  }
}

void auto_updateTargetTurnSpeed() {
  int heading_diff = auto_currHeading - auto_targHeading;

  if(auto_currHeading == auto_targHeading){
    auto_targTurnSpeed = noTurnSpeed;
  } 
  else if (auto_targHeading > auto_currHeading) {
    auto_targTurnSpeed = slowTurnSpeed;
    if(heading_diff < (fastStepThresh * -1)) {
      auto_targTurnSpeed = maxTurnSpeed;
    }
  } 
  else if (auto_targHeading < auto_currHeading) {
    auto_targTurnSpeed = slowTurnSpeed;
    if(heading_diff > fastStepThresh){
      auto_targTurnSpeed = maxTurnSpeed;
    }
  }

  if((auto_targTurnDir == LOW) && (auto_potPos >= potLeftThreshold)){
    auto_targTurnSpeed = 0;
  } 
  else if((auto_targTurnDir == HIGH) && (auto_potPos <= potRightThreshold)){
    auto_targTurnSpeed = 0;
  }
}

void auto_updateCurrentTurnDir() {
  if(auto_currTurnSpeed == 0){
    auto_currTurnDir = auto_targTurnDir;
  }
}

void auto_updateCurrentTurnSpeed() {
  switch(auto_targTurnSpeed){
    case noTurnSpeed:
      if(auto_currTurnSpeed > 0){
        auto_currTurnSpeed -= turnStepSize;
      } else {
        auto_currTurnSpeed = 0;
      }
      break;

    case slowTurnSpeed:
      if(auto_currTurnSpeed < slowTurnSpeed){
        auto_currTurnSpeed += turnStepSize;
      } else {
        auto_currTurnSpeed = slowTurnSpeed;
      }
      break;

    case maxTurnSpeed:
      if(auto_currTurnSpeed < maxTurnSpeed){
        auto_currTurnSpeed += turnStepSize;
      } else {
        auto_currTurnSpeed = maxTurnSpeed;
      }
      break;

    default:
      auto_currTurnSpeed -= turnStepSize;
      break;
  }
}

void auto_updateMotors() {
  analogWrite(sPwmPin, auto_currTurnSpeed);
  digitalWrite(sDirPin, auto_currTurnDir);
  driveForward(autoCurrentDrive);
  delay(rampDelay);
}

void checkAutoEStop(unsigned long estopPulse) {
    // Use only the real estop PWM
    if (estopPulse > 1500) {  
        Serial.println("[AUTO] ESTOP TRIGGERED");
        isShutdown = true;
    } else {
        isShutdown = false;
    }
}


void handleAuto() {
  rtsa_receiveAutoCmd();

  // Only print once per event, not every loop
  static bool lastAutoCmdValid = true;
  if (!auto_cmd_valid) {
    if (lastAutoCmdValid) {
      Serial.println("[AUTO] No valid autonomous command yet.");
      lastAutoCmdValid = false;
    }
    return;
  } else {
    lastAutoCmdValid = true;
  }

  rtsa_checkAutoFailsafe();

  // --- Non-blocking E-Stop check using interrupt ---
  static bool lastShutdown = false;
  if (estopTriggered) {
    isShutdown = true;
    if (!lastShutdown) {
      Serial.println("[AUTO] ESTOP TRIGGERED");
      lastShutdown = true;
    }
    // Immediately set actuators to safe state here if needed
    return;
  } else {
    lastShutdown = false;
  }

  //int autoDesiredDrive = rtsa_autoSpeedToDrivePWM(auto_target_speed);
  int autoDesiredDrive = auto_target_speed;
  auto_potPos = analogRead(A1);

  // Steering pipeline
  auto_updateCurrentHeading();     // reads pot → auto_currHeading
  auto_updateTargetHeading();      // FIXED: computes auto_targHeading
  auto_updateTargetTurnDir();
  auto_updateTargetTurnSpeed();
  auto_updateCurrentTurnDir();
  auto_updateCurrentTurnSpeed();

  // Drive ramp
  auto_updateCurrentDrive(autoCurrentDrive, autoDesiredDrive);

  auto_updateMotors();
}


void telemetry_tick() {
    if (!recording) return;

    uint32_t now = millis();
    if (now - rtsa_lastDataMs < RTSA_DATA_INTERVAL_MS) return;
    rtsa_lastDataMs = now;

    telemetry_ready = true;
}


void setupMainMenu(){
  Serial1.write(noDrive);
  digitalWrite(10, HIGH);

  digitalWrite(sDirPin, currTurnDir);
  analogWrite(sPwmPin, 0);

  digitalWrite(clutchPin, LOW); //CLUTCH OFF
  digitalWrite(greenLight, LOW);
  digitalWrite(redLight, LOW);
  digitalWrite(hornPin, LOW);

  setActuatorTarget(actBrakeDisengage);
  delay(2000);
}

uint32_t rtsa_epoch_cached = 0;
uint32_t lastEpochMs = 0;

void updateEpoch() {
    uint32_t now = millis();
    if (now - lastEpochMs >= 1000) {  // update once per second
        lastEpochMs = now;
        rtsa_epoch_cached = rtsa_epoch();
    }
}

void telemetry_send() {
    uint32_t t0 = micros();

    RtsaDataPacket pkt;

    pkt.magic       = 0x52545341u;
    pkt.seq         = rtsa_seq++;
    pkt.epoch       = rtsa_epoch_cached;

    pkt.mode        = (uint8_t)currentMode;
    pkt.speed       = (currentMode == MODE_MANUAL)
                        ? manualDesiredDrive : remoteDesiredDrive;
    pkt.drive_enum  = (currentMode == MODE_MANUAL)
                        ? manualCurrentDrive : remoteCurrentDrive;
    pkt.heading_pot = currHeading;
    pkt.target      = targHeading;

    uint32_t t1 = micros();

    rtsa_sendDataAll(pkt);

    uint32_t t2 = micros();
}




void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);
  Serial2.begin(9600);   // to Jrk

  pinMode(clutchPin, OUTPUT);
  pinMode(hornPin, OUTPUT);
  pinMode(greenLight, OUTPUT);
  pinMode(redLight, OUTPUT);

  pinMode(sDirPin, OUTPUT);
  pinMode(sPwmPin, OUTPUT);

  pinMode(2, INPUT_PULLUP); // E-Stop pin
  attachInterrupt(digitalPinToInterrupt(2), estopISR, RISING); // Trigger on E-Stop signal
  pinMode(3, INPUT_PULLUP);
  pinMode(4, INPUT_PULLUP);
  pinMode(10, OUTPUT);
  pinMode(A0, INPUT_PULLUP);
  pinMode(A1, INPUT_PULLUP);

  delay(2000);

  setupMainMenu();

  setupGUI();
  delay(500);
  if(!rtsa_ethInit()){
    Serial.print("ethernet not workings");
  }

  Serial.println("System Ready");

  Serial.print("Struct size = ");
  Serial.println(sizeof(RtsaAutoCmdPacket));
}


void loop() {
    // --- Optimization: Profile main loop timing ---
    static unsigned long loopStart = 0;
    static unsigned long loopEnd = 0;
    loopStart = micros();

    // --- Timing-critical scheduling first ---
    telemetry_tick();
    updateEpoch();

    // --- GUI ---
    handleGUI();

    // --- Non-blocking autonomous mode batching ---
    static unsigned long lastAutoUpdate = 0;
    unsigned long now = millis();
    const unsigned long autoUpdateInterval = 20; // 20ms batching for autonomous mode

    // --- Drive mode switching & handlers ---
    if (currentMode == NONE) {
      if (prevMode != NONE) {
        setupMainMenu();
      }
      prevMode = currentMode;
    }
    else if (currentMode == MODE_MANUAL) {
      if (prevMode != MODE_MANUAL) {
        setupManual();
      }
      handleManual();
      prevMode = currentMode;
    }
    else if (currentMode == MODE_REMOTE) {
      if (prevMode != MODE_REMOTE) {
        setupRemote();
      }
      handleRemote();
      prevMode = currentMode;
    }
    else if (currentMode == MODE_AUTONOMOUS) {
      if (now - lastAutoUpdate >= autoUpdateInterval) {
        lastAutoUpdate = now;
        handleAuto();
      }
      prevMode = currentMode;
    }

    // --- Non-blocking telemetry send at the very end ---
    if (telemetry_ready) {
      telemetry_ready = false;
      telemetry_send();
    }

    // --- Optimization: Profile main loop timing ---
    loopEnd = micros();
    unsigned long loopDuration = loopEnd - loopStart;
    // Optionally print loopDuration to Serial for profiling
    // if (loopDuration > 1000) Serial.println(loopDuration); // Only print if >1ms
}

