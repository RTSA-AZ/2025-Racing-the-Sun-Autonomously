#include "Arduino_H7_Video.h"
#include "lvgl.h"
#include "Arduino_GigaDisplayTouch.h"
#include <SDRAM.h>

Arduino_H7_Video Display(800, 480, GigaDisplayShield);
Arduino_GigaDisplayTouch TouchDetector;

const int pinMode0 = 31;
const int pinMode1 = 33;
const int pinRecording = 35;
const int pinCalibration = 37;

// ---- Application Screens Enum ----
enum AppScreen {
    MODE_SELECT,
    MANUAL,
    REMOTE,
    AUTONOMOUS_SETUP,
    AUTONOMOUS_CALIBRATION,
    AUTONOMOUS_SET_DISTANCE,
    AUTONOMOUS_SET_LAPS,
    AUTONOMOUS_RUNNING,
    ESTOP
};

AppScreen currentScreen = MODE_SELECT;

// ---- LVGL Screen Pointers ----
lv_obj_t* mode_select_screen_obj;
lv_obj_t* manual_screen_obj;
lv_obj_t* remote_screen_obj;
lv_obj_t* autonomous_setup_obj;
lv_obj_t* autonomous_calibration_obj;
lv_obj_t* autonomous_set_distance_obj;
lv_obj_t* autonomous_set_laps_obj;
lv_obj_t* autonomous_screen_obj;
lv_obj_t* estop_screen_obj;

enum SelectedMode { NONE, MODE_MANUAL, MODE_REMOTE, MODE_AUTONOMOUS };
SelectedMode selectedMode = NONE;

lv_obj_t* btn_manual;
lv_obj_t* btn_remote;
lv_obj_t* btn_autonomous;

float accel_value = 0.0;   
float speed_value = 0.0;   
float gps_lat = 0.0;       
float gps_long = 0.0;     
bool recording = false;    

lv_obj_t* lbl_accel;
lv_obj_t* lbl_speed;
lv_obj_t* lbl_gps;
lv_obj_t* btn_record_manual;
lv_obj_t* btn_record_remote;

void switchScreen(AppScreen newScreen) {
    currentScreen = newScreen;

    switch(newScreen) {
        case MODE_SELECT: lv_scr_load(mode_select_screen_obj); break;
        case MANUAL: lv_scr_load(manual_screen_obj); break;
        case REMOTE: lv_scr_load(remote_screen_obj); break;
        case AUTONOMOUS_SETUP: lv_scr_load(autonomous_setup_obj); break;
        case AUTONOMOUS_CALIBRATION: lv_scr_load(autonomous_calibration_obj); break;
        case AUTONOMOUS_SET_DISTANCE: lv_scr_load(autonomous_set_distance_obj); break;
        case AUTONOMOUS_SET_LAPS: lv_scr_load(autonomous_set_laps_obj); break;
        case AUTONOMOUS_RUNNING: lv_scr_load(autonomous_screen_obj); break;
        case ESTOP: lv_scr_load(estop_screen_obj); break;
    }
    updateDigitalOutputs();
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
    updateDigitalOutputs();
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
    lv_obj_t* lbl_manual = lv_label_create(btn_manual);
    lv_label_set_text(lbl_manual, "Manual");
    lv_obj_center(lbl_manual);
    lv_obj_add_event_cb(btn_manual, mode_button_event, LV_EVENT_CLICKED, NULL);

    // Remote button
    btn_remote = lv_btn_create(middle_zone);
    lv_obj_set_size(btn_remote, 200, 80);
    lv_obj_set_style_bg_color(btn_remote, lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_t* lbl_remote = lv_label_create(btn_remote);
    lv_label_set_text(lbl_remote, "Remote");
    lv_obj_center(lbl_remote);
    lv_obj_add_event_cb(btn_remote, mode_button_event, LV_EVENT_CLICKED, NULL);

    // Autonomous button
    btn_autonomous = lv_btn_create(middle_zone);
    lv_obj_set_size(btn_autonomous, 200, 80);
    lv_obj_set_style_bg_color(btn_autonomous, lv_color_hex(0xCCCCCC), LV_PART_MAIN);
    lv_obj_t* lbl_autonomous = lv_label_create(btn_autonomous);
    lv_label_set_text(lbl_autonomous, "Autonomous");
    lv_obj_center(lbl_autonomous);
    lv_obj_add_event_cb(btn_autonomous, mode_button_event, LV_EVENT_CLICKED, NULL);

    // Bottom zone: Confirm button
    lv_obj_t* bottom_zone = lv_obj_create(mode_select_screen_obj);
    lv_obj_set_size(bottom_zone, Display.width(), 80);
    lv_obj_align(bottom_zone, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_opa(bottom_zone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(bottom_zone, 0, 0);

    lv_obj_t* btn_confirm = lv_btn_create(bottom_zone);
    lv_obj_set_size(btn_confirm, 200, 60);
    lv_obj_align(btn_confirm, LV_ALIGN_CENTER, 0, 0);
    lv_obj_t* lbl_confirm = lv_label_create(btn_confirm);
    lv_label_set_text(lbl_confirm, "Confirm");
    lv_obj_center(lbl_confirm);
    lv_obj_add_event_cb(btn_confirm, confirm_mode_event, LV_EVENT_CLICKED, NULL);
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
    lv_obj_t* lbl_back = lv_label_create(btn_back);
    lv_label_set_text(lbl_back, "Back");
    lv_obj_center(lbl_back);
    lv_obj_add_event_cb(btn_back, [](lv_event_t* e){
        recording = false;               
        lv_obj_set_style_bg_color(btn_record_manual, lv_color_hex(0xFF0000), LV_PART_MAIN); 
        back_to_mode_select_event(e);
    }, LV_EVENT_CLICKED, NULL);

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
        lv_obj_set_style_bg_color(btn_record_manual, recording ? lv_color_hex(0x00FF00) : lv_color_hex(0xFF0000), LV_PART_MAIN);
        updateDigitalOutputs();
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
        lv_obj_set_style_bg_color(btn_record_remote, recording ? lv_color_hex(0x00FF00) : lv_color_hex(0xFF0000), LV_PART_MAIN);
        updateDigitalOutputs();
    }, LV_EVENT_CLICKED, NULL);
    lv_obj_set_style_bg_color(btn_record_remote, lv_color_hex(0xFF0000), LV_PART_MAIN); 
}

void setupAutonomousSetupScreen() {
    autonomous_setup_obj = lv_obj_create(NULL);

    lv_obj_t* top_zone = lv_obj_create(autonomous_setup_obj);
    lv_obj_set_size(top_zone, Display.width(), 80);
    lv_obj_align(top_zone, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_flex_flow(top_zone, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(top_zone, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(top_zone, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(top_zone, 0, 0);

    lv_obj_t* btn_back = lv_btn_create(top_zone);
    lv_obj_set_size(btn_back, 120, 50);
    lv_obj_t* lbl_back = lv_label_create(btn_back);
    lv_label_set_text(lbl_back, "Back");
    lv_obj_center(lbl_back);
    lv_obj_add_event_cb(btn_back, back_to_mode_select_event, LV_EVENT_CLICKED, NULL);

    lv_obj_t* spacer = lv_obj_create(top_zone);
    lv_obj_set_width(spacer, 20);
    lv_obj_set_style_bg_opa(spacer, LV_OPA_TRANSP, 0);

    lv_obj_t* mode_label = lv_label_create(top_zone);
    lv_label_set_text(mode_label, "Current Mode:\nAutonomous");
    lv_obj_set_style_flex_grow(mode_label, 1, LV_PART_MAIN);
    lv_obj_set_style_text_align(mode_label, LV_TEXT_ALIGN_RIGHT, 0);
}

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


void setupScreens() {
    setupModeSelectScreen();
    setupManualScreen();
    setupRemoteScreen();
    setupAutonomousSetupScreen();

    // Other screens empty for now
    autonomous_calibration_obj = lv_obj_create(NULL);
    autonomous_set_distance_obj = lv_obj_create(NULL);
    autonomous_set_laps_obj = lv_obj_create(NULL);
    autonomous_screen_obj = lv_obj_create(NULL);
    estop_screen_obj = lv_obj_create(NULL);

    switchScreen(MODE_SELECT);
}

void setup() {
    Display.begin();
    TouchDetector.begin();

    setupScreens();

    pinMode(pinMode0, OUTPUT);
    pinMode(pinMode1, OUTPUT);
    pinMode(pinRecording, OUTPUT);
    pinMode(pinCalibration, OUTPUT);

    updateDigitalOutputs();
}

void loop() {
    static uint32_t last_ms = 0;
    uint32_t now = millis();
    if (now - last_ms > 5) {   
        lv_tick_inc(now - last_ms);
        last_ms = now;
    }

    lv_timer_handler(); 
    delay(20);          
}

