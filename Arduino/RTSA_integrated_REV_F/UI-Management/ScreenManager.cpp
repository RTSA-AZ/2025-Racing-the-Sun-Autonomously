#include "ScreenManager.h"
#include "LVGL-Wrappers/LVGLButton.h"
#include "LVGL-Wrappers/LVGLObject.h"

ScreenManager::ScreenManager(AppScreen initialScreen) {
    this->currentScreen = initialScreen;
    setup();
}

void ScreenManager::setScreen(AppScreen newScreen) {
    this->currentScreen = newScreen;

    switch(newScreen) {
        case MODE_SELECT:  //We'll need to load these objects in to the screen manager after setup() is called, and throw an error if they aren't setup correctly.
          lv_scr_load(modeSelectScreen.getScreenObj()); //Therefore, our screens will need to be stored within ScreenManager as well to make things easy on ourselves.
          break;
        case MANUAL: lv_scr_load(manualScreen.getScreenObj()); break;
        case REMOTE: lv_scr_load(remoteScreen.getScreenObj()); break;
        case AUTONOMOUS_SETUP: lv_scr_load(autonomousSetupScreen.getScreenObj()); break;
        case AUTONOMOUS_CALIBRATION: lv_scr_load(autonomousCalibrationScreen.getScreenObj()); break;
    }
}

int ScreenManager::getScreen() {
    return currentScreen;
}

void ScreenManager::setup() {
    this-> modeSelectScreen = setupModeSelectScreen();
    this-> manualScreen = setupManualScreen();
    this-> remoteScreen = setupRemoteScreen();
    this-> autonomousSetupScreen = setupAutonomousScreen();
    if (initialScreen != MODE_SELECT) {
        setScreen(MODE_SELECT);
    }
}

LVGLScreen ScreenManager::setupModeSelectScreen() {
    modeSelectScreen = LVGLScreen(Display.width(), Display.height());

    // ===== Top zone =====
    LVGLZone topZone = LVGLZone(nullptr, Display.width(), 80, modeSelectScreen);
    topZone.setStyles(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_TOP_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        LV_FLEX_ALIGN_START
    );

    // ==== Middle zone (holds buttons) ====
    LVGLZone middleZone = LVGLZone(nullptr, Display.width(), 200, modeSelectScreen);
    middleZone.setStyles(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_CENTER, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        LV_FLEX_ALIGN_CENTER
    );

    //Manual button
    LVGLButton manualBtn = LVGLButton(nullptr, middleZone, "Manual", changeModeEvent); //changeModeEvent (default was mode_button_event) callback needs impl
    manualBtn.setColor(0xCCCCCC);
    manualBtn.setSize(200, 80); 
    //Remote button
    LVGLButton remoteBtn = LVGLButton(nullptr, middleZone, "Remote", changeModeEvent);
    remoteBtn.setColor(0xCCCCCC);
    remoteBtn.setSize(200, 80);
    //Autonomous button
    LVGLButton autonomousBtn = LVGLButton(nullptr, middleZone, "Autonomous", changeModeEvent);
    autonomousBtn.setColor(0xCCCCCC); 
    autonomousBtn.setSize(200, 80); //Starting to consider we should've made color and size in the constructor for a button

    // ==== Bottom zone (holds confirm button) =====
    LVGLZone bottomZone = LVGLZone(nullptr, Display.width(), 80, modeSelectScreen);
    bottomZone.setStyles(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_BOTTOM_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        LV_FLEX_ALIGN_CENTER
    );

    //Confirm button
    LVGLButton confirmBtn = LVGLButton(nullptr, bottomZone, "Confirm", confirmModeEvent); //confirmModeEvent (default was confirm_mode_event) callback needs impl
    confirmBtn.setColor(0xCCCCCC);

    return modeSelectScreen;
}

LVGLScreen ScreenManager::setupManualScreen() {
    LVGLScreen manualScreen = LVGLScreen(Display.width(), Display.height());

    // --- Top zone ---
    LVGLZone topZone = LVGLZone(nullptr, Display.width(), 80, manualScreen);
    topZone.setStyles(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_TOP_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        LV_FLEX_ALIGN_START
    );

    //Back button
    LVGLButton backBtn = LVGLButton(nullptr, topZone, "Back", [](lv_event_t* e){
        switchScreen(MODE_SELECT); //This lambda is just a placeholder, we'll need to implement the actual back button event callback later
    });

    //Spacer
    LVGLZone spacer = LVGLZone(nullptr, 20, 80, topZone);
    spacer.setDefaultBackgroundOpacity(LV_OPA_TRANSP);

    //Mode Label
    //LVGLLabel needs impl

    // --- Bottom zone ---
    LVGLZone bottomZone = LVGLZone(nullptr, Display.width(), Display.height() - 80, manualScreen);
    bottomZone.setStylesDetailed(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_BOTTOM_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        [LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER]
    );

    // Accel, speed, gps display (requires LVGLLabel impl)

    //Record button
    LVGLButton recordBtn = LVGLButton(nullptr, bottomZone, "Record", [](lv_event_t* e){
        //This lambda is just a placeholder, we'll need to implement the actual record button event callback later
    });
    recordBtn.setColor(0xFF0000);
    recordBtn.setSize(180, 100);

    return manualScreen;
}

LVGLScreen ScreenManager::setupRemoteScreen() { //basically just a copy of manualScreen. I wonder if I can just change the label so we don't have extra overhead for no reason
    LVGLScreen remoteScreen = LVGLScreen(Display.width(), Display.height());

    // --- Top zone ---
    LVGLZone topZone = LVGLZone(nullptr, Display.width(), 80, remoteScreen);
    topZone.setStyles(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_TOP_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        LV_FLEX_ALIGN_START
    );

    //Back button
    LVGLButton backBtn = LVGLButton(nullptr, topZone, "Back", [](lv_event_t* e){
        switchScreen(MODE_SELECT); //This lambda is just a placeholder, we'll need to implement the actual back button event callback later
    });

    //Spacer
    LVGLZone spacer = LVGLZone(nullptr, 20, 80, topZone);
    spacer.setDefaultBackgroundOpacity(LV_OPA_TRANSP);

    //Mode Label
    //LVGLLabel needs impl

    // --- Bottom zone ---
    LVGLZone bottomZone = LVGLZone(nullptr, Display.width(), Display.height() - 80, remoteScreen);
    bottomZone.setStylesDetailed(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_BOTTOM_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        [LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER]
    );

    // Accel, speed display (requires LVGLLabel impl)

    //Record button
    LVGLButton recordBtn = LVGLButton(nullptr, bottomZone, "Record", [](lv_event_t* e){
        //This lambda is just a placeholder, we'll need to implement the actual record button event callback later
    });
    recordBtn.setColor(0xFF0000);
    recordBtn.setSize(180, 100);

    return remoteScreen;
}

LVGLScreen ScreenManager::setupAutonomousScreen() {
    LVGLScreen autonomousScreen = LVGLScreen(Display.width(), Display.height());

    // --- Top zone ---
    LVGLZone topZone = LVGLZone(nullptr, Display.width(), 80, autonomousScreen);
    topZone.setStyles(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_TOP_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        LV_FLEX_ALIGN_START
    );

    //Back button
    LVGLButton backBtn = LVGLButton(nullptr, topZone, "Back", [](lv_event_t* e){
        switchScreen(MODE_SELECT); //This lambda is just a placeholder, we'll need to implement the actual back button event callback later
    });

    //Spacer
    LVGLZone spacer = LVGLZone(nullptr, 20, 80, topZone);
    spacer.setDefaultBackgroundOpacity(LV_OPA_TRANSP);

    //Mode Label
    //LVGLLabel needs impl

    // --- Bottom zone ---
    LVGLZone bottomZone = LVGLZone(nullptr, Display.width(), Display.height() - 80, autonomousScreen);
    bottomZone.setStylesDetailed(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_BOTTOM_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        [LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER]
    );

    //Laps, calibration, set distance buttons. I'm not sure if set distance/laps will even be implemented, so I might just omit them in the final feature impl after implementing LVGLLabel and fixing button constructor
    return autonomousScreen;
}
