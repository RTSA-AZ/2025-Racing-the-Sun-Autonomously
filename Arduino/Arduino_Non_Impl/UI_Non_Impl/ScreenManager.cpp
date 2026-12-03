#include "ScreenManager.h"
#include "LVGLButton.h"
#include "LVGLObject.h"

namespace {
struct ScreenLayout {
    static constexpr int EDGE_HEIGHT_PERCENT = 8;
    static constexpr int MODE_ZONE_HEIGHT_PERCENT = 20;
    static constexpr int MODE_BUTTON_WIDTH_PERCENT = 30;
    static constexpr int MODE_BUTTON_HEIGHT_PERCENT = 8;
    static constexpr int CONFIRM_HEIGHT_PERCENT = 6;
    static constexpr int BACK_WIDTH_PERCENT = 20;
    static constexpr int BACK_HEIGHT_PERCENT = 5;
    static constexpr int SPACER_WIDTH_PERCENT = 3;
    static constexpr int TELEMETRY_WIDTH_PERCENT = 22;
    static constexpr int TELEMETRY_HEIGHT_PERCENT = 10;
};
}

constexpr lv_flex_align_t ScreenManager::bottomAligns[3];

ScreenManager::ScreenManager()
    : currentScreen(AppScreen::MODE_SELECT),
      selectedMode(AppScreen::MODE_SELECT),
      screenWidth(0),
      screenHeight(0) {}

void ScreenManager::setup(int width, int height) { //After setup() is called, and throw an error if a screen isn't setup correctly. (e.g. iterating through the screen's objects using DFS to make sure they are init correctly)
    this->screenWidth = width;
    this->screenHeight = height;

    this->modeSelectScreen = this->setupModeSelectScreen();
    this->manualScreen = this->setupManualScreen();
    this->remoteScreen = this->setupRemoteScreen();
    this->autonomousSetupScreen = this->setupAutonomousScreen();
    this->setScreen(AppScreen::MODE_SELECT);
}

void ScreenManager::setScreen(AppScreen newScreen) {
    this->currentScreen = newScreen;

    switch(newScreen) { 
        case AppScreen::MODE_SELECT:  
          lv_scr_load(this->modeSelectScreen.getObject()); //Therefore, our screens will need to be stored within ScreenManager as well to make things easy on ourselves.
          break;
        case AppScreen::MANUAL: lv_scr_load(this->manualScreen.getObject()); break;
        case AppScreen::REMOTE: lv_scr_load(this->remoteScreen.getObject()); break;
        case AppScreen::AUTONOMOUS_SETUP: 
            lv_scr_load(this->autonomousSetupScreen.getObject());
            break;
    }
}

AppScreen ScreenManager::getScreen() {
    return currentScreen;
}

LVGLScreen ScreenManager::setupModeSelectScreen() {
    modeSelectScreen = LVGLScreen(screenWidth, screenHeight);
    const int edgeHeight = modeSelectScreen.heightPercent(ScreenLayout::EDGE_HEIGHT_PERCENT);
    const int buttonWidth = modeSelectScreen.widthPercent(ScreenLayout::MODE_BUTTON_WIDTH_PERCENT);
    const int buttonHeight = modeSelectScreen.heightPercent(ScreenLayout::MODE_BUTTON_HEIGHT_PERCENT);

    // ===== Top zone =====
    LVGLZone topZone = LVGLZone(nullptr, screenWidth, edgeHeight, modeSelectScreen);
    topZone.setStyles(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_TOP_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        LV_FLEX_ALIGN_START
    );

    // ==== Middle zone (holds buttons) ====
    LVGLZone middleZone = LVGLZone(nullptr, screenWidth, modeSelectScreen.heightPercent(ScreenLayout::MODE_ZONE_HEIGHT_PERCENT), modeSelectScreen);
    middleZone.setStyles(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_CENTER, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        LV_FLEX_ALIGN_CENTER
    );

    //Manual button
    LVGLButton manualBtn = LVGLButton(nullptr, buttonWidth, buttonHeight, 0xCCCCCC, middleZone, "Manual", onManualClicked, this); //changeModeEvent (default was mode_button_event) callback needs impl

    //Remote button
    LVGLButton remoteBtn = LVGLButton(nullptr, buttonWidth, buttonHeight, 0xCCCCCC, middleZone, "Remote", onRemoteClicked, this);

    //Autonomous button
    LVGLButton autonomousBtn = LVGLButton(nullptr, buttonWidth, buttonHeight, 0xCCCCCC, middleZone, "Autonomous", onAutonomousClicked, this);

    // ==== Bottom zone (holds confirm button) =====
    LVGLZone bottomZone = LVGLZone(nullptr, screenWidth, edgeHeight, modeSelectScreen);
    bottomZone.setStyles(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_BOTTOM_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        LV_FLEX_ALIGN_CENTER
    );

    //Confirm button
    LVGLButton confirmBtn = LVGLButton(nullptr, buttonWidth, modeSelectScreen.heightPercent(ScreenLayout::CONFIRM_HEIGHT_PERCENT), 0xCCCCCC, bottomZone, "Confirm", onConfirmClicked, this); //confirmModeEvent (default was confirm_mode_event) callback needs impl
    lv_obj_align(confirmBtn.getObject(), LV_ALIGN_CENTER, 0, 0);

    return modeSelectScreen;
}

void ScreenManager::changeModeEvent(AppScreen mode) {
    selectedMode = mode;
}

void ScreenManager::confirmModeEvent(AppScreen mode) {
    setScreen(mode);
}

//LVGL requires static event objects, so each event callback needs to be declared explicitly
void ScreenManager::onManualClicked(lv_event_t* e) {
    ScreenManager* self = static_cast<ScreenManager*>(lv_event_get_user_data(e));
    if (self) self->changeModeEvent(AppScreen::MANUAL);
}

void ScreenManager::onRemoteClicked(lv_event_t* e) {
    ScreenManager* self = static_cast<ScreenManager*>(lv_event_get_user_data(e));
    if (self) self->changeModeEvent(AppScreen::REMOTE);
}

void ScreenManager::onAutonomousClicked(lv_event_t* e) {
    ScreenManager* self = static_cast<ScreenManager*>(lv_event_get_user_data(e));
    if (self) self->changeModeEvent(AppScreen::AUTONOMOUS_SETUP);
}

void ScreenManager::onConfirmClicked(lv_event_t* e) {
    ScreenManager* self = static_cast<ScreenManager*>(lv_event_get_user_data(e));
    if (self) self->confirmModeEvent(self->selectedMode);
}

void ScreenManager::onBackToModeSelectClicked(lv_event_t* e) {
    ScreenManager* self = static_cast<ScreenManager*>(lv_event_get_user_data(e));
    if (self) self->setScreen(AppScreen::MODE_SELECT);

}

LVGLScreen ScreenManager::setupManualScreen() {
    LVGLScreen manualScreen = LVGLScreen(screenWidth, screenHeight);
    const int edgeHeight = manualScreen.heightPercent(ScreenLayout::EDGE_HEIGHT_PERCENT);
    const int telemetryWidth = manualScreen.widthPercent(ScreenLayout::TELEMETRY_WIDTH_PERCENT);
    const int telemetryHeight = manualScreen.heightPercent(ScreenLayout::TELEMETRY_HEIGHT_PERCENT);

    // --- Top zone ---
    LVGLZone topZone = LVGLZone(nullptr, screenWidth, edgeHeight, manualScreen);
    topZone.setStyles(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_TOP_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        LV_FLEX_ALIGN_START
    );

    //Back button
    LVGLButton backBtn(
        nullptr,
        manualScreen.widthPercent(ScreenLayout::BACK_WIDTH_PERCENT),
        manualScreen.heightPercent(ScreenLayout::BACK_HEIGHT_PERCENT),
        0xCCCCCC, topZone, "Back", onBackToModeSelectClicked, this
    );

    //Spacer
    LVGLZone spacer = LVGLZone(nullptr, manualScreen.widthPercent(ScreenLayout::SPACER_WIDTH_PERCENT), edgeHeight, topZone.getObject());
    spacer.setDefaultBackgroundOpacity(LV_OPA_TRANSP);

    //Mode Label
    this->manualRefs.modeLabel = LVGLLabel(nullptr, 0, 0, "Current Mode:\nManual", 1, LV_TEXT_ALIGN_RIGHT, topZone);

    // --- Bottom zone ---
    LVGLZone bottomZone = LVGLZone(nullptr, screenWidth, screenHeight - edgeHeight, manualScreen);
    bottomZone.setStylesDetailed(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_BOTTOM_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        this->bottomAligns
    );

    //Accel, speed, gps labels. may need impl for snprintf for formatting these labels correctly
    // Accel
    LVGLObject accelPanel = LVGLObject(lv_obj_create(bottomZone.getObject()), telemetryWidth, telemetryHeight, bottomZone);
    accelPanel.setColor(0xCCCCCC);
    accelPanel.setBorderWidth(2);
    this->manualRefs.accelLabel = LVGLLabel(nullptr, 0, 0, "Accel:\n%.2f", 1, LV_TEXT_ALIGN_CENTER, accelPanel);
    
    //Speed
    LVGLObject speedPanel = LVGLObject(lv_obj_create(bottomZone.getObject()), telemetryWidth, telemetryHeight, bottomZone);
    speedPanel.setColor(0xCCCCCC);
    speedPanel.setBorderWidth(2);
    this->manualRefs.speedLabel = LVGLLabel(nullptr, 0, 0, "Speed:\n%.2f", 1, LV_TEXT_ALIGN_CENTER, speedPanel);

    //GPS
    LVGLObject gpsPanel = LVGLObject(lv_obj_create(bottomZone.getObject()), telemetryWidth, telemetryHeight, bottomZone);
    gpsPanel.setColor(0xCCCCCC);
    gpsPanel.setBorderWidth(2);
    this->manualRefs.gpsLabel = LVGLLabel(nullptr, 0, 0, "GPS:\nLat: %.2f\nLon: %.2f", 1, LV_TEXT_ALIGN_CENTER, gpsPanel);

    //Record button
    LVGLButton recordBtn = LVGLButton(nullptr, telemetryWidth, telemetryHeight, 0xFF0000, bottomZone, "Record", [](lv_event_t* e){
        //This lambda is just a placeholder, we'll need to implement the actual record button event callback later
    });

    return manualScreen;
}

LVGLScreen ScreenManager::setupRemoteScreen() { //basically just a copy of manualScreen. I wonder if I can just change the label so we don't have extra overhead for no reason
    LVGLScreen remoteScreen = LVGLScreen(screenWidth, screenHeight);
    const int edgeHeight = remoteScreen.heightPercent(ScreenLayout::EDGE_HEIGHT_PERCENT);
    const int telemetryWidth = remoteScreen.widthPercent(ScreenLayout::TELEMETRY_WIDTH_PERCENT);
    const int telemetryHeight = remoteScreen.heightPercent(ScreenLayout::TELEMETRY_HEIGHT_PERCENT);

    // --- Top zone ---
    LVGLZone topZone = LVGLZone(nullptr, screenWidth, edgeHeight, remoteScreen);
    topZone.setStyles(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_TOP_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        LV_FLEX_ALIGN_START
    );

    //Back button
    LVGLButton backBtn(
        nullptr,
        remoteScreen.widthPercent(ScreenLayout::BACK_WIDTH_PERCENT),
        remoteScreen.heightPercent(ScreenLayout::BACK_HEIGHT_PERCENT),
        0xCCCCCC, topZone, "Back", onBackToModeSelectClicked, this
    );

    //Spacer
    LVGLZone spacer = LVGLZone(nullptr, remoteScreen.widthPercent(ScreenLayout::SPACER_WIDTH_PERCENT), edgeHeight, topZone);
    spacer.setDefaultBackgroundOpacity(LV_OPA_TRANSP);

    //Mode Label
    this->remoteRefs.modeLabel = LVGLLabel(nullptr, 0, 0, "Current Mode:\nRemote", 1, LV_TEXT_ALIGN_RIGHT, topZone);

    // --- Bottom zone ---
    LVGLZone bottomZone = LVGLZone(nullptr, screenWidth, screenHeight - edgeHeight, remoteScreen);
    bottomZone.setStylesDetailed(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_BOTTOM_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        this->bottomAligns
    );

    //Accel, speed, gps labels. may need impl for snprintf for formatting these labels correctly
    // Accel
    LVGLObject accelPanel = LVGLObject(lv_obj_create(bottomZone.getObject()), telemetryWidth, telemetryHeight, bottomZone);
    accelPanel.setColor(0xCCCCCC);
    accelPanel.setBorderWidth(2);
    this->remoteRefs.accelLabel = LVGLLabel(nullptr, 0, 0, "Accel:\n%.2f", 1, LV_TEXT_ALIGN_CENTER, accelPanel);
    
    //Speed
    LVGLObject speedPanel = LVGLObject(lv_obj_create(bottomZone.getObject()), telemetryWidth, telemetryHeight, bottomZone);
    speedPanel.setColor(0xCCCCCC);
    speedPanel.setBorderWidth(2);
    this->remoteRefs.speedLabel = LVGLLabel(nullptr, 0, 0, "Speed:\n%.2f", 1, LV_TEXT_ALIGN_CENTER, speedPanel);

    //GPS
    LVGLObject gpsPanel = LVGLObject(lv_obj_create(bottomZone.getObject()), telemetryWidth, telemetryHeight, bottomZone);
    gpsPanel.setColor(0xCCCCCC);
    gpsPanel.setBorderWidth(2);
    this->remoteRefs.gpsLabel = LVGLLabel(nullptr, 0, 0, "GPS:\nLat: %.2f\nLon: %.2f", 1, LV_TEXT_ALIGN_CENTER, gpsPanel);

    //Record button
    LVGLButton recordBtn = LVGLButton(nullptr, telemetryWidth, telemetryHeight, 0xFF0000, bottomZone, "Record", [](lv_event_t* e){
        //This lambda is just a placeholder, we'll need to implement the actual record button event callback later
    });

    return remoteScreen;
}

LVGLScreen ScreenManager::setupAutonomousScreen() {
    LVGLScreen autonomousScreen = LVGLScreen(screenWidth, screenHeight);
    const int edgeHeight = autonomousScreen.heightPercent(ScreenLayout::EDGE_HEIGHT_PERCENT);

    // --- Top zone ---
    LVGLZone topZone = LVGLZone(nullptr, screenWidth, edgeHeight, autonomousScreen);
    topZone.setStyles(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_TOP_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        LV_FLEX_ALIGN_START
    );

    //Back button
    LVGLButton backBtn(
        nullptr,
        autonomousScreen.widthPercent(ScreenLayout::BACK_WIDTH_PERCENT),
        autonomousScreen.heightPercent(ScreenLayout::BACK_HEIGHT_PERCENT),
        0xCCCCCC, topZone, "Back", onBackToModeSelectClicked, this
    );

    //Spacer
    LVGLZone spacer = LVGLZone(nullptr, autonomousScreen.widthPercent(ScreenLayout::SPACER_WIDTH_PERCENT), edgeHeight, topZone);
    spacer.setDefaultBackgroundOpacity(LV_OPA_TRANSP);

    //Mode Label
    LVGLLabel modeLabel = LVGLLabel(nullptr, 0, 0, "Current Mode:\nAutonomous Setup", 1, LV_TEXT_ALIGN_RIGHT, topZone); 

    // --- Bottom zone ---
    LVGLZone bottomZone = LVGLZone(nullptr, screenWidth, screenHeight - edgeHeight, autonomousScreen);
    bottomZone.setStylesDetailed(
        LV_OPA_TRANSP, 
        0, 
        LV_ALIGN_BOTTOM_MID, 0, 0, 
        LV_FLEX_FLOW_ROW, 
        this->bottomAligns
    );

    //Laps, calibration, set distance buttons. I'm not sure if set distance/laps will even be implemented, so I might just omit them in the final feature impl after implementing LVGLLabel and fixing button constructor
    return autonomousScreen;
}

//Autonomous cal screen (TODO) for when we are more aware of what kind of calibrations we're actually doing
//TODO: Update Telemetry for Outgoing commands from buttons, etc (tracked via selectedMode)
void ScreenManager::updateTelemetry(float accel, float speed, float lat, float lon) {
    ScreenRefs* refs = nullptr;

    switch(currentScreen) {
        case AppScreen::MANUAL:
            refs = &manualRefs;
            break;
        case AppScreen::REMOTE:
            refs = &remoteRefs;
            break;
        default:
            return;
    }

    char accelBuf[32];
    char speedBuf[32];
    char gpsBuf[64];

    snprintf(accelBuf, sizeof(accelBuf), "Accel:\n%.2f", accel);
    snprintf(speedBuf, sizeof(speedBuf), "Speed:\n%.2f", speed);
    snprintf(gpsBuf, sizeof(gpsBuf), "GPS:\nLat: %.2f\nLon: %.2f", lat, lon);

    refs->accelLabel.setText(accelBuf);
    refs->speedLabel.setText(speedBuf);
    refs->gpsLabel.setText(gpsBuf);
}
