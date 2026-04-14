#include "lvgl.h"
#include "LVGLObject.h"
#pragma once

enum class AppScreen {
    MODE_SELECT,
    MANUAL,
    REMOTE,
    AUTONOMOUS,
    AUTONOMOUS_SETUP
};

class ScreenManager {
    private:
        lv_flex_align_t bottomAligns[3] = {LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER}

        void setup();
        LVGLScreen setupModeSelectScreen();
        LVGLScreen setupManualScreen();
        LVGLScreen setupRemoteScreen();
        LVGLScreen setupAutonomousScreen();
    public:
        AppScreen currentScreen; 
        LVGLScreen modeSelectScreen;
        LVGLScreen manualScreen;
        LVGLScreen remoteScreen;
        LVGLScreen autonomousSetupScreen;
        ScreenManager(AppScreen initialScreen);
        void setScreen(AppScreen newScreen);
        AppScreen getScreen();
};
