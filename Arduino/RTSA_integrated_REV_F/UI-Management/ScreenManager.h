#pragma once
#include "lvgl.h"
#include "LVGLObject.h"

enum class AppScreen {
    MODE_SELECT,
    MANUAL,
    REMOTE,
    AUTONOMOUS_SETUP
};

struct ScreenRefs {
    LVGLLabel modeLabel;
    LVGLLabel accelLabel;
    LVGLLabel speedLabel;
    LVGLLabel gpsLabel;
};

class ScreenManager {
    private:
        static constexpr lv_flex_align_t bottomAligns[3] = {LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER};

        ScreenRefs manualRefs;
        ScreenRefs remoteRefs;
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
        ScreenManager() = default;
        void setScreen(AppScreen newScreen);
        AppScreen getScreen();
};
