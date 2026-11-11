#pragma once
#include <lvgl.h>
#include <lvgl_v8_port.h>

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

        int screenWidth;
        int screenHeight;

        ScreenRefs manualRefs;
        ScreenRefs remoteRefs;

        void changeModeEvent(AppScreen mode);
        void confirmModeEvent(AppScreen mode);
        
        static void onManualClicked(lv_event_t* e);
        static void onRemoteClicked(lv_event_t* e);
        static void onAutonomousClicked(lv_event_t* e);
        static void onConfirmClicked(lv_event_t* e);
        static void onBackToModeSelectClicked(lv_event_t* e);

        LVGLScreen setupModeSelectScreen();
        LVGLScreen setupManualScreen();
        LVGLScreen setupRemoteScreen();
        LVGLScreen setupAutonomousScreen();
    public:
        AppScreen currentScreen; 
        AppScreen selectedMode;
        LVGLScreen modeSelectScreen;
        LVGLScreen manualScreen;
        LVGLScreen remoteScreen;
        LVGLScreen autonomousSetupScreen;

        ScreenManager();
        void setScreen(AppScreen newScreen);
        void setup(int width, int height);
        void updateTelemetry(float accel, float speed, float lat, float lon);
        AppScreen getScreen();
};
