#include "lvgl.h"
#include "LVGLObject.h"

enum class AppScreen {
    MODE_SELECT,
    MANUAL,
    REMOTE,
    AUTONOMOUS,
    AUTONOMOUS_SETUP
}

class ScreenManager {
    private:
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
