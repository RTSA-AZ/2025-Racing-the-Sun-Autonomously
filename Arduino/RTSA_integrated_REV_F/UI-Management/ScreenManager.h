#include "lvgl.h"

class ScreenManager {
    private:
        void setup();
        LVGLScreen setupModeSelectScreen();
        LVGLScreen setupManualScreen();
        LVGLScreen setupRemoteScreen();
        LVGLScreen setupAutonomousScreen();
    public:
        AppScreen currentScreen;
        ScreenManager(AppScreen initialScreen);
        void setScreen(AppScreen newScreen);
        int getScreen();
};