#include "LVGLObject.h"

enum class InfoScreenMode {
    MANUAL,
    REMOTE,
    AUTONOMOUS
};

struct InfoScreenLabels {
    LVGLLabel modeLabel;
    LVGLLabel estopStatusLabel;
    LVGLLabel driveRawLabel;
    LVGLLabel driveNormLabel;
    LVGLLabel steerRawLabel;
    LVGLLabel steerNormLabel;
};

class InfoScreenManager {
    private:
        int screenHeight;
        int screenWidth;

        InfoScreenLabels labels;
        LVGLObject modeBackground{false};
        LVGLObject estopBackground{false};
    public:
        LVGLScreen infoScreen;

        InfoScreenManager(int width, int height);
        void setup();
        LVGLScreen setupInfoScreen();
        void setModeLabel(InfoScreenMode mode);
        void setEStopStatusLabel(bool estopStatus);
        void setDriveRawLabel(float driveRaw);
        void setDriveNormLabel(float driveNorm);
        void setSteerRawLabel(float steerRaw);
        void setSteerNormLabel(float steerNorm);

        void updateLabels(
            InfoScreenMode mode, 
            bool estopStatus, 
            float driveRaw,
            float driveNorm,
            float steerRaw,
            float steerNorm
        );
};
