#include <Arduino.h>
#include <cstdio>
#include "InfoScreenManager.h"
#include "LVGLButton.h"

namespace {
struct InfoScreenStyle {
    static constexpr int COLUMN_COUNT = 2;
    static constexpr int COLUMN_GAP_PERCENT = 4;
    static constexpr int OUTPUT_WIDTH_PERCENT = 93;
    static constexpr int BORDER_WIDTH = 0;
    static constexpr int OUTPUT_BORDER_WIDTH = 2;
    static constexpr int OUTPUT_PADDING = 8;
    static constexpr unsigned int STEERING_BACKGROUND_COLOR = 0x172535;
    static constexpr unsigned int DRIVE_BACKGROUND_COLOR = 0x30251A;
    static constexpr unsigned int OUTPUT_TEXT_COLOR = 0xFFFFFF;
    static constexpr unsigned int STEERING_HEADER_COLOR = 0x8bc2ef;
    static constexpr unsigned int DRIVE_HEADER_COLOR = 0xFFA500;
    static constexpr int ALIGN_OFFSET = 0;
    static constexpr int PADDING = 0;
    static constexpr int NO_GAP = 0;
    static constexpr int NO_FLEX_GROW = 0;

    //Labels/Colors
    static constexpr unsigned int ESTOP_OFF_COLOR = 0xD32F2F;
    static constexpr unsigned int ESTOP_ACTIVE_COLOR = 0x2E7D32;
    static constexpr unsigned int MANUAL_MODE_COLOR = 0x0000FF;
    static constexpr unsigned int REMOTE_MODE_COLOR = 0xFFB343;
    static constexpr unsigned int AUTONOMOUS_MODE_COLOR = 0x89F336;
    static constexpr unsigned int STATUS_LIGHT_TEXT_COLOR = 0xFFFFFF;
    static constexpr unsigned int STATUS_DARK_TEXT_COLOR = 0x000000;
    static constexpr int VALUE_BUFFER_SIZE = 64;
    static constexpr const char* RAW_FORMAT = "RAW: #898989 %.0f#";
    static constexpr const char* NORMALIZED_FORMAT = "NORM: #FFA500 %.0f#";

    //Info Screen Local Percentages
    static constexpr int STATUS_HEIGHT_PERCENT = 10;
    static constexpr int SPACER_HEIGHT_PERCENT = 20;
    static constexpr int OUTPUT_HEIGHT_PERCENT = 20;
    static constexpr int ROW_GAP_PERCENT = 1;
};
}

InfoScreenManager::InfoScreenManager(int width, int height) : screenHeight(height), screenWidth(width) {}

void InfoScreenManager::setup() {
    this->infoScreen = setupInfoScreen();
    lv_scr_load(infoScreen.getObject());
}

LVGLScreen InfoScreenManager::setupInfoScreen() {
    LVGLScreen infoScreenTemplate(screenWidth, screenHeight);
    const int COL_GAP = infoScreenTemplate.widthPercent(InfoScreenStyle::COLUMN_GAP_PERCENT);
    const int STATUS_HEIGHT = infoScreenTemplate.heightPercent(InfoScreenStyle::STATUS_HEIGHT_PERCENT);
    const int SPACER_HEIGHT = infoScreenTemplate.heightPercent(InfoScreenStyle::SPACER_HEIGHT_PERCENT);
    const int OUTPUT_HEIGHT = infoScreenTemplate.heightPercent(InfoScreenStyle::OUTPUT_HEIGHT_PERCENT);
    const int ROW_GAP = infoScreenTemplate.heightPercent(InfoScreenStyle::ROW_GAP_PERCENT);

    infoScreenTemplate.setStyles(
        LV_OPA_COVER,
        InfoScreenStyle::BORDER_WIDTH,
        LV_ALIGN_CENTER, InfoScreenStyle::ALIGN_OFFSET, InfoScreenStyle::ALIGN_OFFSET,
        LV_FLEX_FLOW_COLUMN,
        LV_FLEX_ALIGN_START
    );
    infoScreenTemplate.setFlexAlignDetailed(
        LV_FLEX_ALIGN_START,
        LV_FLEX_ALIGN_CENTER,
        LV_FLEX_ALIGN_CENTER
    );
    infoScreenTemplate.setPadding(InfoScreenStyle::PADDING);
    infoScreenTemplate.setRowGap(InfoScreenStyle::NO_GAP);

    const int OUTPUT_WIDTH = infoScreenTemplate.widthPercent(InfoScreenStyle::OUTPUT_WIDTH_PERCENT);
    const int COL_WIDTH = (OUTPUT_WIDTH - COL_GAP) / InfoScreenStyle::COLUMN_COUNT;

    LVGLZone topZone = LVGLZone(nullptr, screenWidth, STATUS_HEIGHT, infoScreenTemplate);
    topZone.setStyles(
        LV_OPA_TRANSP,
        InfoScreenStyle::BORDER_WIDTH,
        LV_ALIGN_TOP_MID, InfoScreenStyle::ALIGN_OFFSET, InfoScreenStyle::ALIGN_OFFSET,
        LV_FLEX_FLOW_ROW,
        LV_FLEX_ALIGN_START
    );
    topZone.setPadding(InfoScreenStyle::PADDING);
    topZone.setColumnGap(COL_GAP);

    //Mode/EStop Labels
    const int STATUS_WIDTH = (screenWidth - COL_GAP) / InfoScreenStyle::COLUMN_COUNT;
    LVGLObject modeBackground(nullptr, STATUS_WIDTH, STATUS_HEIGHT, topZone.getObject());
    LVGLObject estopBackground(nullptr, STATUS_WIDTH, STATUS_HEIGHT, topZone.getObject());
    LVGLObject* statusBackgrounds[] = { &modeBackground, &estopBackground };
    for (LVGLObject* background : statusBackgrounds) {
        background->setBorderWidth(InfoScreenStyle::BORDER_WIDTH);
        background->setPadding(InfoScreenStyle::PADDING);
        background->setDefaultBackgroundOpacity(LV_OPA_TRANSP);
        lv_obj_clear_flag(background->getObject(), LV_OBJ_FLAG_SCROLLABLE);
    }

    labels.modeLabel = LVGLLabel(
        nullptr,
        STATUS_WIDTH, LV_SIZE_CONTENT,
        "NONE",
        InfoScreenStyle::NO_FLEX_GROW,
        LV_TEXT_ALIGN_CENTER,
        modeBackground.getObject()
    );
    labels.modeLabel.setFont(&lv_font_montserrat_24);
    labels.modeLabel.center();

    labels.estopStatusLabel = LVGLLabel(
        nullptr,
        STATUS_WIDTH, LV_SIZE_CONTENT,
        "ESTOP: UNKNOWN",
        InfoScreenStyle::NO_FLEX_GROW,
        LV_TEXT_ALIGN_CENTER,
        estopBackground.getObject()
    );
    labels.estopStatusLabel.setFont(&lv_font_montserrat_24);
    labels.estopStatusLabel.center();

    LVGLZone statusSpacer(nullptr, OUTPUT_WIDTH, SPACER_HEIGHT, infoScreenTemplate);
    statusSpacer.setDefaultBackgroundOpacity(LV_OPA_TRANSP);
    statusSpacer.setBorderWidth(InfoScreenStyle::BORDER_WIDTH);
    statusSpacer.setPadding(InfoScreenStyle::PADDING);
    lv_obj_clear_flag(statusSpacer.getObject(), LV_OBJ_FLAG_SCROLLABLE);

    // Output columns share a row, leaving the rest of the screen for other controls.
    LVGLZone outputZone = LVGLZone(
        nullptr, OUTPUT_WIDTH, LV_SIZE_CONTENT, infoScreenTemplate
    );
    outputZone.setStyles(
        LV_OPA_TRANSP,
        InfoScreenStyle::BORDER_WIDTH,
        LV_ALIGN_CENTER, InfoScreenStyle::ALIGN_OFFSET, InfoScreenStyle::ALIGN_OFFSET,
        LV_FLEX_FLOW_ROW,
        LV_FLEX_ALIGN_CENTER
    );
    outputZone.setPadding(InfoScreenStyle::PADDING);
    outputZone.setColumnGap(COL_GAP);

    //Steering Output Zones/Labels (Left Side)
    const int LABEL_WIDTH = COL_WIDTH - 2 * (InfoScreenStyle::OUTPUT_BORDER_WIDTH + InfoScreenStyle::OUTPUT_PADDING);
    const lv_font_t* HEADING_FONT = &lv_font_montserrat_32;
    const lv_font_t* VALUE_FONT = &lv_font_montserrat_24;
    const int HEADING_HEIGHT = lv_font_get_line_height(HEADING_FONT);
    const int VALUE_HEIGHT = lv_font_get_line_height(VALUE_FONT);
    LVGLZone steerZone = LVGLZone(nullptr, COL_WIDTH, LV_SIZE_CONTENT, outputZone);
    steerZone.setStyles(
        LV_OPA_COVER,
        InfoScreenStyle::OUTPUT_BORDER_WIDTH,
        LV_ALIGN_CENTER, InfoScreenStyle::ALIGN_OFFSET, InfoScreenStyle::ALIGN_OFFSET,
        LV_FLEX_FLOW_COLUMN,
        LV_FLEX_ALIGN_CENTER
    );
    steerZone.setFlexAlignDetailed(LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    steerZone.setPadding(InfoScreenStyle::OUTPUT_PADDING);
    steerZone.setRowGap(ROW_GAP);
    steerZone.setColor(InfoScreenStyle::STEERING_BACKGROUND_COLOR);
    steerZone.setBorderColor(InfoScreenStyle::STEERING_HEADER_COLOR);

    LVGLLabel steerHeader = LVGLLabel(
        nullptr, LABEL_WIDTH, HEADING_HEIGHT, "STEERING", InfoScreenStyle::NO_FLEX_GROW, LV_TEXT_ALIGN_CENTER, steerZone
    );
    steerHeader.setFont(HEADING_FONT);
    steerHeader.setTextColor(InfoScreenStyle::STEERING_HEADER_COLOR);

    //Normalized Steer
    labels.steerNormLabel = LVGLLabel(
        nullptr,
        LABEL_WIDTH, VALUE_HEIGHT,
        "NORM: --",
        InfoScreenStyle::NO_FLEX_GROW,
        LV_TEXT_ALIGN_LEFT,
        steerZone
    );
    labels.steerNormLabel.setFont(VALUE_FONT);
    labels.steerNormLabel.setTextColor(InfoScreenStyle::OUTPUT_TEXT_COLOR);
    labels.steerNormLabel.setRecolor(true);

    //Raw Steer
    labels.steerRawLabel = LVGLLabel(
        nullptr,
        LABEL_WIDTH, VALUE_HEIGHT,
        "RAW: --",
        InfoScreenStyle::NO_FLEX_GROW,
        LV_TEXT_ALIGN_LEFT,
        steerZone
    );
    labels.steerRawLabel.setFont(VALUE_FONT);
    labels.steerRawLabel.setTextColor(InfoScreenStyle::OUTPUT_TEXT_COLOR);
    labels.steerRawLabel.setRecolor(true);

    //Drive Zone/Labels
    LVGLZone driveZone = LVGLZone(nullptr, COL_WIDTH, LV_SIZE_CONTENT, outputZone);
    driveZone.setStyles(
        LV_OPA_COVER,
        InfoScreenStyle::OUTPUT_BORDER_WIDTH,
        LV_ALIGN_CENTER, InfoScreenStyle::ALIGN_OFFSET, InfoScreenStyle::ALIGN_OFFSET,
        LV_FLEX_FLOW_COLUMN,
        LV_FLEX_ALIGN_CENTER
    );
    driveZone.setFlexAlignDetailed(LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    driveZone.setPadding(InfoScreenStyle::OUTPUT_PADDING);
    driveZone.setRowGap(ROW_GAP);
    driveZone.setColor(InfoScreenStyle::DRIVE_BACKGROUND_COLOR);
    driveZone.setBorderColor(InfoScreenStyle::DRIVE_HEADER_COLOR);

    LVGLLabel driveHeader = LVGLLabel(
        nullptr, LABEL_WIDTH, HEADING_HEIGHT, "DRIVE", InfoScreenStyle::NO_FLEX_GROW, LV_TEXT_ALIGN_CENTER, driveZone
    );
    driveHeader.setFont(HEADING_FONT);
    driveHeader.setTextColor(InfoScreenStyle::DRIVE_HEADER_COLOR);

    //Normalized Drive
    labels.driveNormLabel = LVGLLabel(
        nullptr,
        LABEL_WIDTH, VALUE_HEIGHT,
        "NORM: --",
        InfoScreenStyle::NO_FLEX_GROW,
        LV_TEXT_ALIGN_LEFT,
        driveZone
    );
    labels.driveNormLabel.setFont(VALUE_FONT);
    labels.driveNormLabel.setTextColor(InfoScreenStyle::OUTPUT_TEXT_COLOR);
    labels.driveNormLabel.setRecolor(true);

    //Raw Drive
    labels.driveRawLabel = LVGLLabel(
        nullptr,
        LABEL_WIDTH, VALUE_HEIGHT,
        "RAW: --",
        InfoScreenStyle::NO_FLEX_GROW,
        LV_TEXT_ALIGN_LEFT,
        driveZone
    );
    labels.driveRawLabel.setFont(VALUE_FONT);
    labels.driveRawLabel.setTextColor(InfoScreenStyle::OUTPUT_TEXT_COLOR);
    labels.driveRawLabel.setRecolor(true);

    return infoScreenTemplate;
}

void InfoScreenManager::setModeLabel(InfoScreenMode mode) {
    LVGLObject background = labels.modeLabel.background();
    if (background.getObject() == nullptr) return;

    switch (mode) {
        case InfoScreenMode::MANUAL:
            labels.modeLabel.setText("MANUAL");
            background.setColor(InfoScreenStyle::MANUAL_MODE_COLOR);
            labels.modeLabel.setTextColor(InfoScreenStyle::STATUS_LIGHT_TEXT_COLOR);
            break;
        case InfoScreenMode::REMOTE:
            labels.modeLabel.setText("REMOTE");
            background.setColor(InfoScreenStyle::REMOTE_MODE_COLOR);
            labels.modeLabel.setTextColor(InfoScreenStyle::STATUS_DARK_TEXT_COLOR);
            break;
        case InfoScreenMode::AUTONOMOUS:
            labels.modeLabel.setText("AUTONOMOUS");
            background.setColor(InfoScreenStyle::AUTONOMOUS_MODE_COLOR);
            labels.modeLabel.setTextColor(InfoScreenStyle::STATUS_DARK_TEXT_COLOR);
            break;
    }
    background.setDefaultBackgroundOpacity(LV_OPA_COVER);
}

void InfoScreenManager::setEStopStatusLabel(bool estopStatus) {
    LVGLObject background = labels.estopStatusLabel.background();
    if (background.getObject() == nullptr) return;

    labels.estopStatusLabel.setText(estopStatus ? "ESTOP ACTIVE" : "ESTOP OFF");
    const unsigned int color = estopStatus ? InfoScreenStyle::ESTOP_ACTIVE_COLOR : InfoScreenStyle::ESTOP_OFF_COLOR;
    background.setColor(color);
    labels.estopStatusLabel.setTextColor(InfoScreenStyle::STATUS_LIGHT_TEXT_COLOR);
    background.setDefaultBackgroundOpacity(LV_OPA_COVER);
}

void InfoScreenManager::setDriveRawLabel(float driveRaw) {
    char text[InfoScreenStyle::VALUE_BUFFER_SIZE];
    std::snprintf(text, sizeof(text), InfoScreenStyle::RAW_FORMAT, driveRaw);
    labels.driveRawLabel.setText(text);
}

void InfoScreenManager::setDriveNormLabel(float driveNorm) {
    char text[InfoScreenStyle::VALUE_BUFFER_SIZE];
    std::snprintf(text, sizeof(text), InfoScreenStyle::NORMALIZED_FORMAT, driveNorm);
    labels.driveNormLabel.setText(text);
}

void InfoScreenManager::setSteerRawLabel(float steerRaw) {
    char text[InfoScreenStyle::VALUE_BUFFER_SIZE];
    std::snprintf(text, sizeof(text), InfoScreenStyle::RAW_FORMAT, steerRaw);
    labels.steerRawLabel.setText(text);
}

void InfoScreenManager::setSteerNormLabel(float steerNorm) {
    char text[InfoScreenStyle::VALUE_BUFFER_SIZE];
    std::snprintf(text, sizeof(text), InfoScreenStyle::NORMALIZED_FORMAT, steerNorm);
    labels.steerNormLabel.setText(text);
}

void InfoScreenManager::updateLabels(
    InfoScreenMode mode,
    bool estopStatus,
    float driveRaw,
    float driveNorm,
    float steerRaw,
    float steerNorm
) {
    setModeLabel(mode);
    setEStopStatusLabel(estopStatus);
    setDriveRawLabel(driveRaw);
    setDriveNormLabel(driveNorm);
    setSteerRawLabel(steerRaw);
    setSteerNormLabel(steerNorm);
}
