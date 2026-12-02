#include <Arduino.h>
#include <cstdio>
#include "InfoScreenManager.h"
#include "LVGLButton.h"

namespace {
struct InfoScreenStyle {
    static constexpr int COLUMN_COUNT = 2;
    static constexpr int COLUMN_GAP_PERCENT = 4;
    static constexpr int OUTPUT_WIDTH_PERCENT = 93;
    static constexpr int SPACER_WIDTH_PERCENT = 3;
    static constexpr int BORDER_WIDTH = 0;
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
    static constexpr const char* RAW_FORMAT = "RAW: %.2f";
    static constexpr const char* NORMALIZED_FORMAT = "NORM: %.2f";

    //Info Screen Local Percentages
    static constexpr int STATUS_HEIGHT_PERCENT = 10;
    static constexpr int SPACER_HEIGHT_PERCENT = 10;
    static constexpr int OUTPUT_HEIGHT_PERCENT = 60;
    static constexpr int SMALL_LABEL_HEIGHT_PERCENT = 4;
    static constexpr int NORMALIZED_LABEL_HEIGHT_PERCENT = 10;
    static constexpr int ROW_GAP_PERCENT = 1;

    //Temporary Testing Button
    static constexpr int TEST_BUTTON_WIDTH_PERCENT = 45;
    static constexpr int TEST_BUTTON_HEIGHT_PERCENT = 8;
    static constexpr unsigned int TEST_BUTTON_COLOR = 0x1565C0;
    static constexpr long TEST_ESTOP_STATE_COUNT = 2;
};
}

InfoScreenManager::InfoScreenManager(
    int width,
    int height
) : screenHeight(height), screenWidth(width) {}

void InfoScreenManager::setup() {
    this->infoScreen = setupInfoScreen();
    lv_scr_load(infoScreen.getObject());
}

LVGLScreen InfoScreenManager::setupInfoScreen() {
    LVGLScreen infoScreenTemplate(screenWidth, screenHeight);
    const int columnGap = infoScreenTemplate.widthPercent(InfoScreenStyle::COLUMN_GAP_PERCENT);
    const int statusHeight = infoScreenTemplate.heightPercent(InfoScreenStyle::STATUS_HEIGHT_PERCENT);
    const int spacerHeight = infoScreenTemplate.heightPercent(InfoScreenStyle::SPACER_HEIGHT_PERCENT);
    const int outputHeight = infoScreenTemplate.heightPercent(InfoScreenStyle::OUTPUT_HEIGHT_PERCENT);
    const int smallLabelHeight = infoScreenTemplate.heightPercent(InfoScreenStyle::SMALL_LABEL_HEIGHT_PERCENT);
    const int normalizedLabelHeight = infoScreenTemplate.heightPercent(InfoScreenStyle::NORMALIZED_LABEL_HEIGHT_PERCENT);
    const int rowGap = infoScreenTemplate.heightPercent(InfoScreenStyle::ROW_GAP_PERCENT);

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
    const int COL_WIDTH = (OUTPUT_WIDTH - columnGap) / InfoScreenStyle::COLUMN_COUNT;

    LVGLZone topZone = LVGLZone(nullptr, screenWidth, statusHeight, infoScreenTemplate);
    topZone.setStyles(
        LV_OPA_TRANSP,
        InfoScreenStyle::BORDER_WIDTH,
        LV_ALIGN_TOP_MID, InfoScreenStyle::ALIGN_OFFSET, InfoScreenStyle::ALIGN_OFFSET,
        LV_FLEX_FLOW_ROW,
        LV_FLEX_ALIGN_START
    );
    topZone.setPadding(InfoScreenStyle::PADDING);
    topZone.setColumnGap(columnGap);

    //Mode/EStop Labels
    const int STATUS_WIDTH = (screenWidth - columnGap) / InfoScreenStyle::COLUMN_COUNT;
    modeBackground = LVGLObject(nullptr, STATUS_WIDTH, statusHeight, topZone.getObject());
    estopBackground = LVGLObject(nullptr, STATUS_WIDTH, statusHeight, topZone.getObject());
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
    labels.estopStatusLabel = LVGLLabel(
        nullptr,
        STATUS_WIDTH, LV_SIZE_CONTENT,
        "ESTOP: UNKNOWN",
        InfoScreenStyle::NO_FLEX_GROW,
        LV_TEXT_ALIGN_CENTER,
        estopBackground.getObject()
    );
    const lv_font_t* statusFont = &lv_font_montserrat_24;
    labels.modeLabel.setFont(statusFont);
    labels.estopStatusLabel.setFont(statusFont);

    lv_obj_center(labels.modeLabel.getObject());
    lv_obj_center(labels.estopStatusLabel.getObject());

    // LVGLZone spacer = LVGLZone(nullptr, infoScreenTemplate.widthPercent(InfoScreenStyle::SPACER_WIDTH_PERCENT), spacerHeight, infoScreenTemplate);
    // spacer.setDefaultBackgroundOpacity(LV_OPA_TRANSP);

    //Lower Zone, Output Labels/Zones
    LVGLZone outputZone = LVGLZone(
        nullptr, OUTPUT_WIDTH, outputHeight, infoScreenTemplate
    );
    outputZone.setStyles(
        LV_OPA_TRANSP,
        InfoScreenStyle::BORDER_WIDTH,
        LV_ALIGN_CENTER, InfoScreenStyle::ALIGN_OFFSET, InfoScreenStyle::ALIGN_OFFSET,
        LV_FLEX_FLOW_ROW,
        LV_FLEX_ALIGN_CENTER
    );
    outputZone.setPadding(InfoScreenStyle::PADDING);
    outputZone.setColumnGap(columnGap);

    //Steering Output Zones/Labels (Left Side)
    LVGLZone steerZone = LVGLZone(nullptr, COL_WIDTH, outputHeight, outputZone);
    steerZone.setStyles(
        LV_OPA_TRANSP,
        InfoScreenStyle::BORDER_WIDTH,
        LV_ALIGN_CENTER, InfoScreenStyle::ALIGN_OFFSET, InfoScreenStyle::ALIGN_OFFSET,
        LV_FLEX_FLOW_COLUMN,
        LV_FLEX_ALIGN_CENTER
    );
    steerZone.setPadding(InfoScreenStyle::PADDING);
    steerZone.setRowGap(rowGap);

    LVGLLabel steerHeader = LVGLLabel(
        nullptr, COL_WIDTH, smallLabelHeight, "STEERING", InfoScreenStyle::NO_FLEX_GROW, LV_TEXT_ALIGN_CENTER, steerZone
    );
    labels.steerNormLabel = LVGLLabel(
        nullptr,
        COL_WIDTH, normalizedLabelHeight,
        "NORM: --",
        InfoScreenStyle::NO_FLEX_GROW,
        LV_TEXT_ALIGN_CENTER,
        steerZone
    );
    labels.steerRawLabel = LVGLLabel(
        nullptr,
        COL_WIDTH, smallLabelHeight,
        "RAW: --",
        InfoScreenStyle::NO_FLEX_GROW,
        LV_TEXT_ALIGN_CENTER,
        steerZone
    );
    labels.steerNormLabel.setFont(&lv_font_montserrat_32);
    labels.steerRawLabel.setFont(&lv_font_montserrat_16);
    lv_obj_center(labels.steerNormLabel);
    lv_obj_center(labels.steerRawLabel);

    //Drive Zone/Labels
    LVGLZone driveZone = LVGLZone(nullptr, COL_WIDTH, outputHeight, outputZone);
    driveZone.setStyles(
        LV_OPA_TRANSP,
        InfoScreenStyle::BORDER_WIDTH,
        LV_ALIGN_CENTER, InfoScreenStyle::ALIGN_OFFSET, InfoScreenStyle::ALIGN_OFFSET,
        LV_FLEX_FLOW_COLUMN,
        LV_FLEX_ALIGN_CENTER
    );
    driveZone.setPadding(InfoScreenStyle::PADDING);
    driveZone.setRowGap(rowGap);

    LVGLLabel driveHeader = LVGLLabel(
        nullptr, COL_WIDTH, smallLabelHeight, "DRIVE", InfoScreenStyle::NO_FLEX_GROW, LV_TEXT_ALIGN_CENTER, driveZone
    );
    labels.driveNormLabel = LVGLLabel(
        nullptr,
        COL_WIDTH, normalizedLabelHeight,
        "NORM: --",
        InfoScreenStyle::NO_FLEX_GROW,
        LV_TEXT_ALIGN_CENTER,
        driveZone
    );
    labels.driveRawLabel = LVGLLabel(
        nullptr,
        COL_WIDTH, smallLabelHeight,
        "RAW: --",
        InfoScreenStyle::NO_FLEX_GROW,
        LV_TEXT_ALIGN_CENTER,
        driveZone
    );
    labels.driveNormLabel.setFont(&lv_font_montserrat_32);
    labels.driveRawLabel.setFont(&lv_font_montserrat_16);
    lv_obj_center(labels.driveNormLabel);
    lv_obj_center(labels.driveRawLabel);

    LVGLButton statusTestButton(
        nullptr,
        infoScreenTemplate.widthPercent(InfoScreenStyle::TEST_BUTTON_WIDTH_PERCENT),
        infoScreenTemplate.heightPercent(InfoScreenStyle::TEST_BUTTON_HEIGHT_PERCENT),
        InfoScreenStyle::TEST_BUTTON_COLOR,
        infoScreenTemplate.getObject(),
        "Randomize status",
        [](lv_event_t* event) {
            auto* manager = static_cast<InfoScreenManager*>(lv_event_get_user_data(event));
            if (manager == nullptr) return;

            constexpr InfoScreenMode modes[] = {
                InfoScreenMode::MANUAL,
                InfoScreenMode::REMOTE,
                InfoScreenMode::AUTONOMOUS
            };
            constexpr long modeCount = sizeof(modes) / sizeof(modes[0]);

            manager->setModeLabel(modes[random(modeCount)]);
            manager->setEStopStatusLabel(random(InfoScreenStyle::TEST_ESTOP_STATE_COUNT) != 0);
        },
        this
    );

    return infoScreenTemplate;
}

void InfoScreenManager::setModeLabel(InfoScreenMode mode) {
    if (labels.modeLabel.getObject() == nullptr) return;

    switch (mode) {
        case InfoScreenMode::MANUAL:
            labels.modeLabel.setText("MANUAL");
            modeBackground.setColor(InfoScreenStyle::MANUAL_MODE_COLOR);
            labels.modeLabel.setTextColor(InfoScreenStyle::STATUS_LIGHT_TEXT_COLOR);
            break;
        case InfoScreenMode::REMOTE:
            labels.modeLabel.setText("REMOTE");
            modeBackground.setColor(InfoScreenStyle::REMOTE_MODE_COLOR);
            labels.modeLabel.setTextColor(InfoScreenStyle::STATUS_DARK_TEXT_COLOR);
            break;
        case InfoScreenMode::AUTONOMOUS:
            labels.modeLabel.setText("AUTONOMOUS");
            modeBackground.setColor(InfoScreenStyle::AUTONOMOUS_MODE_COLOR);
            labels.modeLabel.setTextColor(InfoScreenStyle::STATUS_DARK_TEXT_COLOR);
            break;
    }
    modeBackground.setDefaultBackgroundOpacity(LV_OPA_COVER);
}

void InfoScreenManager::setEStopStatusLabel(bool estopStatus) {
    if (labels.estopStatusLabel.getObject() == nullptr) return;

    labels.estopStatusLabel.setText(estopStatus ? "ACTIVE" : "OFF");
    const unsigned int color = estopStatus ? InfoScreenStyle::ESTOP_ACTIVE_COLOR : InfoScreenStyle::ESTOP_OFF_COLOR;
    estopBackground.setColor(color);
    labels.estopStatusLabel.setTextColor(InfoScreenStyle::STATUS_LIGHT_TEXT_COLOR);
    estopBackground.setDefaultBackgroundOpacity(LV_OPA_COVER);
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
