#pragma once

struct InfoScreenStyle {
    static constexpr int COLUMN_COUNT = 2;
    static constexpr int COLUMN_GAP = 24;
    static constexpr int ROW_GAP = 8;
    static constexpr int OUTPUT_HORIZONTAL_INSET = 40;
    static constexpr int OUTPUT_HEIGHT = 220;
    static constexpr int STATUS_HEIGHT = 80;
    static constexpr int SPACER_WIDTH = 20;
    static constexpr int SMALL_LABEL_HEIGHT = 24;
    static constexpr int NORMALIZED_LABEL_HEIGHT = 64;
    static constexpr int BORDER_WIDTH = 0;
    static constexpr int ALIGN_OFFSET = 0;
    static constexpr int PADDING = 0;
    static constexpr int NO_GAP = 0;
    static constexpr int NO_FLEX_GROW = 0;
    static constexpr unsigned int ESTOP_OFF_COLOR = 0xD32F2F;
    static constexpr unsigned int ESTOP_ACTIVE_COLOR = 0x2E7D32;
    static constexpr int VALUE_BUFFER_SIZE = 64;
    static constexpr const char* RAW_FORMAT = "RAW: %.2f";
    static constexpr const char* NORMALIZED_FORMAT = "NORM: %.2f";

    
    static constexpr int STATUS_HEIGHT_PERCENT = 18;
    static constexpr int SPACER_HEIGHT_PERCENT = 6;
    static constexpr int OUTPUT_HEIGHT_PERCENT = 60;
    static constexpr int SMALL_LABEL_HEIGHT_PERCENT = 4;
    static constexpr int NORMALIZED_LABEL_HEIGHT_PERCENT = 10;
    static constexpr int ROW_GAP_PERCENT = 1;

    static constexpr int TEST_BUTTON_WIDTH_PERCENT = 45;
    static constexpr int TEST_BUTTON_HEIGHT_PERCENT = 8;
    static constexpr unsigned int TEST_BUTTON_COLOR = 0x1565C0;
    static constexpr long TEST_ESTOP_STATE_COUNT = 2;
};
