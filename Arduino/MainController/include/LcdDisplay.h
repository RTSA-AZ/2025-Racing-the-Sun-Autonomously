#include <Arduino.h>
#include <SoftwareWire.h>

//refer to https://dfimg.dfrobot.com/enshop/image/data/DFR0009/HD44780.pdf Table 6: "Instructions" for more information
enum class LcdStep : uint8_t {
    RESET_FIRST = 0,
    RESET_SECOND,
    RESET_THIRD,
    ENTER_FOUR_BIT_MODE,
    SET_DISPLAY_FORMAT,
    DISPLAY_OFF,
    CLEAR_DISPLAY,
    SET_ENTRY_MODE,
    DISPLAY_ON
};

inline LcdStep& operator++(LcdStep& step) {
    if (step != LcdStep::DISPLAY_ON) {
        step = static_cast<LcdStep>(
            static_cast<uint8_t>(step) + 1
        );
    }

    return step;
}

struct InitAction {
    LcdStep name;
    uint8_t value;
    bool sendNibbleOnly;
    unsigned long waitMs;
};

class LcdDisplay {
    private:
        static constexpr uint8_t I2C_ADDR = 0x27;
    
        static constexpr uint8_t RS_ADDR = 0x01;
        static constexpr uint8_t EN_ADDR = 0x04;
        static constexpr uint8_t BACKLIGHT_ADDR = 0x08;
        static constexpr uint8_t ROW_1 = 0x00;
        static constexpr uint8_t ROW_2 = 0x40;

        static constexpr uint8_t ROWS = 2;
        static constexpr uint8_t COLUMNS = 16;

        //name, value, sendNibbleOnly, waitMs
        static constexpr InitAction initActions[] = {
            {LcdStep::RESET_FIRST, 0x03, true,  5UL},
            {LcdStep::RESET_SECOND, 0x03, true,  2UL},
            {LcdStep::RESET_THIRD,  0x03, true,  2UL},
            {LcdStep::ENTER_FOUR_BIT_MODE, 0x02, true,  2UL},
            {LcdStep::SET_DISPLAY_FORMAT, 0x28, false, 2UL},
            {LcdStep::DISPLAY_OFF, 0x08, false, 2UL},
            {LcdStep::CLEAR_DISPLAY, 0x01, false, 3UL},
            {LcdStep::SET_ENTRY_MODE, 0x06, false, 2UL},
            {LcdStep::DISPLAY_ON, 0x0C, false, 2UL}
        };

        SoftwareWire lcd;
        char desired[ROWS][COLUMNS];
        char displayed[ROWS][COLUMNS];

        bool started = false;
        bool ready = false;
        LcdStep initStep;
        long nextActionMs = 0;

        void writeNibble(uint8_t nibble, bool rs);
        void sendByte(uint8_t value, bool rs);
        void sendCommand(uint8_t command);
        void setCursor(uint8_t column, uint8_t row);
        void updateDisplayText();
        void clear();

        void updateInit(LcdStep step);
    public:
        LcdDisplay(uint8_t sda, uint8_t scl) : lcd(sda, scl) {}

        void begin();
        void update();
        void setLine(uint8_t row, const char* text);
};