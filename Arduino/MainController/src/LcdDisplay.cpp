#include <LcdDisplay.h>
#include <ControllerUtils.h>

constexpr InitAction LcdDisplay::initActions[];

void LcdDisplay::begin() {
    lcd.begin();
    lcd.setClock(100000);
    
    started = true;
    ready = false;
    initStep = LcdStep::RESET_FIRST;
    nextActionMs = millis() + 50UL;

    clear();
}

void LcdDisplay::writeNibble(uint8_t nibble, bool rs) {
    uint8_t data = ((nibble & 0x0F) << 4) |
    BACKLIGHT_ADDR |
    (rs ? RS_ADDR : 0);

    lcd.beginTransmission(I2C_ADDR);

    lcd.write(data); //prep data
    lcd.write(data | EN_ADDR); //enable high
    lcd.write(data); //latch data

    lcd.endTransmission();
}

void LcdDisplay::sendByte(uint8_t value, bool rs) {
    writeNibble(extractNibble(value, 4), rs);
    writeNibble(extractNibble(value, 0), rs);
}

void LcdDisplay::sendCommand(uint8_t command) {
    sendByte(command, false); //rs low = instruction
}

void LcdDisplay::setCursor(uint8_t column, uint8_t row) {
    if (column >= 16 || row >= 2) return;

    uint8_t address = column + (row == 0 ? ROW_1 : ROW_2);
    sendCommand(0x80 | address);
}

void LcdDisplay::clear() {
    for (uint8_t row = 0; row < ROWS; row++) {
        for (uint8_t column = 0; column < COLUMNS; column++) {
            desired[row][column] = ' ';
            displayed[row][column] = ' ';
        }
    } 
}

void LcdDisplay::setLine(uint8_t row, const char* text) {
    if (row >= ROWS || text == nullptr) return;

    uint8_t column = 0;

    while (column < COLUMNS && *text != '\0') {
        desired[row][column] = *text;
        ++column;
        ++text;
    }

    //Remaining text in row after call becomes whitespace (columns value is preserved from previous loop)
    while (column < COLUMNS) {
        desired[row][column] = ' ';
        ++column;
    }
}

void LcdDisplay::updateInit(LcdStep step) {
    for (const InitAction& action : initActions) {
        if (action.name != step) continue; //find matching step

        if (action.sendNibbleOnly) writeNibble(action.value, false); //excecute
        else sendCommand(action.value);

        nextActionMs = action.waitMs;
        ready = step == LcdStep::DISPLAY_ON;
        return;
    }
}

void LcdDisplay::update() {
    if (!started) return;
    if (static_cast<long>(millis() - nextActionMs) < 0) return;

    if (!ready) {
        updateInit(initStep);
        ++initStep;
    } else {
        updateDisplayText();
    }
}

void LcdDisplay::updateDisplayText() {
    for (uint8_t row = 0; row < ROWS; ++row) {
        for (uint8_t column = 0; column < COLUMNS; ++column) {
            if (desired[row][column] == displayed[row][column]) {
                continue;
            }

            setCursor(column, row);
            sendByte(
                static_cast<uint8_t>(desired[row][column]),
                true
            );

            displayed[row][column] = desired[row][column];

            nextActionMs = millis() + 1UL;
            return;
        }
    }
}


