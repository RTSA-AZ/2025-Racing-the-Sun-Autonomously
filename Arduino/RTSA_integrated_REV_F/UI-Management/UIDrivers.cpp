#include "UIDrivers.h"
#include <lvgl.h>
#include <TFT_eSPI.h>

static TFT_eSPI tft;

static constexpr int UI_SCREEN_WIDTH = 800;
static constexpr int UI_SCREEN_HEIGHT = 400;

static lv_disp_draw_buf_t draw_buf;
static lv_color_t draw_buf_1[UI_SCREEN_WIDTH * 40];
static lv_disp_drv_t disp_drv;
static uint32_t lastTick = 0;

void initLVGLDisplay() {
    tft.begin();
    tft.setRotation(1);
    tft.fillScreen(TFT_BLACK);

    lv_disp_draw_buf_init(&draw_buf, draw_buf_1, nullptr, UI_SCREEN_WIDTH * 40);

    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res = UI_SCREEN_WIDTH;
    disp_drv.ver_res = UI_SCREEN_HEIGHT;
    disp_drv.flush_cb = my_disp_flush;
    disp_drv.draw_buf = &draw_buf;
    lv_disp_drv_register(&disp_drv);
}

void initLVGLTouch() {
    static lv_indev_drv_t indev_drv;
    lv_indev_drv_init(&indev_drv);
    indev_drv.type = LV_INDEV_TYPE_POINTER;
    indev_drv.read_cb = my_touchpad_read;
    lv_indev_drv_register(&indev_drv);
}

void initUIDrivers() {
    lv_init();
    initLVGLDisplay();
    initLVGLTouch();
    lastTick = millis();
}

void serviceLVGL() {
    uint32_t now = millis();
    uint32_t dt = now - lastTick;

    if (dt > 0) {
        lv_tick_inc(dt);
        lastTick = now;
    }
    lv_timer_handler();
}

int getUIScreenWidth() { return UI_SCREEN_WIDTH };
int getUIScreenHeight() { return UI_SCREEN_HEIGHT };