#pragma once
#include "lvgl.h"
#include "LVGLObject.h"

class LVGLButton : public LVGLObject {
    public:
        lv_event_cb_t event_cb;

        LVGLButton(lv_obj_t* button, int width, int height, unsigned int colorHex, lv_obj_t* zone, const char* label, lv_event_cb_t event_cb = nullptr, void* userData = nullptr);
        LVGLButton(lv_obj_t* button, int width, int height, unsigned int colorHex, lv_obj_t* zone, const char* label);
        LVGLButton(lv_obj_t* button, int width, int height, unsigned int colorHex, LVGLZone zone, const char* label, lv_event_cb_t event_cb, void* userData = nullptr);
        LVGLButton(lv_obj_t* button, int width, int height, unsigned int colorHex, LVGLZone zone, const char* label);

        void setEventCallback(lv_event_cb_t event_cb, void* userData = nullptr);
};
