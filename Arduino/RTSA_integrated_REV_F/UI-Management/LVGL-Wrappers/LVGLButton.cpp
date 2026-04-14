#include "LVGLButton.h"

LVGLButton::LVGLButton(lv_obj_t* button, int height, int width, unsigned int colorHex, lv_obj_t* zone, const char* label, lv_event_cb_t event_cb) : LVGLObject(button == nullptr ? lv_btn_create(zone) : button, height, width, zone) {
    this->event_cb = event_cb;
    this->setLabel(label);
    this->setColor(colorHex);
    if (event_cb != nullptr) {
        lv_obj_add_event_cb(this->obj, event_cb, LV_EVENT_CLICKED, nullptr);
    }
}

LVGLButton::LVGLButton(lv_obj_t* button, int height, int width, unsigned int colorHex, lv_obj_t* zone, const char* label) : LVGLButton(button, height, width, colorHex, zone, label, nullptr) {}

LVGLButton::LVGLButton(lv_obj_t* button, int height, int width, unsigned int colorHex, LVGLZone zone, const char* label, lv_event_cb_t event_cb) : LVGLButton(button, height, width, colorHex, zone.getObject(), label, event_cb) {}

LVGLButton::LVGLButton(lv_obj_t* button, int height, int width, unsigned int colorHex, LVGLZone zone, const char* label) : LVGLButton(button, height, width, colorHex, zone.getObject(), label) {}

void LVGLButton::setEventCallback(lv_event_cb_t event_cb) {
    this->event_cb = event_cb;
    lv_obj_add_event_cb(this->obj, event_cb, LV_EVENT_CLICKED, nullptr);
}