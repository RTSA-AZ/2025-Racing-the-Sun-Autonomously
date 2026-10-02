#include "LVGLButton.h"

LVGLButton::LVGLButton(lv_obj_t* button, int width, int height, unsigned int colorHex, lv_obj_t* zone, const char* label, lv_event_cb_t event_cb, void* userData) : LVGLObject(button == nullptr ? lv_btn_create(zone) : button, width, height, zone) {
    this->event_cb = event_cb;
    this->setLabel(label);
    this->setColor(colorHex);
    if (event_cb != nullptr) {
        lv_obj_add_event_cb(this->obj, event_cb, LV_EVENT_CLICKED, userData);
    }
}

LVGLButton::LVGLButton(lv_obj_t* button, int width, int height, unsigned int colorHex, lv_obj_t* zone, const char* label) : LVGLButton(button, width, height, colorHex, zone, label, nullptr) {}

LVGLButton::LVGLButton(lv_obj_t* button, int width, int height, unsigned int colorHex, LVGLZone zone, const char* label, lv_event_cb_t event_cb, void* userData) : LVGLButton(button, width, height, colorHex, zone.getObject(), label, event_cb, userData) {}

LVGLButton::LVGLButton(lv_obj_t* button, int width, int height, unsigned int colorHex, LVGLZone zone, const char* label) : LVGLButton(button, width, height, colorHex, zone.getObject(), label) {}

void LVGLButton::setEventCallback(lv_event_cb_t event_cb, void* userData) {
    this->event_cb = event_cb;
    lv_obj_add_event_cb(this->obj, event_cb, LV_EVENT_CLICKED, userData);
}
