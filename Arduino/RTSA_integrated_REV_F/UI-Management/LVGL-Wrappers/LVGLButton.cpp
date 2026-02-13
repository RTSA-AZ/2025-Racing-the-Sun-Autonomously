#include "LVGLButton.h"

LVGLButton::LVGLButton(lv_obj_t* button, lv_obj_t* zone, const char* label, lv_event_cb_t event_cb) : LVGLObject(button, zone) {
    this->button = button == nullptr ? lv_btn_create(zone) : button;
    this->zone = zone;
    this->label = lv_label_create(this->button); //Default to "" label if label is null
    lv_label_set_text(this->label, label == nullptr ? "" : label);
    lv_obj_center(this->label);
    this->event_cb = event_cb;
    if (event_cb != nullptr) {
        lv_obj_add_event_cb(this->button, event_cb, LV_EVENT_CLICKED, NULL);
    }
}

LVGLButton::LVGLButton(lv_obj_t* button, lv_obj_t* zone, const char* label) : LVGLButton(button, zone, label, nullptr) {}

LVGLButton::LVGLButton(lv_obj_t* button, LVGLZone zone, const char* label, lv_event_cb_t event_cb) : LVGLButton(button, zone.getObject(), label, event_cb) {}

LVGLButton::LVGLButton(lv_obj_t* button, LVGLZone zone, const char* label) : LVGLButton(button, zone.getObject(), label, nullptr) {}

LVGLButton::setEventCallback(lv_event_cb_t event_cb) {
    this->event_cb = event_cb;
    lv_obj_add_event_cb(this->button, event_cb, LV_EVENT_CLICKED, NULL);
}

LVGLButton::setLabel(const char* label) {
    lv_label_set_text(this->label, label);
    lv_obj_center(this->label); // re-center in case the label was not
}

LVGLButton::setColor(unsigned int colorHex) {
    lv_obj_set_style_bg_color(this->button, lv_color_hex(colorHex), LV_PART_MAIN); //Unsure what LV_PART does, but in implementation it always defaulted to LV_PART_MAIN
}
