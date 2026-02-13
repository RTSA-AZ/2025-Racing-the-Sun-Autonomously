#include "lvgl.h"
#include "LVGLObject.h"

class LVGLButton : LVGLObject {
    public:
        lv_obj_t* button;
        lv_obj_t* label;
        lv_obj_t* zone;
        lv_obj_t* bg
        lv_event_cb_t event_cb;
        LVGLButton(lv_obj_t* button, lv_obj_t* zone, const char* label, lv_event_cb_t event_cb) : LVGLObject(button, zone);
        LVGLButton(lv_obj_t* button, lv_obj_t* zone, const char* label) : LVGLObject(button, zone);
        LVGLButton(lv_obj_t* button, LVGLZone zone, const char* label, lv_event_cb_t event_cb) : LVGLObject(button, zone.getObject());
        LVGLButton(lv_obj_t* button, LVGLZone zone, const char* label) : LVGLObject(button, zone.getObject());

        void setEventCallback(lv_event_cb_t event_cb);
        void setLabel(const char* label);
        void setColor(unsigned int colorHex);
}