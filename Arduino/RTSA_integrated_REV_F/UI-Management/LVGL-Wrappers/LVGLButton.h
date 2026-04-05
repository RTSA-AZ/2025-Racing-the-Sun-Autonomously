#include "lvgl.h"
#include "LVGLObject.h"

class LVGLButton : public LVGLObject {
    public:
        lv_event_cb_t event_cb;
        LVGLButton(lv_obj_t* button, int height, int width, unsigned int colorHex, lv_obj_t* zone, const char* label, lv_event_cb_t event_cb) : LVGLObject(button, height, width, zone);
        LVGLButton(lv_obj_t* button, int height, int width, unsigned int colorHex, lv_obj_t* zone, const char* label) : LVGLObject(button, height, width, zone);
        LVGLButton(lv_obj_t* button, int height, int width, unsigned int colorHex, LVGLZone zone, const char* label, lv_event_cb_t event_cb) : LVGLObject(button, height, width, zone.getObject());
        LVGLButton(lv_obj_t* button, int height, int width, unsigned int colorHex, LVGLZone zone, const char* label) : LVGLObject(button, height, width, zone.getObject());

        void setEventCallback(lv_event_cb_t event_cb);
}