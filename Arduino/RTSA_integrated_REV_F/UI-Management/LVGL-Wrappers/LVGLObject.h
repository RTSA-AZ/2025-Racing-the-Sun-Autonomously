#include "lvgl.h"
#include "LVGLButton.h"

class LVGLObject{
public:
    int height;
    int width;
    lv_obj_t *obj;
    lv_obj_t *parent;

    LVGLObject(lv_obj_t *obj, int height, int width, lv_obj_t *parent = nullptr) : obj(obj), parent(parent) {}
    LVGLObject();
    LVGLObject(int height, int width) : obj(nullptr), parent(nullptr), height(height), width(width) {}
    
    virtual void setSize(int width, int height);
    virtual lv_obj_t *getObject();
    virtual ~LVGLObject() = default;
};

class LVGLScreen : public LVGLObject{
public:
    LVGLScreen() : LVGLObject() {}
    LVGLScreen(int height, int width) : LVGLObject(height, width) {}
};

class LVGLZone : public LVGLObject{
public:
    lv_bg_opa_t bgOpacity = nullptr; //These should always be init to nullptr in case some aren't set for a given zone
    lv_border_width_t borderWidth = nullptr;
    lv_align_t align = nullptr;
    lv_flex_flow_t flexFlow = nullptr;
    lv_flex_align_t flexAlign = nullptr;
    lv_flex_align_t flexAlignDetailed[3] = {nullptr, nullptr, nullptr};

    LVGLZone(lv_obj_t *obj, int height, int width, lv_obj_t *screen) : LVGLObject(obj, height, width, screen);
    LVGLZone(lv_obj_t *obj, int height, int width, LVGLScreen screen) : LVGLZone(obj, height, width, screen.getObject());

    void setDefaultBackgroundOpacity(lv_bg_opa_t bgOpacity);
    void setBorderWidth(lv_border_width_t borderWidth);
    void setAlign(lv_align_t align, int xOffset, int yOffset);
    void setFlexFlow(lv_flex_flow_t flexFlow);
    void setFlexAlign(lv_flex_align_t flexAlign);
    void setStyles(lv_bg_opa_t bgOpacity, lv_border_width_t borderWidth, lv_align_t align, int xOffset, int yOffset, lv_flex_flow_t flexFlow, lv_flex_align_t flexAlign);
    void setStylesDetailed(lv_bg_opa_t bgOpacity, lv_border_width_t borderWidth, lv_align_t align, int xOffset, int yOffset, lv_flex_flow_t flexFlow, lv_flex_align_t flexAlignDetailed[3]);
};


//requires implementation for "panels" in manual screen, but realistically
//this should be a part of every screen (to be setup later after wrapping main screen flow)
