#include "lvgl.h"
#include "LVGLButton.h"

class LVGLObject{
public:
    lv_obj_t *obj;
    lv_obj_t *parent;
    int height;
    int width;
    lv_color_t color = nullptr;
    lv_label_t* label = nullptr;
    lv_bg_opa_t bgOpacity = nullptr; //These should always be init to nullptr in case some aren't set for a given zone
    lv_border_width_t borderWidth = nullptr;
    lv_align_t align = nullptr;
    lv_flex_flow_t flexFlow = nullptr;
    lv_flex_align_t flexAlign = nullptr;
    lv_flex_align_t flexAlignDetailed[3] = {nullptr, nullptr, nullptr};

    LVGLObject(lv_obj_t *obj, int height, int width, lv_obj_t *parent = nullptr) : obj(obj), parent(parent) {}
    LVGLObject();
    LVGLObject(int height, int width) : obj(nullptr), parent(nullptr), height(height), width(width) {}
    
    virtual void setSize(int width, int height);
    virtual lv_obj_t *getObject();
    virtual void setLabel(const char* label);
    virtual void setColor(unsigned int colorHex);
    virtual void setDefaultBackgroundOpacity(lv_bg_opa_t bgOpacity);
    virtual void setBorderWidth(lv_border_width_t borderWidth);
    virtual void setAlign(lv_align_t align, int xOffset, int yOffset);
    virtual void setFlexFlow(lv_flex_flow_t flexFlow);
    virtual void setFlexAlign(lv_flex_align_t flexAlign);
    virtual void setStyles(lv_bg_opa_t bgOpacity, lv_border_width_t borderWidth, lv_align_t align, int xOffset, int yOffset, lv_flex_flow_t flexFlow, lv_flex_align_t flexAlign);
    virtual void setStylesDetailed(lv_bg_opa_t bgOpacity, lv_border_width_t borderWidth, lv_align_t align, int xOffset, int yOffset, lv_flex_flow_t flexFlow, lv_flex_align_t flexAlignDetailed[3]);
    virtual ~LVGLObject() = default;
};

class LVGLScreen : public LVGLObject{
public:
    LVGLScreen() : LVGLObject() {}
    LVGLScreen(int height, int width) : LVGLObject(height, width) {}
};

class LVGLZone : public LVGLObject{
public:
    LVGLZone(lv_obj_t *obj, int height, int width, lv_obj_t *screen) : LVGLObject(obj, height, width, screen) {}
    LVGLZone(lv_obj_t *obj, int height, int width, LVGLScreen screen) : LVGLZone(obj, height, width, screen.getObject()) {}
};

class LVGLLabel : public LVGLObject{
public:
    lv_flex_grow_t flexGrow;
    lv_text_align_t textAlign;

    LVGLLabel(lv_obj_t *obj, int height, int width, const char* label, lv_flex_grow_t flexGrow, lv_text_align_t textAlign, lv_obj_t *zone) : LVGLObject(obj, height, width, zone), flexGrow(flexGrow), textAlign(textAlign) {}
    LVGLLabel(lv_obj_t *obj, int height, int width, const char* label, lv_flex_grow_t flexGrow, lv_text_align_t textAlign, LVGLZone zone) : LVGLLabel(obj, height, width, label, flexGrow, textAlign, zone.getObject()) {}
};

class LVGLPanel : public LVGLObject{
    public:
        LVGLPanel(lv_obj_t *obj, int height, int width, lv_obj_t *zone) : LVGLObject(obj, height, width, zone) {}
        LVGLPanel(lv_obj_t *obj, int height, int width, LVGLZone zone) : LVGLPanel(obj, height, width, zone.getObject()) {}
};


//requires implementation for "panels" in manual screen, but realistically
//this should be a part of every screen (to be setup later after wrapping main screen flow)
