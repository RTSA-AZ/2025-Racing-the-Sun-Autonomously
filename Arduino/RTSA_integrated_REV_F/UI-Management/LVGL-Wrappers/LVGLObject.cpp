#include "LVGLObject.h"

//LVGL Object
//Constructors
LVGLObject::LVGLObject(lv_obj_t* obj, int height, int width, lv_obj_t* parent) : obj(obj), parent(parent) { 
        this->obj = obj == nullptr ? lv_obj_create(parent) : obj;
        this->parent = parent;
        this->height = height == -1 ? lv_obj_get_height(this->obj) : height;
        this->width = width == -1 ? lv_obj_get_width(this->obj) : width;
        this->setSize(this->width, this->height);
}

LVGLObject::LVGLObject() : obj(nullptr), parent(nullptr), height(0), width(0) {
    this->obj = lv_obj_create(NULL);
    this->parent = nullptr;
    this->height = -1;
    this->width = -1;
}

LVGLObject::LVGLObject(int height, int width) : obj(nullptr), parent(nullptr), height(height), width(width) {
    this->obj = lv_obj_create(NULL);
    this->parent = nullptr;
    lv_obj_set_size(this->obj, width, height);
}
    
//Functions
void LVGLObject::setSize(int width, int height) {
    this->width = width;
    this->height = height;
    lv_obj_set_size(obj, width, height);
}

lv_obj_t* LVGLObject::getObject() {
    return obj;
}

void LVGLObject::setLabel(const char* label) {
    if (this->label == nullptr) {
        this->label = lv_label_create(this->obj);
    }
    
    lv_label_set_text(this->label, label);
    lv_obj_center(this->label);
}

void LVGLObject::setColor(unsigned int colorHex) {
    this->color = lv_color_hex(colorHex);
    lv_obj_set_style_bg_color(this->obj, this->color, 0); //Last param by default is LV_PART_MAIN | LV_STATE_DEFAULT, aka when not pressed/toggled/hovered
}

void LVGLObject::setDefaultBackgroundOpacity(lv_bg_opa_t bgOpacity) {
    this->bgOpacity = bgOpacity;
    lv_obj_set_style_bg_opa(this->obj, bgOpacity, 0); //Last param by default is LV_PART_MAIN | LV_STATE_DEFAULT, aka when not pressed/toggled/hovered
}

void LVGLObject::setBorderWidth(lv_border_width_t borderWidth) {
    this->borderWidth = borderWidth;
    lv_obj_set_style_border_width(this->obj, borderWidth, 0); //Last param represents state, e.g. LV_STATE_FOCUSED, this represents default state
}

void LVGLObject::setAlign(lv_align_t align, int xOffset, int yOffset) {
    this->align = align;
    lv_obj_align(this->obj, align, xOffset, yOffset); //offset from top-left corner, +x is right, +y is down
}

void LVGLObject::setTextAlign(lv_text_align_t textAlign) {
    this->textAlign = textAlign;
    lv_obj_set_style_text_align(this->obj, textAlign, 0);
}

void LVGLObject::setFlexFlow(lv_flex_flow_t flexFlow) {
    this->flexFlow = flexFlow;
    lv_obj_set_flex_flow(this->obj, flexFlow);
}

void LVGLObject::setFlexGrow(lv_flex_grow_t flexGrow) {
    this->flexGrow = flexGrow;
    lv_obj_set_style_flex_grow(this->obj, flexGrow, LV_PART_MAIN);
}

void LVGLObject::setFlexAlign(lv_flex_align_t flexAlign) {
    this->flexAlign = flexAlign;
    lv_obj_set_flex_align(this->obj, flexAlign, flexAlign, flexAlign); //Last 3 params represent main axis, cross axis, track axis, for our implementation they are all the same
}

void LVGLObject::setFlexAlignDetailed(lv_flex_align_t mainAxisFlexAlign, lv_flex_align_t crossAxisFlexAlign, lv_flex_align_t trackAxisFlexAlign) {
    this->flexAlignDetailed[0] = mainAxisFlexAlign;
    this->flexAlignDetailed[1] = crossAxisFlexAlign;
    this->flexAlignDetailed[2] = trackAxisFlexAlign;
    lv_obj_set_flex_align(this->obj, mainAxisFlexAlign, crossAxisFlexAlign, trackAxisFlexAlign);
}

void LVGLObject::setStyles(
    lv_bg_opa_t bgOpacity,
    lv_border_width_t borderWidth, 
    lv_align_t align, int xOffset, int yOffset,
    lv_flex_flow_t flexFlow, 
    lv_flex_align_t flexAlign) {
    setDefaultBackgroundOpacity(bgOpacity);
    setBorderWidth(borderWidth);
    setAlign(align, xOffset, yOffset);
    setFlexFlow(flexFlow);
    setFlexAlign(flexAlign);
}

void LVGLObject::setStylesDetailed(lv_bg_opa_t bgOpacity, lv_border_width_t borderWidth, lv_align_t align, int xOffset, int yOffset, lv_flex_flow_t flexFlow, lv_flex_align_t flexAlignDetailed[3]){
    setDefaultBackgroundOpacity(bgOpacity);
    setBorderWidth(borderWidth);
    setAlign(align, xOffset, yOffset);
    setFlexFlow(flexFlow);
    setFlexAlignDetailed(flexAlignDetailed[0], flexAlignDetailed[1], flexAlignDetailed[2]);
}

//LVGLLabel
LVGLLabel::LVGLLabel(lv_obj_t *obj, int height, int width, const char* label, lv_flex_grow_t flexGrow, lv_text_align_t textAlign, lv_obj_t *zone) : LVGLObject(obj, height, width, zone) {
    this->setLabel(label);
    this->setFlexGrow(flexGrow);
    this->setTextAlign(textAlign);
}

