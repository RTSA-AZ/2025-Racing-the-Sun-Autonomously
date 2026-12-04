#include <lvgl.h>

#include "LVGLObject.h"
#include "UIUtils.h"

//LVGL Object
//Constructors
constexpr lv_coord_t LVGLObject::KEEP_THEME_SPACING;

LVGLObject::LVGLObject(lv_obj_t* obj, int width, int height, lv_obj_t* parent) : obj(obj == nullptr ? lv_obj_create(parent) : obj), parent(parent) { 
    this->setSize(width, height);
}

LVGLObject::LVGLObject(bool createObject) : obj(nullptr), parent(nullptr) {
    if (createObject) this->obj = lv_obj_create(NULL);
}

LVGLObject::LVGLObject(int width, int height) : obj(nullptr), parent(nullptr) {
    this->obj = lv_obj_create(NULL);
    this->setSize(width, height);
}

LVGLObject::LVGLObject(
    lv_obj_t* obj, int width, int height, lv_obj_t* parent,
    const DetailedStyle& style
) : LVGLObject(obj, width, height, parent) {
    setStylesDetailed(style);
}
    
//Functions
void LVGLObject::setSize(int width, int height) {
    layoutWidth = width;
    layoutHeight = height;
    lv_obj_set_size(obj, width, height);
}

int LVGLObject::widthPercent(int percent) const {
    return percentOf(layoutWidth, percent);
}

int LVGLObject::heightPercent(int percent) const {
    return percentOf(layoutHeight, percent);
}

lv_obj_t* LVGLObject::getObject() {
    return obj;
}

void LVGLObject::center() {
    if (this->obj == nullptr) return;

    lv_obj_center(this->obj);
}

void LVGLObject::setLabel(const char* label, bool centerLabel) {
    if (this->label == nullptr) this->label = lv_label_create(this->obj);
    
    lv_label_set_text(this->label, label);
    if (centerLabel) lv_obj_center(this->label);
}

void LVGLObject::setPadding(lv_coord_t padding) {
    if (this->obj == nullptr) return;
    
    lv_obj_set_style_pad_all(obj, padding, 0);
}

void LVGLObject::setRowGap(lv_coord_t gap) {
    if (this->obj == nullptr) return;
    
    lv_obj_set_style_pad_row(obj, gap, 0);
}

void LVGLObject::setColumnGap(lv_coord_t gap) {
    if (this->obj == nullptr) return;

    lv_obj_set_style_pad_column(obj, gap, 0);
}

void LVGLObject::setColor(unsigned int colorHex) {
    if (this->obj == nullptr) return;

    lv_obj_set_style_bg_color(this->obj, lv_color_hex(colorHex), 0); //Last param by default is LV_PART_MAIN | LV_STATE_DEFAULT, aka when not pressed/toggled/hovered
}

void LVGLObject::setDefaultBackgroundOpacity(lv_opa_t bgOpacity) {
    if (this->obj == nullptr) return;

    lv_obj_set_style_bg_opa(this->obj, bgOpacity, 0); //Last param by default is LV_PART_MAIN | LV_STATE_DEFAULT, aka when not pressed/toggled/hovered
}

void LVGLObject::setBorderWidth(lv_coord_t borderWidth) {
    lv_obj_set_style_border_width(this->obj, borderWidth, 0); //Last param represents state, e.g. LV_STATE_FOCUSED, this represents default state
}

void LVGLObject::setBorderColor(unsigned int colorHex) {
    if (this->obj == nullptr) return;

    lv_obj_set_style_border_color(this->obj, lv_color_hex(colorHex), LV_PART_MAIN);
}

void LVGLObject::setAlign(lv_align_t align, int xOffset, int yOffset) {
    lv_obj_align(this->obj, align, xOffset, yOffset); //offset from top-left corner, +x is right, +y is down
}

void LVGLObject::setTextAlign(lv_text_align_t textAlign) {
    lv_obj_set_style_text_align(this->obj, textAlign, 0);
}

void LVGLObject::setRecolor(bool enabled) {
    lv_obj_t* textObject = this->label != nullptr ? this->label : this->obj;
    if (textObject == nullptr || !lv_obj_check_type(textObject, &lv_label_class)) return;

    lv_label_set_recolor(textObject, enabled);
}

void LVGLObject::setFlexFlow(lv_flex_flow_t flexFlow) {
    lv_obj_set_flex_flow(this->obj, flexFlow);
}

void LVGLObject::setFlexGrow(uint8_t flexGrow) {
    lv_obj_set_style_flex_grow(this->obj, flexGrow, LV_PART_MAIN);
}

void LVGLObject::setFlexAlign(lv_flex_align_t flexAlign) {
    lv_obj_set_flex_align(this->obj, flexAlign, flexAlign, flexAlign); //Last 3 params represent main axis, cross axis, track axis, for our implementation they are all the same
}

void LVGLObject::setFlexAlignDetailed(lv_flex_align_t mainAxisFlexAlign, lv_flex_align_t crossAxisFlexAlign, lv_flex_align_t trackAxisFlexAlign) {
    lv_obj_set_flex_align(this->obj, mainAxisFlexAlign, crossAxisFlexAlign, trackAxisFlexAlign);
}

void LVGLObject::setStyles(
    lv_opa_t bgOpacity,
    lv_coord_t borderWidth, 
    lv_align_t align, int xOffset, int yOffset,
    lv_flex_flow_t flexFlow, 
    lv_flex_align_t flexAlign) {
    setDefaultBackgroundOpacity(bgOpacity);
    setBorderWidth(borderWidth);
    setAlign(align, xOffset, yOffset);
    setFlexFlow(flexFlow);
    setFlexAlign(flexAlign);
}

void LVGLObject::setStylesDetailed(const DetailedStyle& style) {
    setStylesDetailed(
        style.bgOpacity,
        style.borderWidth,
        style.align, style.xOffset, style.yOffset,
        style.flexFlow,
        style.flexAlign,
        style.padding,
        style.rowGap
    );
}

void LVGLObject::setStylesDetailed(
    lv_opa_t bgOpacity,
    lv_coord_t borderWidth,
    lv_align_t align, int xOffset, int yOffset,
    lv_flex_flow_t flexFlow,
    const lv_flex_align_t flexAlignDetailed[3],
    lv_coord_t padding,
    lv_coord_t rowGap
) {
    setDefaultBackgroundOpacity(bgOpacity);
    setBorderWidth(borderWidth);
    setAlign(align, xOffset, yOffset);
    setFlexFlow(flexFlow);
    setFlexAlignDetailed(flexAlignDetailed[0], flexAlignDetailed[1], flexAlignDetailed[2]);
    if (padding != KEEP_THEME_SPACING) setPadding(padding);
    if (rowGap != KEEP_THEME_SPACING) setRowGap(rowGap);
}

//LVGLLabel
LVGLLabel::LVGLLabel() : LVGLObject(false) {
    this->label = nullptr;
}

LVGLLabel::LVGLLabel(lv_obj_t *obj, int width, int height, const char* text, uint8_t flexGrow, lv_text_align_t textAlign, lv_obj_t *zone) : LVGLObject(obj == nullptr ? lv_label_create(zone) : obj, width, height, zone) {
    this->label = (lv_obj_t*) this->obj;
    this->setLabel(text, false);
    this->setFlexGrow(flexGrow);
    this->setTextAlign(textAlign);
}

LVGLObject LVGLLabel::background() const {
    LVGLObject backgroundObject(false);
    if (this->obj != nullptr) {
        backgroundObject.obj = lv_obj_get_parent(this->obj);
    }
    return backgroundObject;
}

void LVGLLabel::setText(const char* text) {
    if (this->obj == nullptr) return;
    
    lv_label_set_text(this->obj, text);
}

void LVGLLabel::setFont(const lv_font_t* font) {
    if (this->obj == nullptr || font == nullptr) return;

    lv_obj_set_style_text_font(this->obj, font, LV_PART_MAIN);
}

void LVGLLabel::setTextColor(unsigned int colorHex) {
    if (this->obj == nullptr) return;

    lv_obj_set_style_text_color(this->obj, lv_color_hex(colorHex), LV_PART_MAIN);
}

