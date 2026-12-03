#pragma once
#include <lvgl.h>

class LVGLObject{
private:
    int layoutWidth = 0;
    int layoutHeight = 0;

public:
    static constexpr lv_coord_t KEEP_THEME_SPACING = -1;

    struct DetailedStyle {
        lv_opa_t bgOpacity;
        lv_coord_t borderWidth;
        lv_align_t align;
        int xOffset;
        int yOffset;
        lv_flex_flow_t flexFlow;
        lv_flex_align_t flexAlign[3];
        lv_coord_t padding;
        lv_coord_t rowGap;
    };

    lv_obj_t *obj;
    lv_obj_t *parent;
    lv_obj_t* label = nullptr;

    LVGLObject(lv_obj_t *obj, int width, int height, lv_obj_t *parent = nullptr);
    LVGLObject(lv_obj_t *obj, int width, int height, LVGLObject parentWrapper) : LVGLObject(obj, width, height, parentWrapper.getObject()) {};
    LVGLObject(bool createObject = true);
    LVGLObject(int width, int height);
    LVGLObject(lv_obj_t* obj, int width, int height, lv_obj_t* parent, const DetailedStyle& style);

    virtual lv_obj_t* getObject();
    int widthPercent(int percent) const;
    int heightPercent(int percent) const;
    void center();
    
    //Style Functions
    virtual void setSize(int width, int height);
    virtual void setLabel(const char* label, bool centerLabel = true);
    virtual void setPadding(lv_coord_t padding);
    virtual void setRowGap(lv_coord_t gap);
    virtual void setColumnGap(lv_coord_t gap);
    virtual void setColor(unsigned int colorHex);
    virtual void setDefaultBackgroundOpacity(lv_opa_t bgOpacity);
    virtual void setBorderWidth(lv_coord_t borderWidth);
    void setBorderColor(unsigned int colorHex);
    virtual void setAlign(lv_align_t align, int xOffset, int yOffset);
    virtual void setTextAlign(lv_text_align_t textAlign);
    void setRecolor(bool enabled);
    virtual void setFlexFlow(lv_flex_flow_t flexFlow);
    virtual void setFlexGrow(uint8_t flexGrow);
    virtual void setFlexAlign(lv_flex_align_t flexAlign);
    virtual void setFlexAlignDetailed(lv_flex_align_t mainAxisFlexAlign, lv_flex_align_t crossAxisFlexAlign, lv_flex_align_t trackAxisFlexAlign);
    virtual void setStyles(lv_opa_t bgOpacity, lv_coord_t borderWidth, lv_align_t align, int xOffset, int yOffset, lv_flex_flow_t flexFlow, lv_flex_align_t flexAlign);
    void setStylesDetailed(const DetailedStyle& style);
    virtual void setStylesDetailed(
        lv_opa_t bgOpacity,
        lv_coord_t borderWidth,
        lv_align_t align, int xOffset, int yOffset,
        lv_flex_flow_t flexFlow,
        const lv_flex_align_t flexAlignDetailed[3],
        lv_coord_t padding = KEEP_THEME_SPACING,
        lv_coord_t rowGap = KEEP_THEME_SPACING
    );
    virtual ~LVGLObject() = default;
};

//LVGLScreen
class LVGLScreen : public LVGLObject {
public:
    LVGLScreen() : LVGLObject(false) {}
    LVGLScreen(int width, int height) : LVGLObject(width, height) {}
    LVGLScreen(int width, int height, const DetailedStyle& style)
        : LVGLObject(nullptr, width, height, nullptr, style) {}
};

//LVGLZone
class LVGLZone : public LVGLObject{
public:
    LVGLZone(lv_obj_t *obj, int width, int height, lv_obj_t *screen) : LVGLObject(obj, width, height, screen) {}
    LVGLZone(lv_obj_t *obj, int width, int height, LVGLObject screenWrapper) : LVGLZone(obj, width, height, screenWrapper.getObject()) {}
    LVGLZone(lv_obj_t* obj, int width, int height, lv_obj_t* screen, const DetailedStyle& style) : LVGLObject(obj, width, height, screen, style) {}
};

//LVGLLabel
class LVGLLabel : public LVGLObject{
public:
    LVGLLabel();
    LVGLLabel(lv_obj_t *obj, int width, int height, const char* text, uint8_t flexGrow, lv_text_align_t textAlign, lv_obj_t *zone);
    LVGLLabel(lv_obj_t *obj, int width, int height, const char* text, uint8_t flexGrow, lv_text_align_t textAlign, LVGLObject objWrapper) : LVGLLabel(obj, width, height, text, flexGrow, textAlign, objWrapper.getObject()) {}

    void setText(const char* text);
    // Borrow the current LVGL parent for styling.
    LVGLObject background() const;
    void setFont(const lv_font_t* font);
    void setTextColor(unsigned int colorHex);
};

//LVGLPanel
class LVGLPanel : public LVGLObject{
public:
    LVGLPanel(lv_obj_t *obj, int width, int height, lv_obj_t *zone) : LVGLObject(obj, width, height, zone) {}
    LVGLPanel(lv_obj_t *obj, int width, int height, LVGLZone zoneWrapper) : LVGLPanel(obj, width, height, zoneWrapper.getObject()) {}
};
