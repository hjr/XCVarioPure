/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "ScreenElement.h"

// a related prominent figure to the gauge visual indicator, optional with the vario mode above and the unit below
class LargeFigure : public ScreenElement
{
public:
    LargeFigure(int16_t x, int16_t y);
    void set(float v);
    void updateLabel();
    void setTexts(const char *label, const char *unit); // label above, unit below; label up to 15 chars
    void showExtras(bool show);
    void paint(const BoundingBox &area) const override;

private:
    BoundingBox valueBox() const { return BoundingBox(_ref.x + _value_left, _ref.y - 16, _value_width, 36); }
    int16_t labelBottom() const { return valueBox().origin.y - 6; }
    int16_t unitBottom() const;
    BoundingBox labelBox() const;
    BoundingBox unitBox() const;
    BoundingBox fullBox() const;
    static void valueText(char *s, int16_t value);
    static int16_t textLeft(const char *s);
    void measureValueBox();
    void paintValue() const;
    void paintExtras(const BoundingBox &area) const;

    int16_t _value = 0;
    int16_t _value_left = 0;
    int16_t _value_width = 0;
    bool _has_value = false;
    bool _show_extras = true;
    char _label[16] = "";
    const char *_unit = "";
};
