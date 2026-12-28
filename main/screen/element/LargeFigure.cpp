/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "LargeFigure.h"

#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "math/Floats.h"
#include "setup/CruiseMode.h"
#include "setup/SetupNG.h"
#include "logdefnone.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>


////////////////////////////
// LargeFigure

LargeFigure::LargeFigure(int16_t x, int16_t y) :
    ScreenElement(x, y)
{
    measureValueBox();
    _bbox = fullBox();
    updateLabel();
}

int16_t LargeFigure::unitBottom() const
{
    return valueBox().bottom() + Font::Sans17.height() + 5;
}

BoundingBox LargeFigure::labelBox() const
{
    return BoundingBox::ofText(_ref.x - 45, labelBottom(), 90, Font::Sans17.height());
}

BoundingBox LargeFigure::unitBox() const
{
    return BoundingBox::ofText(_ref.x - 30, unitBottom(), 60, Font::Sans17.height());
}

BoundingBox LargeFigure::fullBox() const
{
    if ( ! _show_extras ) {
        return valueBox();
    }
    return valueBox().unite(labelBox()).unite(unitBox());
}

void LargeFigure::showExtras(bool show)
{
    _show_extras = show;
    setBounds(fullBox());
}

void LargeFigure::set(float v)
{
    int16_t ival = fast_iroundf(v * 10); // integer value in steps of 10th
    if ( _has_value && _value == ival ) {
        return;
    }
    _value = ival;
    _has_value = true;
    damage(valueBox());
}

void LargeFigure::updateLabel()
{
    const char *mode = ""; // omit default "gross"
    if ( CRMOD.getVMode() == CruiseMode::MODE_REL_NETTO) {
        mode = "s-net";
    }
    else if ( CRMOD.getVMode() == CruiseMode::MODE_NORMAL_NETTO) {
        mode = " net ";
    }
    setTexts(mode, VarioUnit->getName());
}

void LargeFigure::setTexts(const char *label, const char *unit)
{
    if ( std::strcmp(label, _label) != 0 ) {
        std::snprintf(_label, sizeof(_label), "%s", label);
        damage(labelBox());
    }
    if ( _unit != unit ) {
        _unit = unit;
        damage(unitBox());
    }
}

void LargeFigure::paint(const BoundingBox &area) const
{
    if ( _has_value && valueBox().intersects(area) ) {
        paintValue();
    }
    if ( _show_extras ) {
        paintExtras(area);
    }
}

void LargeFigure::valueText(char *s, int16_t value)
{
    if ( std::abs(value) < 100 ) {
        sprintf(s, "% 2.1f", float(value) / 10.0f);
    }
    else if ( std::abs(value) < 1000 ) {
        sprintf(s, "% 3d", value / 10);
    }
    else {
        sprintf(s, " oo");
    }
}

// the digits centered, the sign left of them; set the font before
int16_t LargeFigure::textLeft(const char *s)
{
    return 2 - Lcd.textWidth(s + 1) / 2 - Lcd.charWidth(s[0]);
}

// the sign sticks out of a box around the digits, so the box spans the widest text of every value
void LargeFigure::measureValueBox()
{
    Lcd.setFont(Font::Sans48);
    int16_t left = 0, right = 0;
    char s[32];
    auto span = [&](int16_t value) {
        valueText(s, value);
        const int16_t l = textLeft(s);
        left = std::min(left, l);
        right = std::max<int16_t>(right, l + Lcd.textWidth(s));
    };
    for (int16_t sign : {-1, 1}) {
        for (int16_t d = 0; d <= 9; d++) {
            span(sign * d * 11);
            span(sign * d * 110);
        }
    }
    span(1000);
    _value_left = left - 1;
    _value_width = right - left + 2;
}

void LargeFigure::paintValue() const
{
    char s[32];
    Lcd.setFont(Font::Sans48);
    Lcd.setTextAlign(TextAlign::Center);
    Lcd.setColor(COLOR_WHITE);
    valueText(s, _value);
    Lcd.drawText(_ref.x + textLeft(s), _ref.y + 2, s);
    Lcd.setTextAlign(TextAlign::Bottom);
}

void LargeFigure::paintExtras(const BoundingBox &area) const
{
    Lcd.setFont(Font::Sans17);
    Lcd.setTextAlign(TextAlign::Bottom);
    Lcd.setColor(COLOR_HEADER);
    if ( labelBox().intersects(area) ) {
        Lcd.drawText(_ref.x - Lcd.textWidth(_label) / 2, labelBottom(), _label);
    }
    if ( unitBox().intersects(area) ) {
        Lcd.drawText(_ref.x - Lcd.textWidth(_unit) / 2, unitBottom(), _unit);
    }
}
