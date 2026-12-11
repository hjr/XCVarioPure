/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "LargeFigure.h"

#include "Colors.h"
#include "AdaptUGC.h"
#include "Atmosphere.h"
#include "math/Floats.h"
#include "setup/CruiseMode.h"
#include "setup/SetupNG.h"
#include "logdefnone.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

extern AdaptUGC *MYUCG;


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
    return valueBox().bottom() + AdaptUGC::fontBoxHeight(ucg_font_fub11_hr) + 5;
}

BoundingBox LargeFigure::labelBox() const
{
    return BoundingBox::ofText(_ref.x - 45, labelBottom(), 90, AdaptUGC::fontBoxHeight(ucg_font_fub11_hr));
}

BoundingBox LargeFigure::unitBox() const
{
    return BoundingBox::ofText(_ref.x - 30, unitBottom(), 60, AdaptUGC::fontBoxHeight(ucg_font_fub11_hr));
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
    if ( std::strcmp(mode, _label) != 0 ) {
        std::strcpy(_label, mode);
        damage(labelBox());
    }
    if ( _unit != VarioUnit->getName() ) {
        _unit = VarioUnit->getName();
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
    return 2 - MYUCG->getStrWidth(s + 1) / 2 - MYUCG->getCharWidth(s[0]);
}

// the sign sticks out of a box around the digits, so the box spans the widest text of every value
void LargeFigure::measureValueBox()
{
    MYUCG->setFont(ucg_font_fub35_hn);
    int16_t left = 0, right = 0;
    char s[32];
    auto span = [&](int16_t value) {
        valueText(s, value);
        const int16_t l = textLeft(s);
        left = std::min(left, l);
        right = std::max<int16_t>(right, l + MYUCG->getStrWidth(s));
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
    MYUCG->setFont(ucg_font_fub35_hn);
    MYUCG->setFontPosCenter();
    MYUCG->setColor(COLOR_WHITE);
    valueText(s, _value);
    MYUCG->setPrintPos(_ref.x + textLeft(s), _ref.y + 2);
    MYUCG->print(s);
    MYUCG->setFontPosBottom();
}

void LargeFigure::paintExtras(const BoundingBox &area) const
{
    MYUCG->setFont(ucg_font_fub11_hr, true);
    MYUCG->setFontPosBottom();
    MYUCG->setColor(COLOR_HEADER);
    if ( labelBox().intersects(area) ) {
        MYUCG->setPrintPos(_ref.x - MYUCG->getStrWidth(_label) / 2, labelBottom());
        MYUCG->print(_label);
    }
    if ( unitBox().intersects(area) ) {
        MYUCG->setPrintPos(_ref.x - MYUCG->getStrWidth(_unit) / 2, unitBottom());
        MYUCG->print(_unit);
    }
}
