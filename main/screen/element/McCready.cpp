/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "McCready.h"

#include "setup/SetupNG.h"
#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"

#include <cstdio>


McCready::McCready(int16_t cx, int16_t cy) :
    ScreenElement(cx, cy)
{
    setLarge(true);
}

void McCready::setLarge(bool l)
{
    _large = l;
    _x_offset = l ? 10 : 0;
    setBounds(BoundingBox(_ref.x + _x_offset - 50, _ref.y - 26, 80, 28));
}

void McCready::draw(mps_t mc)
{
    if ( std::abs(mc-_mcval) > 0.05 ) {
        _mcval = mc;
        invalidate();
    }
}

void McCready::paint(const BoundingBox &area) const
{
    if ( _mcval < 0.f ) {
        return;
    }
    Lcd.setColor(COLOR_WGREY);
    if( _large ) {
        Lcd.setFont(Font::Sans28);
    } else {
        Lcd.setFont(Font::Sans18);
    }
    char s[32];
    float mcu = VarioUnit->apply(_mcval);
    if ( mcu < 10.f ) {
        std::sprintf(s, "%.1f", mcu);
    } else {
        std::sprintf(s, "%.0f", mcu);
    }
    Lcd.drawText(_ref.x + _x_offset - Lcd.textWidth(s), _ref.y, s);
    Lcd.setFont(Font::Sans17);
    Lcd.setColor(COLOR_HEADER);
    Lcd.drawText(_ref.x + _x_offset+ 2, _ref.y, "MC");
}

void McCready::update(uint32_t tick)
{
    if ( !(tick % 5) ) {
        draw(MC.get());
    }
}
