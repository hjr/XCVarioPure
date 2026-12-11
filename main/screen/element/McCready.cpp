/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "McCready.h"

#include "Atmosphere.h"
#include "Colors.h"
#include "AdaptUGC.h"

#include <cstdio>

extern AdaptUGC *MYUCG;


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
    MYUCG->setColor(COLOR_WGREY);
    if( _large ) {
        MYUCG->setFont(ucg_font_fub20_hn, false);
    } else {
        MYUCG->setFont(ucg_font_fub14_hn, false);
    }
    char s[32];
    float mcu = VarioUnit->apply(_mcval);
    if ( mcu < 10.f ) {
        std::sprintf(s, "%.1f", mcu);
    } else {
        std::sprintf(s, "%.0f", mcu);
    }
    MYUCG->setPrintPos(_ref.x + _x_offset - MYUCG->getStrWidth(s), _ref.y);
    MYUCG->print(s);
    MYUCG->setFont(ucg_font_fub11_hr, false);
    MYUCG->setColor(COLOR_HEADER);
    MYUCG->setPrintPos(_ref.x + _x_offset+ 2, _ref.y);
    MYUCG->print("MC");
}
