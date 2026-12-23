/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "ScreenElement.h"

void ScreenElement::setRef(Point r)
{
    BoundingBox b = _bbox;
    b.move(Point(r.x - _ref.x, r.y - _ref.y));
    _ref = r;
    setBounds(b);
}
