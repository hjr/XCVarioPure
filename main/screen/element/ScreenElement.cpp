/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "ScreenElement.h"

#include "screen/Compositor.h"

ScreenElement::~ScreenElement()
{
    if (_compositor) {
        _compositor->remove(this);
    }
}

void ScreenElement::setRef(Point r)
{
    BoundingBox b = _bbox;
    b.move(Point(r.x - _ref.x, r.y - _ref.y));
    _ref = r;
    setBounds(b);
}

void ScreenElement::setBounds(const BoundingBox &b)
{
    if (b == _bbox) {
        return;
    }
    invalidate();
    _bbox = b;
    invalidate();
}

void ScreenElement::redrawAt(const BoundingBox &b)
{
    if (b == _bbox) {
        invalidate();
    }
    else {
        setBounds(b);
    }
}

void ScreenElement::damage(const BoundingBox &area) const
{
    if (_compositor && _visible) {
        _compositor->damage(area.intersection(_bbox));
    }
}

void ScreenElement::setVisible(bool v)
{
    if (v == _visible) {
        return;
    }
    if (_visible) {
        invalidate();
    }
    _visible = v;
    invalidate();
}
