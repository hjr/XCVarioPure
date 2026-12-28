/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "ipslib/Layer.h"

#include <cstdint>

// A layer placed relative to a reference point, with the hooks of the elements on the vario screen.
class ScreenElement : public Layer
{
public:
    ScreenElement() = delete;
    ScreenElement(int16_t refx, int16_t refy) : _ref(refx, refy) {}
    void setRef(Point r);
    inline void setRef(int16_t x, int16_t y) { setRef(Point(x, y)); }
    void forceRedraw() { _dirty = true; invalidate(); }

    virtual void draw() {};
    virtual void draw(float a) { } // default implementation ignores the value
    virtual void clearProgressive() {}
    // a screen refresh: the element reads its data, keeps its own rate and invalidates what changed
    virtual void update(uint32_t tick) {}

public:
    Point _ref;
    bool _dirty = true;
};
