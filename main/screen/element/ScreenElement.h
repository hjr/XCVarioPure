/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "IpsDisplay.h"

#include <cstdint>

class Compositor;

// A screen element registered with a compositor paints its current state on request, it never erases.
// Any change of what it shows is reported as damage of its area, so the compositor repaints the area.
class ScreenElement
{
    friend class Compositor;

public:
    ScreenElement() = delete;
    constexpr ScreenElement(int16_t refx, int16_t refy) : _ref(refx, refy) {}
    virtual ~ScreenElement();
    void setRef(Point r);
    inline void setRef(int16_t x, int16_t y) { setRef(Point(x, y)); }
    const BoundingBox& getBoundingBox() const { return _bbox; }
    void setBounds(const BoundingBox &b);
    // the old and the new area are repainted, also when the area stays
    void redrawAt(const BoundingBox &b);
    void damage(const BoundingBox &area) const;
    void invalidate() const { damage(_bbox); }
    void forceRedraw() { _dirty = true; invalidate(); }
    void setVisible(bool v);
    bool isVisible() const { return _visible; }
    bool isAttached() const { return _compositor != nullptr; }

    virtual void paint(const BoundingBox &area) const {}
    virtual void attached(bool on) {}
    virtual void draw() {};
    virtual void draw(float a) { } // default implementation ignores the value
    virtual void clearProgressive() {}

public:
    Point _ref;
    bool _dirty = true;
    BoundingBox _bbox;

private:
    Compositor *_compositor = nullptr;
    bool _visible = true;
};
