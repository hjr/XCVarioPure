/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "ScreenElement.h"

#include "wind/Wind.h"
#include "IpsDisplay.h"

#include <cstdint>

class PolarGauge;


// Small wind indicator, showing a direction icon and a number with the strength.
// This is only about synoptic wind.

class WindIcon : public ScreenElement
{
  public:
    WindIcon() = delete;
    WindIcon(int16_t cx, int16_t cy, int16_t radius);

    // API
    using ScreenElement::draw;
    void draw(WindData w);
    void paint(const BoundingBox &area) const override;

  private:
    Point iconCenter() const { return Point(_ref.x - _radius - 3, _ref.y - _radius); }
    BoundingBox iconBox() const;
    BoundingBox textBox() const { return BoundingBox(_ref.x, _ref.y - 26, 95, 30); }
    BoundingBox headBox() const;
    void drawIcon(int16_t deg2) const;
    void drawStatic() const;
    void drawDirection() const;

  private: // attributes
    WindData _wind; // current wind data
    int16_t _wdir_deg2 = 360; // the direction shown
    bool _headref = false;
    int16_t _radius; // radius of the wind icon
    Point _arrow[4];
};
