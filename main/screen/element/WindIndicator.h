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
#include "AdaptUGC.h"

#include <cstdint>

class PolarGauge;


// Wind indicator around gauge center

class WindIndicator : public ScreenElement
{
public:
    WindIndicator() = delete;
    WindIndicator(PolarGauge &g, bool live);

    // API
    void setColor(ucg_color_t c) { _color = c; }
    void set(WindData w);
    void paint(const BoundingBox &area) const override;

  private:
    struct Geometry {
        Point text;      // center left of the number, where the wind comes from
        Point tip[4];    // the tip in the direction the wind blows, a triangle (live) or a bar
        float live_x[3]; // the live triangle at sub-pixel precision
        float live_y[3];
        int16_t value;
        int16_t text_width;
    };
    Geometry geometry() const;
    BoundingBox textBox(const Geometry &g) const;
    BoundingBox tipBox(const Geometry &g) const;
    void damageShown(const Geometry &g) const;
    void setWindColor() const;

  private: // attributes
    static constexpr float OUTLINE = 3.5f; // pixel, black around the live tip
    const PolarGauge &_gauge;  // ref to gauge the indicator belonges to
    WindData _wind; // current wind data
    bool _live = false;
    ucg_color_t _color;
    static int16_t _cheight;
    static int16_t _cwidth;
};
