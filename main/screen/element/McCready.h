/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "ScreenElement.h"
#include "math/Units.h"

#include <cstdint>

// MC screen element
class McCready : public ScreenElement
{
public:
    McCready(int16_t cx, int16_t cy);
    // API
    void setLarge(bool l);
    using ScreenElement::draw;
    void draw(mps_t mc);
    void update(uint32_t tick) override;
    void paint(const BoundingBox &area) const override;

    // attributes
private:
    bool _large = true;
    int16_t _x_offset = 0;
    mps_t _mcval = -1.;
};
