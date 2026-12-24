/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "ScreenElement.h"

#include <cstdint>

class PolarGauge;


////////////////////////////
// ArrowIndicator

// A pointer linked to a polar gauge

class ArrowIndicator : public ScreenElement
{
public:
    ArrowIndicator() = delete;
    ArrowIndicator(PolarGauge &g, int16_t tipradius, int16_t length, int16_t half_base, int16_t headlen = 0);

    // API
    void set(int16_t val);
    void paint(const BoundingBox &area) const override;

private: // attributes
    PolarGauge &_gauge;             // ref to gauge the pointer belonges to
    const int16_t _tip;             // distance from gauge ref. center to arrow tip
    const int16_t _arrowhead;       // length of the head of the arrow
    const int16_t _base;            // distance from gauge ref. center to the tail of the indicator
    const int16_t _half_width;
    // live data
    int16_t _needle_pos = INT16_MIN; // .5deg diced up
    // the outline of the needle: the two base corners, the head corners and the tip
    static constexpr int NR_CORNERS = 5;
    static constexpr float EDGE = 1.f; // the dark edge reaches this far beyond the arrow and as far into it
    float _x[NR_CORNERS] = {};
    float _y[NR_CORNERS] = {};
};
