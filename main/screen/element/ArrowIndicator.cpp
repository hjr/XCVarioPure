/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "ArrowIndicator.h"

#include "PolarGauge.h"
#include "math/Trigonometry.h"
#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "math/Floats.h"
#include "logdefnone.h"

#include <cmath>


////////////////////////////
// ArrowIndicator

ArrowIndicator::ArrowIndicator(PolarGauge &g, int16_t tipradius, int16_t length, int16_t half_base, int16_t headlen) :
    ScreenElement(g._ref.x, g._ref.y),
    _gauge(g),
    _tip(tipradius),
    _arrowhead(headlen),
    _base((_gauge._flavor == PolarGauge::PURE) ? tipradius - length :
        cos(atan(static_cast<float>(half_base)/(_tip-length))) * (_tip-length)),
    _half_width(half_base)
{
}

// > 0,5° step counter
void ArrowIndicator::set(int16_t val)
{
    if (val == _needle_pos) {
        return;
    }
    _needle_pos = val;

    const float si = fast_sin_idx(val);
    const float co = fast_cos_idx(val);
    // the corners of the dark edge: the arrow grown by EDGE on the sides and at the head, not at the rear end
    const float hw = _half_width, len = _arrowhead;
    const float tip = _tip + EDGE * std::sqrt(hw * hw + len * len) / hw;
    const float head = tip - len * (hw + EDGE) / hw;
    const float w = hw + EDGE;
    const float along[NR_CORNERS] = {(float)_base, (float)_base, head, tip, head};
    const float across[NR_CORNERS] = {w, -w, -w, 0.f, w};
    redrawAt(_gauge.placeCorners(si, co, along, across, NR_CORNERS, _x, _y));
}

void ArrowIndicator::paint(const BoundingBox &area) const
{
    static constexpr float outline[NR_CORNERS] = {0.f, 2 * EDGE, 2 * EDGE, 2 * EDGE, 2 * EDGE};
    Lcd.setColor(COLOR_NEEDLE_EDGE);
    Lcd.fillPolygonAA(_x, _y, NR_CORNERS);
    if (_gauge._flavor == PolarGauge::GLOAD) {
        Lcd.setColor(COLOR_G_NEEDLE);
    } else {
        Lcd.setColor(COLOR_ORANGE);
    }
    Lcd.fillPolygonAA(_x, _y, NR_CORNERS, outline);
}
