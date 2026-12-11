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
#include "Colors.h"
#include "AdaptUGC.h"
#include "math/Floats.h"
#include "logdefnone.h"

#include <cmath>

extern AdaptUGC *MYUCG;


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
    const float head = _tip - _arrowhead;
    const float along[NR_CORNERS] = {(float)_base, (float)_base, head, (float)_tip, head};
    const float across[NR_CORNERS] = {(float)_half_width, (float)-_half_width, (float)-_half_width, 0.f, (float)_half_width};
    redrawAt(_gauge.placeCorners(si, co, along, across, NR_CORNERS, _x, _y));
}

void ArrowIndicator::paint(const BoundingBox &area) const
{
    static constexpr float outline[NR_CORNERS] = {1.f, 1.f, 1.f, 1.f, 1.f};
    MYUCG->setColor(COLOR_NEEDLE_EDGE);
    MYUCG->fillPolygonAA(_x, _y, NR_CORNERS);
    if (_gauge._flavor == PolarGauge::GLOAD) {
        MYUCG->setColor(COLOR_G_NEEDLE);
    } else {
        MYUCG->setColor(COLOR_ORANGE);
    }
    MYUCG->fillPolygonAA(_x, _y, NR_CORNERS, outline);
}
