/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "ipslib/Geometry.h"
#include "math/vector_3d_fwd.h"

class Quaternion;

// NED to NAV frame with Z axes up
Point centralProjection(const vector_f &p, float focus);

// The horizon in display coordinates, x to the right and y down, from the attitude in the NED frame.
// respect_mbox limits the screen to the area above the message box
struct Horizon : public Line {
    Horizon() = default;
    explicit Horizon(const Quaternion &q, bool respect_mbox = false);
    Point mapToHorizon(Point p) const;
    Point limitToScreen(Point p, bool respect_mbox) const;
};
