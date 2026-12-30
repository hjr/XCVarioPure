/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "math/Units.h"

// The G extremes of the g-meter, once a second from the 10 Hz histories: the flight's, reset at the takeoff, and those
// of the last 20 s, each with the TAS flown at it. It also keeps the recorded peaks up to their reset.
class GLoadTracker
{
public:
    struct Peak {
        gee_t g = 1.f;
        mps_t tas = 0.f;
    };
    static constexpr int WINDOW_S = 20;

    void second(bool airborne);

    Peak flightMax() const { return _flight_max; }
    Peak flightMin() const { return _flight_min; }
    Peak recentMax() const { return _recent_max; }
    Peak recentMin() const { return _recent_min; }

private:
    void window();
    static void record(gee_t g_max, gee_t g_min, mps_t ias_max);

    Peak _sec_max[WINDOW_S];
    Peak _sec_min[WINDOW_S];
    int _head = 0;
    Peak _flight_max, _flight_min, _recent_max, _recent_min;
    bool _was_airborne = false;
};

extern GLoadTracker gLoad;
