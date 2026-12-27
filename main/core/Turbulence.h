/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "math/Units.h"

#include <cmath>

//
// The air's turbulence right now, over TAU s: what makes a pilot slow down in the hope of a lift.
//
// - vertical: the rms of the load factor around its TAU_LOAD mean, which leaves out a turn's steady load [g];
// - horizontal: the rms of the gust residual (GustDetector::value(), the TAS change the glider's own acceleration
//   does not explain), while the IMU is calm; held otherwise [m/s]. Without the gust detector it stays 0.
//
// 10 Hz, no allocation.
//
class Turbulence
{
public:
    static constexpr second_t TAU = 15.f;
    static constexpr second_t TAU_LOAD = 5.f;

    void reset() { *this = Turbulence(); }
    // n the load factor (minus the body z specific force, 1 g level), gust the residual and whether it is valid
    void step(float n, mps_t gust, bool gust_valid, second_t dt)
    {
        if ( dt <= 0.f ) {
            return;
        }
        if ( ! _init ) {
            _init = true;
            _n = n;
        }
        _n += (n - _n) * dt / (TAU_LOAD + dt);
        const float d = n - _n;
        _v2 += (d * d - _v2) * dt / TAU;
        if ( gust_valid ) {
            _h2 += (gust * gust - _h2) * dt / TAU;
        }
    }
    gee_t vertical() const { return std::sqrt(_v2); }
    mps_t horizontal() const { return std::sqrt(_h2); }

private:
    bool  _init = false;
    float _n = 1.f;
    float _v2 = 0.f, _h2 = 0.f;
};
