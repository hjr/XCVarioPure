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
#include <cstdint>

//
// Sniffing: the pilot slows down in straight cruise, hoping for a lift, often in rougher air. The IAS and the
// vertical turbulence (Turbulence) against their cruise references, exponential means while flying straight in the
// cruise phase. A level sniffs with the IAS below R_IAS of its reference, or below R_TURB with the turbulence at K
// times its reference or more. Each level has the S2F switch's lags with it: early goes to vario sooner and back to
// S2F later (tools/vario_sim/analysis/s2f_tune.py, RESULTS-2026-12-27-sniff.md).
// 10 Hz, no allocation.
//
class SniffDetector
{
public:
    enum { EARLY, NORMAL, LATE, LEVELS };
    struct Level {
        float r_ias, r_turb, k;
        int16_t lag_vario, lag_s2f; // the S2F switch's checks to vario and back to S2F
    };
    static constexpr Level LEVEL[LEVELS] = {
        { 0.88f, 0.95f, 1.2f, 2, 10 },
        { 0.85f, 0.92f, 1.2f, 5, 5 },
        { 0.80f, 0.88f, 1.5f, 8, 3 } };
    static constexpr second_t TAU_IAS = 120.f;
    static constexpr second_t TAU_TURB = 300.f;
    static constexpr rps_t STRAIGHT = Units::deg_to_rad(4.f);
    static constexpr mps_t IAS_MIN = 15.f;

    void reset() { *this = SniffDetector(); }
    // cruise: the flight phase is cruise; omega the yaw rate; turb the vertical turbulence
    void step(mps_t ias, rps_t omega, bool cruise, gee_t turb, second_t dt)
    {
        _cruise = cruise;
        _ias = ias;
        _turb = turb;
        if ( ! cruise || ias < IAS_MIN || dt <= 0.f || std::fabs(omega) >= STRAIGHT ) {
            return;
        }
        _ias_ref = _ias_ref > 0.f ? _ias_ref + (ias - _ias_ref) * dt / TAU_IAS : ias;
        _turb_ref = _turb_ref > 0.f ? _turb_ref + (turb - _turb_ref) * dt / TAU_TURB : turb;
    }
    float ratio() const { return _ias_ref > 0.f ? _ias / _ias_ref : 1.f; } // IAS over the cruise reference
    float turbRatio() const { return _turb_ref > 0.f ? _turb / _turb_ref : 0.f; }
    bool sniffing(int level) const
    {
        const Level &l = LEVEL[level];
        const float r = ratio();
        return _cruise && _ias_ref > 0.f && (r < l.r_ias || (r < l.r_turb && turbRatio() >= l.k));
    }

private:
    bool  _cruise = false;
    mps_t _ias = 0.f;
    gee_t _turb = 0.f;
    mps_t _ias_ref = 0.f;
    gee_t _turb_ref = 0.f;
};
