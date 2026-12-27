/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "FlightPhase.h"
#include "math/Units.h"

#include <cstdint>

//
// Climbing without circling in a strong wind: ridge and wave.
//
// - from cruise with the wind at WIND_ON or more and the total energy height (pressure altitude + TAS²/2g) climbing
//   CLIMB_ON or more over the last CLIMB_S;
// - wave when the air is calm against the thermals (the vertical turbulence below WAVE_TURB of the flight's
//   thermals, THERMAL_TURB before one) and the flight mostly straight (STRAIGHT_SHARE of the time over TAU_STRAIGHT
//   below STRAIGHT); ridge otherwise. Ridge turns into wave as the glider gets into it, wave into ridge by
//   RIDGE_TURB of rougher air;
// - back to cruise below CLIMB_OFF over CLIMB_S, or with the wind below WIND_OFF.
// Circling in a ridge or wave phase is no thermal: the CirclingDetector moves the cruise phases only.
//
// 10 Hz, pure computation.
//
class SoaringDetector
{
public:
    struct Input {
        uint32_t t_ms;
        pascal_t ps;
        mps_t    tas;
        rps_t    omega;
        mps_t    wind;     // the wind's speed, 0 when not valid
        gee_t    turb;     // the vertical turbulence (Turbulence)
    };

    static constexpr mps_t WIND_ON = Units::kmh_to_mps(30.f);
    static constexpr mps_t WIND_OFF = Units::kmh_to_mps(25.f);
    static constexpr int CLIMB_S = 60;
    static constexpr mps_t CLIMB_ON = 0.3f;
    static constexpr mps_t CLIMB_OFF = -0.5f;
    static constexpr gee_t THERMAL_TURB = 0.10f;
    static constexpr second_t TAU_THERMAL_TURB = 600.f;
    static constexpr float WAVE_TURB = 0.5f, RIDGE_TURB = 0.7f;
    static constexpr rps_t STRAIGHT = Units::deg_to_rad(4.f);
    static constexpr second_t TAU_STRAIGHT = 120.f;
    static constexpr float STRAIGHT_SHARE = 0.5f;

    explicit SoaringDetector(FlightPhase &fp) : _fp(fp) {}
    void reset();
    void step(const Input &in);

    mps_t climb() const { return _climb; }              // over the last CLIMB_S, 0 before
    float turbRatio() const { return _turb / _th_turb; } // the vertical turbulence over the thermals'
    float straight() const { return _straight; }

private:
    static constexpr int RING = CLIMB_S + 1;

    FlightPhase &_fp;
    uint32_t _sec_t0 = 0;
    int _sec_n = 0;
    float _ps_sum = 0.f, _tas2_sum = 0.f, _w_max = 0.f;
    int _n = 0;                // seconds in the ring
    int _k = 0;
    float _e[RING] = {};
    mps_t _climb = 0.f;
    gee_t _turb = 0.f;
    gee_t _th_turb = THERMAL_TURB;
    float _straight = 0.f;
};
