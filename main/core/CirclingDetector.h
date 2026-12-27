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
// Circling, and whether it climbs: cruise, search (circling without a climb) and thermal, after the release.
//
// - circling begins with a turn of ENTRY_TURN in one direction at more than OMEGA_ON (the yaw rate, low passed),
//   weaker turns of up to GAP_MS within; it is dated back to the start of that turn;
// - it ends after EXIT_MS below OMEGA_OFF, dated back to the last turn above OMEGA_ON (the low pass lags): a
//   reversal to center the thermal stays in;
// - the climb is the total energy height's (pressure altitude + TAS²/2g) over the last full circle, at the entry
//   over the turn so far: thermal from CLIMB_ENTRY, then thermal and search by CLIMB_ON and CLIMB_OFF.
//
// A finished thermal goes to FlightPhase::setThermal() before the change it ends with. 10 Hz, pure computation.
//
class CirclingDetector
{
public:
    struct Input {
        uint32_t t_ms;
        pascal_t ps;            // static pressure
        mps_t    tas;
        rps_t    omega;         // yaw rate about NED down, positive in a right turn
    };

    static constexpr rps_t OMEGA_ON = Units::deg_to_rad(5.f);
    static constexpr rps_t OMEGA_OFF = Units::deg_to_rad(3.f);
    static constexpr second_t TAU_OMEGA = 2.f;
    static constexpr rad_t ENTRY_TURN = Units::deg_to_rad(300.f);
    static constexpr int GAP_MS = 4000;
    static constexpr int EXIT_MS = 10000;
    static constexpr mps_t CLIMB_ENTRY = 0.f;
    static constexpr mps_t CLIMB_ON = 0.2f;
    static constexpr mps_t CLIMB_OFF = -0.3f;

    explicit CirclingDetector(FlightPhase &fp) : _fp(fp) {}
    void reset();
    void step(const Input &in);

    bool circling() const { return _circling; }
    mps_t circleClimb() const { return _climb; }    // over the last full circle, 0 before one
    meter_t energyHeight() const { return _e_now; } // the last second's, pressure altitude + TAS²/2g

private:
    static constexpr int RING = 64;                 // seconds, two slow circles

    void second(const Input &in);
    void endThermal(uint32_t t_ms, float e);
    int idx(int k) const { return ((k % RING) + RING) % RING; }

    FlightPhase &_fp;
    bool _active = false;          // after the release, in a phase this detector moves
    uint32_t _last_ms = 0;
    rps_t _w = 0.f;                // the low passed yaw rate
    double _psi = 0.;              // the yaw rate's integral, unwrapped [rad]
    // the second's means; per second the energy height, heading and time
    uint32_t _sec_t0 = 0;
    int _sec_n = 0;
    float _ps_sum = 0.f, _tas2_sum = 0.f;
    int _k = 0;
    float _e[RING] = {};
    double _h[RING] = {};
    uint32_t _t[RING] = {};
    float _e_now = 0.f;
    // the turn that may become a circling
    bool _run = false;
    int8_t _run_sign = 0;
    uint32_t _run_t = 0, _weak_since = 0;
    double _run_psi = 0.;
    float _run_e = 0.f;
    // circling
    bool _circling = false;
    int _k_circ = 0;               // the first second of the circling
    uint32_t _straight_since = 0;
    uint32_t _turn_ms = 0;         // the last cycle turning above OMEGA_ON, before the straight
    float _turn_e = 0.f;
    mps_t _climb = 0.f;
    // the running thermal
    uint32_t _th_t = 0;
    float _th_e = 0.f;
};
