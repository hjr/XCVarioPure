/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "SoaringDetector.h"

#include <cmath>

// ISA pressure altitude
static meter_t altitude(pascal_t ps)
{
    return Units::T0divL * (1.f - std::pow(ps / Units::P0, 1.f / Units::g0divRxL));
}

void SoaringDetector::reset()
{
    _sec_t0 = 0;
    _sec_n = 0;
    _ps_sum = _tas2_sum = _w_max = 0.f;
    _n = _k = 0;
    _climb = 0.f;
    _turb = 0.f;
    _th_turb = THERMAL_TURB;
    _straight = 0.f;
}

void SoaringDetector::step(const Input &in)
{
    const Phase p = _fp.phase();
    if ( ! FlightPhase::freeFlight(p) ) {
        if ( _n ) {
            reset();
        }
        return;
    }
    _turb = in.turb;
    if ( p == Phase::THERMAL ) {
        _th_turb += (in.turb - _th_turb) * 0.1f / TAU_THERMAL_TURB;
    }
    // the second's means and its strongest turn
    if ( _sec_n == 0 ) {
        _sec_t0 = in.t_ms;
    }
    _ps_sum += in.ps;
    _tas2_sum += in.tas * in.tas;
    _w_max = std::fmax(_w_max, std::fabs(in.omega));
    if ( ++_sec_n < 10 && in.t_ms - _sec_t0 < 1000 ) {
        return;
    }
    const float e = altitude(_ps_sum / _sec_n) + _tas2_sum / _sec_n / (2.f * Units::g0);
    _straight += ((_w_max < STRAIGHT ? 1.f : 0.f) - _straight) / TAU_STRAIGHT;
    _sec_n = 0;
    _ps_sum = _tas2_sum = _w_max = 0.f;
    _k = (_k + 1) % RING;
    _e[_k] = e;
    if ( _n < RING ) {
        _n++;
    }
    if ( _n < RING ) {
        return;
    }
    _climb = (e - _e[(_k + 1) % RING]) / CLIMB_S;

    const bool wave = turbRatio() < WAVE_TURB && _straight >= STRAIGHT_SHARE;
    // the pilot's S-turns in wave leave the straight share low for minutes: only rougher air ends a wave
    const bool ridge = turbRatio() >= RIDGE_TURB;
    if ( p == Phase::CRUISE ) {
        if ( in.wind >= WIND_ON && _climb >= CLIMB_ON ) {
            _fp.propose(wave ? Phase::WAVE : Phase::RIDGE, PhaseSource::SOARING, in.t_ms);
        }
    }
    else if ( p == Phase::RIDGE || p == Phase::WAVE ) {
        if ( _climb < CLIMB_OFF || in.wind < WIND_OFF ) {
            _fp.propose(Phase::CRUISE, PhaseSource::SOARING, in.t_ms);
        }
        else if ( p == Phase::RIDGE && wave ) {
            _fp.propose(Phase::WAVE, PhaseSource::SOARING, in.t_ms);
        }
        else if ( p == Phase::WAVE && ridge ) {
            _fp.propose(Phase::RIDGE, PhaseSource::SOARING, in.t_ms);
        }
    }
}
