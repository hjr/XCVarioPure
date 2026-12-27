/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "CirclingDetector.h"

#include "logdefnone.h"

#include <algorithm>
#include <cmath>

// ISA pressure altitude
static meter_t altitude(pascal_t ps)
{
    return Units::T0divL * (1.f - std::pow(ps / Units::P0, 1.f / Units::g0divRxL));
}

static bool moves(Phase p)
{
    return p == Phase::CRUISE || p == Phase::SEARCH || p == Phase::THERMAL;
}

void CirclingDetector::reset()
{
    _active = false;
    _last_ms = 0;
    _w = 0.f;
    _psi = 0.;
    _sec_n = 0;
    _k = 0;
    _run = _circling = false;
    _straight_since = 0;
    _climb = 0.f;
}

void CirclingDetector::endThermal(uint32_t t_ms, float e)
{
    const float dur = (t_ms - _th_t) * 0.001f;
    const meter_t gain = e - _th_e;
    _fp.setThermal(_th_t, t_ms, _th_e, gain, dur > 1.f ? gain / dur : 0.f);
}

void CirclingDetector::step(const Input &in)
{
    if ( ! moves(_fp.phase()) ) {
        if ( _active ) {
            reset();
        }
        return;
    }
    if ( ! _active ) {
        _active = true;
        _e_now = altitude(in.ps) + in.tas * in.tas / (2.f * Units::g0);
    }
    const float dt = _last_ms && in.t_ms > _last_ms ? std::min((in.t_ms - _last_ms) * 0.001f, 0.5f) : 0.1f;
    _last_ms = in.t_ms;
    _w += (in.omega - _w) * dt / (TAU_OMEGA + dt);
    _psi += in.omega * dt;

    if ( _sec_n == 0 ) {
        _sec_t0 = in.t_ms;
        _ps_sum = _tas2_sum = 0.f;
    }
    _ps_sum += in.ps;
    _tas2_sum += in.tas * in.tas;
    _sec_n++;
    if ( in.t_ms - _sec_t0 >= 1000 ) {
        second(in);
        _sec_n = 0;
    }

    const rps_t w = std::fabs(_w);
    if ( ! _circling ) {
        if ( w > OMEGA_ON ) {
            const int8_t s = _w > 0.f ? 1 : -1;
            if ( ! _run || s != _run_sign ) {
                _run = true;
                _run_sign = s;
                _run_t = in.t_ms;
                _run_psi = _psi;
                _run_e = _e_now;
            }
            _weak_since = 0;
        }
        else if ( _run ) {
            if ( ! _weak_since ) {
                _weak_since = in.t_ms;
            }
            else if ( in.t_ms - _weak_since > (uint32_t)GAP_MS ) {
                _run = false;
            }
        }
        if ( _run && std::fabs(_psi - _run_psi) >= ENTRY_TURN ) {
            const float dur = (in.t_ms - _run_t) * 0.001f;
            _climb = dur > 1.f ? (_e_now - _run_e) / dur : 0.f;
            _circling = true;
            _k_circ = _k;
            _straight_since = 0;
            _turn_ms = in.t_ms;
            _turn_e = _e_now;
            if ( _climb >= CLIMB_ENTRY ) {
                _th_t = _run_t;
                _th_e = _run_e;
                _fp.propose(Phase::THERMAL, PhaseSource::CIRCLING, _run_t);
            }
            else {
                _fp.propose(Phase::SEARCH, PhaseSource::CIRCLING, _run_t);
            }
        }
        return;
    }

    if ( ! _straight_since && std::fabs(in.omega) > OMEGA_ON ) {
        _turn_ms = in.t_ms;
        _turn_e = _e_now;
    }
    if ( w < OMEGA_OFF ) {
        if ( ! _straight_since ) {
            _straight_since = in.t_ms;
        }
        else if ( in.t_ms - _straight_since >= (uint32_t)EXIT_MS ) {
            if ( _fp.phase() == Phase::THERMAL ) {
                endThermal(_turn_ms, _turn_e);
            }
            _fp.propose(Phase::CRUISE, PhaseSource::CIRCLING, _turn_ms);
            _circling = _run = false;
            _climb = 0.f;
        }
    }
    else {
        _straight_since = 0;
    }
}

// once a second: the energy height, and while circling the climb over the last full circle
void CirclingDetector::second(const Input &in)
{
    const int k = _k++;
    _e_now = altitude(_ps_sum / _sec_n) + _tas2_sum / _sec_n / (2.f * Units::g0);
    _e[idx(k)] = _e_now;
    _h[idx(k)] = _psi;
    _t[idx(k)] = in.t_ms;
    if ( ! _circling || _straight_since ) {
        return;
    }
    const int first = std::max(_k_circ, k - RING + 1);
    for ( int j = k - 1; j >= first; j-- ) {
        if ( std::fabs(_psi - _h[idx(j)]) < 2. * M_PI ) {
            continue;
        }
        _climb = (_e_now - _e[idx(j)]) / ((in.t_ms - _t[idx(j)]) * 0.001f);
        if ( _fp.phase() == Phase::THERMAL && _climb < CLIMB_OFF ) {
            endThermal(in.t_ms, _e_now);
            _fp.propose(Phase::SEARCH, PhaseSource::CIRCLING, in.t_ms);
        }
        else if ( _fp.phase() == Phase::SEARCH && _climb > CLIMB_ON ) {
            // the thermal began with the circle that climbed
            _th_t = _t[idx(j)];
            _th_e = _e[idx(j)];
            _fp.propose(Phase::THERMAL, PhaseSource::CIRCLING, _th_t);
        }
        break;
    }
}
