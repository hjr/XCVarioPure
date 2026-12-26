/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "LaunchDetector.h"

#include "logdefnone.h"

#include <algorithm>
#include <cmath>

// ISA pressure altitude
static meter_t altitude(pascal_t ps)
{
    return Units::T0divL * (1.f - std::pow(ps / Units::P0, 1.f / Units::g0divRxL));
}

void LaunchDetector::reset()
{
    _state = State::START;
    _sec_n = 0;
    _k = 0;
}

float LaunchDetector::steadyRatio() const
{
    if ( _v_ms <= 0.f || _steady_n == 0 ) {
        return 0.f;
    }
    return (float)(_steady_sum / _steady_n) / _v_ms;
}

void LaunchDetector::step(const Input &in)
{
    if ( _sec_n == 0 ) {
        _sec_t0 = in.t_ms;
        _d_sum = _ias_sum = _ps_sum = _tas2_sum = 0.f;
        _pitch_max = -10.f;
    }
    _d_sum += in.acc_x - std::sin(in.pitch);
    _ias_sum += in.ias;
    _ps_sum += in.ps;
    _tas2_sum += in.tas * in.tas;
    _pitch_max = std::max(_pitch_max, in.pitch);
    _sec_n++;
    if ( in.t_ms - _sec_t0 >= 1000 ) {
        second(in);
        _sec_n = 0;
    }
}

// once a second
void LaunchDetector::second(const Input &in)
{
    const int k = _k++;
    const int i = k % RING;
    // the TAS jitters by a few km/h: one sample would move the energy height by metres
    _e[i] = altitude(_ps_sum / _sec_n) + _tas2_sum / _sec_n / (2.f * Units::g0);
    _d[i] = _d_sum / _sec_n;
    _ias[i] = _ias_sum / _sec_n;
    _pmax[i] = _pitch_max;
    _t[i] = in.t_ms;

    switch ( _state ) {
    case State::START:
        // the first second tells whether the flight starts on ground
        if ( in.airborne ) {
            _state = State::FREE;
            _fp.propose(Phase::CRUISE, PhaseSource::LAUNCH, in.t_ms);
        }
        else {
            _state = State::GROUND;
            _k_ground = k;
        }
        return;
    case State::GROUND:
        if ( in.airborne && k - _k_ground < MIN_GROUND_S ) {
            _state = State::FREE;
            _fp.propose(Phase::CRUISE, PhaseSource::LAUNCH, in.t_ms);
        }
        else if ( in.airborne ) {
            _state = State::CLIMB;
            _k_air = k;
            _t_air = in.t_ms;
            _peak5 = 0.f;
            _steady_sum = 0.;
            _steady_n = 0;
            // the pitch of the seconds before airborne counts: a winch pulls up right after lift off
            _launch_pmax = -10.f;
            for ( int j = std::max(0, k - 10); j <= k; j++ ) {
                _launch_pmax = std::max(_launch_pmax, ring(_pmax, j));
            }
            _fp.propose(Phase::LAUNCH, PhaseSource::LAUNCH, in.t_ms - AIRBORNE_DELAY_MS);
        }
        return;
    case State::FREE:
        if ( ! in.airborne ) {
            _state = State::GROUND;
            _k_ground = k;
            _fp.propose(Phase::GROUND, PhaseSource::AIRBORNE, in.t_ms);
        }
        return;
    case State::CLIMB:
        break;
    }

    if ( ! in.airborne ) {
        // an aborted launch
        _state = State::GROUND;
        _k_ground = k;
        _fp.propose(Phase::GROUND, PhaseSource::AIRBORNE, in.t_ms);
        return;
    }
    const int s = k - _k_air;   // seconds since airborne
    if ( s <= 90 ) {
        _launch_pmax = std::max(_launch_pmax, _pitch_max);
    }
    if ( s >= 5 && s <= 40 ) {
        _peak5 = std::max(_peak5, (_e[i] - ring(_e, k - 5)) / 5.f);
    }
    // the steady climb: from 30 s after airborne, without the last 30 s
    if ( s >= 60 ) {
        _steady_sum += ring(_ias, k - 30);
        _steady_n++;
    }

    const bool winch = _peak5 >= WINCH_PEAK && _launch_pmax >= WINCH_PITCH;
    if ( winch ) {
        if ( s > 5 && (_e[i] - ring(_e, k - 5)) / 5.f < 0.25f * _peak5 ) {
            release(k, 8, LaunchType::WINCH);
        }
        return;
    }
    if ( s < 20 ) {
        return;
    }
    const bool tow = steadyRatio() >= TOW_RATIO;
    bool end = (_e[i] - ring(_e, k - 20)) / 20.f < END_CLIMB || s >= MAX_LAUNCH_S;
    if ( ! end && tow && s >= 50 ) {
        float sum = 0.f;
        for ( int j = k - 19; j <= k; j++ ) {
            sum += ring(_ias, j);
        }
        end = sum / 20.f < TOW_END_RATIO * _v_ms;
    }
    if ( end ) {
        const LaunchType t = _v_ms <= 0.f || _steady_n == 0 ? LaunchType::UNKNOWN : (tow ? LaunchType::TOW : LaunchType::SELF);
        release(k, 30, t);
    }
}

// the release: the steepest 2 s drop of the 1 s means of acc_x - sin(pitch) in the window before k_end, else the
// window's middle
void LaunchDetector::release(int k_end, int window, LaunchType type)
{
    const int lo = std::max(_k_air, k_end - std::min(window, RING - 3));
    int k_rel = k_end - window / 2;
    float steepest = -0.05f;
    for ( int j = lo; j + 2 <= k_end; j++ ) {
        const float drop = ring(_d, j + 2) - ring(_d, j);
        if ( drop < steepest ) {
            steepest = drop;
            k_rel = j + 1;
        }
    }
    k_rel = std::max(k_rel, _k_air);
    const int r = k_rel % RING;
    _state = State::FREE;
    ESP_LOGI(FNAME, "release %s %d s after airborne, dip %.2f g", FlightPhase::name(type), k_rel - _k_air, steepest);
    _fp.setLaunch(type, _t_air - AIRBORNE_DELAY_MS, _t[r], _e[r]);
    _fp.propose(Phase::CRUISE, PhaseSource::LAUNCH, _t[r]);
}
