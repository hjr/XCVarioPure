/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "FlightPhase.h"

#include "logdefnone.h"

FlightPhase flightPhase;

void FlightPhase::reset()
{
    _phase = Phase::GROUND;
    _since_ms = 0;
    _launch = LaunchType::UNKNOWN;
    _takeoff_ms = _release_ms = 0;
    _release_alt = 0.f;
    _thermal = Thermal();
    _thermals = 0;
}

// A launch starts on ground only. Anything airborne follows from the ground as well: a log or a reboot in flight
// starts with no launch. Circling moves nothing on ground nor in the launch: an aerotow circles too.
bool FlightPhase::allowed(Phase from, Phase to, PhaseSource src)
{
    if ( from == to || to == Phase::NUM ) {
        return false;
    }
    if ( (src == PhaseSource::CIRCLING || src == PhaseSource::SOARING)
        && (from == Phase::GROUND || from == Phase::LAUNCH) ) {
        return false;
    }
    if ( to == Phase::LAUNCH ) {
        return from == Phase::GROUND;
    }
    return true;
}

bool FlightPhase::propose(Phase to, PhaseSource src, uint32_t t_ms)
{
    if ( ! allowed(_phase, to, src) ) {
        return false;
    }
    if ( t_ms < _since_ms ) {
        t_ms = _since_ms;
    }
    const Change c{ _phase, to, src, t_ms };
    if ( to == Phase::LAUNCH || _phase == Phase::GROUND ) {
        // a new flight
        _launch = LaunchType::UNKNOWN;
        _takeoff_ms = t_ms;
        _release_ms = 0;
        _release_alt = 0.f;
        _thermal = Thermal();
        _thermals = 0;
    }
    _phase = to;
    _since_ms = t_ms;
    _changes++;
    ESP_LOGI(FNAME, "phase %s -> %s at %u", name(c.from), name(to), (unsigned)t_ms);
    for ( Listener l : _listeners ) {
        if ( l ) {
            l(c, *this);
        }
    }
    return true;
}

void FlightPhase::setLaunch(LaunchType t, uint32_t takeoff_ms, uint32_t release_ms, meter_t release_alt)
{
    _launch = t;
    _takeoff_ms = takeoff_ms;
    _release_ms = release_ms;
    _release_alt = release_alt;
}

void FlightPhase::setThermal(uint32_t start_ms, uint32_t end_ms, meter_t base, meter_t gain, mps_t climb)
{
    _thermal = { start_ms, end_ms, base, gain, climb };
    _thermals++;
}

bool FlightPhase::addListener(Listener l)
{
    for ( Listener &s : _listeners ) {
        if ( s == l ) {
            return true;
        }
        if ( ! s ) {
            s = l;
            return true;
        }
    }
    return false;
}

const char* FlightPhase::name(Phase p)
{
    static const char *const N[] = { "ground", "launch", "cruise", "search", "thermal", "ridge", "wave", "street",
                                     "final glide", "landing" };
    static_assert(sizeof(N) / sizeof(N[0]) == (int)Phase::NUM);
    return p < Phase::NUM ? N[(int)p] : "?";
}

const char* FlightPhase::name(LaunchType t)
{
    switch ( t ) {
    case LaunchType::WINCH: return "winch";
    case LaunchType::TOW:   return "tow";
    case LaunchType::SELF:  return "self";
    default:                return "unknown";
    }
}
