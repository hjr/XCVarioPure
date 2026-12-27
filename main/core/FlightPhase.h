/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "math/Units.h"

#include <cstdint>

//
// The flight phase: one value and a few attributes, kept in one place.
//
// Detectors only propose a phase; the change itself, its rules and its bookkeeping happen here. Every accepted
// change is passed to the listeners at once, in the proposing task's context (the sensor task): they must be quick
// and post to a queue for anything slow. No allocation, fixed listener slots.
//
// A detector may date a change back, e.g. the release, found seconds after it happened.
//
enum class Phase : uint8_t {
    GROUND,         // not airborne
    LAUNCH,         // winch, aerotow or self launch, until the release
    CRUISE,         // straight flight between climbs
    SEARCH,         // circling without a climb
    THERMAL,        // circling in a climb
    RIDGE,          // climbing along a ridge
    WAVE,           // climbing in wave
    STREET,         // climbing straight along an updraft line
    FINAL_GLIDE,
    LANDING,        // the approach
    NUM
};

enum class LaunchType : uint8_t { UNKNOWN, WINCH, TOW, SELF };

// who proposed a change
enum class PhaseSource : uint8_t { AIRBORNE, LAUNCH, CIRCLING, SOARING, PILOT };

class FlightPhase
{
public:
    struct Change {
        Phase from, to;
        PhaseSource source;
        uint32_t t_ms;      // when it happened, Clock::getMillis()
    };
    using Listener = void (*)(const Change &c, const FlightPhase &fp);
    static constexpr int MAX_LISTENERS = 4;

    void reset();   // on ground, nothing known

    // true when accepted; t_ms when it happened, not before the current phase began
    bool propose(Phase to, PhaseSource src, uint32_t t_ms);

    Phase phase() const { return _phase; }
    uint32_t since() const { return _since_ms; }
    bool airborne() const { return _phase != Phase::GROUND; }
    // after the release and before the approach: where the S2F auto switch may go to cruise
    static bool freeFlight(Phase p) { return p != Phase::GROUND && p != Phase::LAUNCH && p != Phase::LANDING; }
    uint16_t changes() const { return _changes; } // counts the accepted changes

    // the launch, set by the launch detector before it proposes the end of the launch
    void setLaunch(LaunchType t, uint32_t takeoff_ms, uint32_t release_ms, meter_t release_alt);
    LaunchType launch() const { return _launch; }
    uint32_t takeoffMs() const { return _takeoff_ms; }
    uint32_t releaseMs() const { return _release_ms; }  // 0 until released
    meter_t releaseAlt() const { return _release_alt; } // pressure altitude
    bool released() const { return _release_ms != 0; }

    // the last finished thermal, set by the circling detector before it proposes the change that ends it
    struct Thermal {
        uint32_t start_ms = 0, end_ms = 0;
        meter_t  base = 0.f;            // total energy height at the start (pressure altitude + TAS²/2g)
        meter_t  gain = 0.f;            // of the total energy height
        mps_t    climb = 0.f;           // gain over the time
    };
    void setThermal(uint32_t start_ms, uint32_t end_ms, meter_t base, meter_t gain, mps_t climb);
    const Thermal& lastThermal() const { return _thermal; }
    uint16_t thermals() const { return _thermals; } // of the flight

    bool addListener(Listener l);

    static const char* name(Phase p);
    static const char* name(LaunchType t);

private:
    static bool allowed(Phase from, Phase to, PhaseSource src);

    Phase _phase = Phase::GROUND;
    uint32_t _since_ms = 0;
    uint16_t _changes = 0;
    LaunchType _launch = LaunchType::UNKNOWN;
    uint32_t _takeoff_ms = 0;
    uint32_t _release_ms = 0;
    meter_t _release_alt = 0.f;
    Thermal _thermal;
    uint16_t _thermals = 0;
    Listener _listeners[MAX_LISTENERS] = {};
};

extern FlightPhase flightPhase;
