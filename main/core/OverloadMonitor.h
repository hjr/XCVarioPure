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

// The overload events of the aerobatic log, on 10 Hz samples of the load factor and the IAS:
// - outside the G envelope for more than G_MIN_MS: up to VA the limits at VA, above VA the limits at VNE;
// - above VNE for more than VNE_MIN_MS.
// Both run apart, so one sample can end two events.
class OverloadDetector
{
public:
    static constexpr uint32_t G_MIN_MS = 300;
    static constexpr uint32_t VNE_MIN_MS = 1000;

    struct Envelope {
        mps_t va, vne;          // va 0: the VNE limits hold at every speed
        gee_t pos_va, neg_va;   // the limits up to VA
        gee_t pos_vne, neg_vne; // the limits above VA
    };
    struct Event {
        bool     vne;          // false: the G envelope
        uint32_t start_ms;
        uint32_t duration_ms;
        gee_t    g_peak;       // G: the G furthest beyond its limit; VNE: the G furthest from 1 G
        mps_t    ias_peak;
    };

    // one sample; returns the number of events that ended with it, written to out
    int step(uint32_t t_ms, uint32_t dt_ms, gee_t g, mps_t ias, const Envelope &env, Event out[2]);
    void reset();

private:
    struct Run {
        bool     on = false;
        Event    ev = {};
        float    peak = 0.f; // the measure g_peak is chosen by
        void start(bool vne, uint32_t t_ms);
        void add(uint32_t dt_ms, float measure, gee_t g, mps_t ias);
    };
    Run _g, _vne;
};

// The aerobatic overload log on the device: once a second in the background task, on the 10 Hz histories of the
// accelerometer and the airspeed since the last call. It runs only with an envelope set by its token. After a landing
// with an event the alarm (message and tone) repeats until it is acknowledged in the setup.
class OverloadMonitor
{
public:
    void second(uint32_t now_ms);
    static bool active();
    static void acknowledge();

private:
    OverloadDetector _det;
    uint32_t _last_ms = 0;      // the last accelerometer sample taken
    bool     _was_airborne = false;
    bool     _flight_event = false;
    uint32_t _alarm_ms = 0;     // the alarm's last repetition
};

extern OverloadMonitor overloadMonitor;
