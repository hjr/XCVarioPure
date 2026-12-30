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

// One flight, as the flight book keeps it.
struct FlightRecord {
    enum : uint8_t { TIME_UNKNOWN = 0x01, OVERLOAD = 0x02 };
    uint32_t takeoff_utc;  // seconds since 1970, 0 without a GNSS time in that boot
    uint16_t duration_s;
    int16_t  g_max_cg;     // centi g
    int16_t  g_min_cg;
    uint16_t tas_max_dms;  // 0.1 m/s
    uint8_t  events;       // overload events in the flight
    uint8_t  flags;
    uint16_t reserved;
};
static_assert(sizeof(FlightRecord) == 16, "the NVS record layout");

// The flight book: the last CAPACITY flights in their own NVS namespace, which the factory reset of the settings
// leaves alone. A flight goes in at the landing, from the airborne state: takeoff after 11 s above the stall speed
// (AirspeedSensor counts at 1 Hz), landing after 11 s below it and at rest. A reboot in flight starts a new flight.
class FlightBook
{
public:
    static constexpr int CAPACITY = 50;

    // background task, once a second: the G extremes and the TAS of that second; writes NVS at the landing
    void step(uint32_t now_ms, bool airborne, gee_t g_max, gee_t g_min, mps_t tas);

    // any task, from NVS: the number of flights, and flight i, 0 the latest
    int count() const;
    bool read(int i, FlightRecord &r) const;

private:
    struct Peaks {
        gee_t g_max, g_min;
        mps_t tas_max;
        void start(gee_t gx, gee_t gn, mps_t tas) { g_max = gx; g_min = gn; tas_max = tas; }
        void add(gee_t gx, gee_t gn, mps_t tas);
        void add(const Peaks &p) { add(p.g_max, p.g_min, p.tas_max); }
    };
    void store(const FlightRecord &r);

    bool     _flying = false;
    uint32_t _takeoff_ms = 0;
    Peaks    _air = {};
    // on the ground the peaks of the current and the last GROUND_BUCKET_MS: the launch before the airborne state
    Peaks    _ground[2] = {};
    uint32_t _bucket_ms = 0;
};

extern FlightBook flightBook;
