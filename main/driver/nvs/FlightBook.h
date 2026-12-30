/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "math/Units.h"

#include <cstddef>
#include <cstdint>

// One flight, as the flight book keeps it.
struct FlightRecord {
    enum : uint8_t { TIME_UNKNOWN = 0x01, OVERLOAD = 0x02, FACTORY_RESET = 0x04 };
    uint32_t takeoff_utc;  // seconds since 1970, 0 without a GNSS time in that boot
    uint16_t duration_s;
    int16_t  g_max_cg;     // centi g
    int16_t  g_min_cg;
    uint16_t tas_max_dms;  // 0.1 m/s
    uint8_t  events;       // overload events in the flight
    uint8_t  flags;
    uint16_t seq;          // the flight's number, the events refer to it
};
static_assert(sizeof(FlightRecord) == 16, "the NVS record layout");

// One overload: outside the G envelope for more than 300 ms, or above VNE for more than 1 s.
struct OverloadEvent {
    enum : uint8_t { TIME_UNKNOWN = 0x01, G_LOAD = 0x02, VNE = 0x04 };
    uint32_t start_utc;    // seconds since 1970, 0 without a GNSS time
    uint32_t duration_ms;
    int16_t  g_peak_cg;    // the G furthest beyond its limit (VNE: furthest from 1 G), centi g
    uint16_t ias_peak_dms; // 0.1 m/s
    uint16_t flight_seq;   // the flight it happened in, 0 none
    uint8_t  start_ds;     // tenths of the start second
    uint8_t  flags;
};
static_assert(sizeof(OverloadEvent) == 16, "the NVS record layout");

// The flight book: the last CAPACITY flights and the last CAPACITY overload events in their own NVS namespace,
// which the factory reset of the settings leaves alone. A flight goes in at the landing, from the airborne state:
// takeoff after 11 s above the stall speed (AirspeedSensor counts at 1 Hz), landing after 11 s below it and at rest.
// A reboot in flight starts a new flight.
class FlightBook
{
public:
    static constexpr int CAPACITY = 50;

    // background task, once a second: the G extremes and the TAS of that second; writes NVS at the landing
    void step(uint32_t now_ms, bool airborne, gee_t g_max, gee_t g_min, mps_t tas);
    // background task: an overload, stored at once and counted to the running flight
    void addEvent(OverloadEvent e);
    // a factory reset goes in as a flight of 88 s
    void logFactoryReset();

    // any task, from NVS: the number of flights, and flight i, 0 the latest; the same for the events
    int count() const;
    bool read(int i, FlightRecord &r) const;
    int eventCount() const;
    bool readEvent(int i, OverloadEvent &e) const;

private:
    struct Peaks {
        gee_t g_max, g_min;
        mps_t tas_max;
        void start(gee_t gx, gee_t gn, mps_t tas) { g_max = gx; g_min = gn; tas_max = tas; }
        void add(gee_t gx, gee_t gn, mps_t tas);
        void add(const Peaks &p) { add(p.g_max, p.g_min, p.tas_max); }
    };
    void store(const FlightRecord &r);
    uint16_t nextSeq();
    static bool ringWrite(const char *index_key, char prefix, const void *rec, size_t len);
    static int ringCount(const char *index_key);
    static bool ringRead(const char *index_key, char prefix, int i, void *rec, size_t len);

    bool     _flying = false;
    uint16_t _seq = 0;       // of the running flight
    uint8_t  _events = 0;    // of the running flight
    uint32_t _takeoff_ms = 0;
    Peaks    _air = {};
    // on the ground the peaks of the current and the last GROUND_BUCKET_MS: the launch before the airborne state
    Peaks    _ground[2] = {};
    uint32_t _bucket_ms = 0;
};

extern FlightBook flightBook;
