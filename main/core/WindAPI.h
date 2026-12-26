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
// The hook for the internal wind estimation.
//
// WindAPI::create() lives in WindFactory.cpp and picks the implementation at link time: the public
// build uses the historic CircleWind, an overlay replaces WindFactory.cpp with its own estimator.
// Results go to the black board only (synoptic_wind, inst_wind).
//
class WindAPI
{
public:
    virtual ~WindAPI() = default;

    // Create and initialize the wind estimation, nullptr on failure
    static WindAPI* create();
    // Tear down, the implementation decides how (e.g. through the sensor registry)
    virtual void release() = 0;

    // A valid GNSS ground velocity, called from the NMEA task right on arrival; fix_ms: the fix's UTC in ms of the
    // day, UINT32_MAX for unknown
    static constexpr uint32_t FIX_UNKNOWN = UINT32_MAX;
    virtual void gnssVelocity(mps_t gnd_speed, rad_t gnd_course, uint32_t fix_ms = FIX_UNKNOWN) = 0;

    // Background task jobs, called from the background task; nothing to do by default
    virtual void backgroundSample() {}              // a sample queued by the estimator itself
    virtual void gnssConstellation(int numSat) {}   // the number of satellites changed
    virtual void gnssTimeout() {}                   // no GNSS fix for a while

    // Offers the circling wind settings in the menu
    virtual bool circlingSetup() const { return false; }

    virtual const char* getStatus() const = 0;
    // One line of the status page into buf, idx counts from 0; false past the last line. Menu task.
    virtual bool statusLine(int idx, char *buf, int len) = 0;
};

// nullptr when the internal wind estimation is off, or not available
extern WindAPI *windFilter;
