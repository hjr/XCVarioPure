/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "GLoadTracker.h"

#include "sensor/imu/Accelerometer.h"
#include "sensor/press_diff/AirspeedSensor.h"
#include "setup/SetupNG.h"
#include "sensor.h"

#include <algorithm>

GLoadTracker gLoad;

void GLoadTracker::second(bool airborne)
{
    if ( ! accSensor ) {
        return;
    }
    // the last second, newest first
    Peak hi{ -1000.f, 0.f }, lo{ 1000.f, 0.f };
    mps_t ias_max = 0.f;
    const float tas_per = tas_per_ias.get();
    const int n = 1000 / accSensor->getNominalDutyCycleMS();
    for ( int i = 0; i < n; i++ ) {
        const vector_f &a = accSensor->getIdx(i);
        if ( a.x == 0.f && a.y == 0.f && a.z == 0.f ) {
            continue; // not filled yet after the boot
        }
        const gee_t g = -a.z;
        const mps_t ias_i = asSensor ? Units::pascal_to_mps(std::max(asSensor->getIdx(i), 0.f)) : 0.f;
        ias_max = std::max(ias_max, ias_i);
        if ( g > hi.g ) { hi = { g, ias_i * tas_per }; }
        if ( g < lo.g ) { lo = { g, ias_i * tas_per }; }
    }
    if ( hi.g < lo.g ) {
        return;
    }
    record(hi.g, lo.g, ias_max);
    _sec_max[_head] = hi;
    _sec_min[_head] = lo;
    _head = (_head + 1) % WINDOW_S;
    window();

    if ( airborne && ! _was_airborne ) {
        // airborne is known some seconds after the takeoff: the window still holds the launch
        _flight_max = _recent_max;
        _flight_min = _recent_min;
    }
    else {
        if ( hi.g > _flight_max.g ) { _flight_max = hi; }
        if ( lo.g < _flight_min.g ) { _flight_min = lo; }
    }
    _was_airborne = airborne;
}

void GLoadTracker::window()
{
    Peak hi = _sec_max[0], lo = _sec_min[0];
    for ( int i = 1; i < WINDOW_S; i++ ) {
        if ( _sec_max[i].g > hi.g ) { hi = _sec_max[i]; }
        if ( _sec_min[i].g < lo.g ) { lo = _sec_min[i]; }
    }
    _recent_max = hi;
    _recent_min = lo;
}

// the recorded peaks, flashed by the lazy commit
void GLoadTracker::record(gee_t g_max, gee_t g_min, mps_t ias_max)
{
    if ( g_max > gload_pos_max.get() ) {
        gload_pos_max.set(g_max);
    }
    if ( g_min < gload_neg_max.get() ) {
        gload_neg_max.set(g_min);
    }
    if ( ias_max > airspeed_max.get() ) {
        airspeed_max.set(ias_max);
    }
}
