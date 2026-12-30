/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "OverloadMonitor.h"

#include "driver/nvs/FlightBook.h"
#include "driver/audio/ESPAudio.h"
#include "driver/time/Clock.h"
#include "screen/MessageBox.h"
#include "sensor/imu/Accelerometer.h"
#include "sensor/press_diff/AirspeedSensor.h"
#include "setup/SetupNG.h"
#include "sensor.h"
#include "logdefnone.h"

#include <algorithm>
#include <cmath>

OverloadMonitor overloadMonitor;

// the alarm after a landing with an overload repeats this often
static constexpr uint32_t ALARM_REPEAT_MS = 30000;
// samples taken at most per call: the accelerometer history holds 2 s
static constexpr int MAX_SAMPLES = 15;

void OverloadDetector::Run::start(bool vne, uint32_t t_ms)
{
    on = true;
    ev = {};
    ev.vne = vne;
    ev.start_ms = t_ms;
    peak = -1.f;
}

void OverloadDetector::Run::add(uint32_t dt_ms, float measure, gee_t g, mps_t ias)
{
    ev.duration_ms += dt_ms;
    if ( measure > peak ) {
        peak = measure;
        ev.g_peak = g;
    }
    ev.ias_peak = std::max(ev.ias_peak, ias);
}

int OverloadDetector::step(uint32_t t_ms, uint32_t dt_ms, gee_t g, mps_t ias, const Envelope &env, Event out[2])
{
    int n = 0;
    // without an IAS the limits above VA, the lower ones
    const bool above_va = ! (ias <= env.va);
    const gee_t pos = above_va ? env.pos_vne : env.pos_va;
    const gee_t neg = above_va ? env.neg_vne : env.neg_va;
    const float excess = std::max(g - pos, neg - g);
    if ( excess > 0.f ) {
        if ( ! _g.on ) {
            _g.start(false, t_ms);
        }
        _g.add(dt_ms, excess, g, ias);
    }
    else if ( _g.on ) {
        _g.on = false;
        if ( _g.ev.duration_ms > G_MIN_MS ) {
            out[n++] = _g.ev;
        }
    }
    if ( ias > env.vne ) {
        if ( ! _vne.on ) {
            _vne.start(true, t_ms);
        }
        _vne.add(dt_ms, std::fabs(g - 1.f), g, ias);
    }
    else if ( _vne.on ) {
        _vne.on = false;
        if ( _vne.ev.duration_ms > VNE_MIN_MS ) {
            out[n++] = _vne.ev;
        }
    }
    return n;
}

void OverloadDetector::reset()
{
    _g.on = _vne.on = false;
}

bool OverloadMonitor::active()
{
    return acro_token.get() != 0;
}

void OverloadMonitor::acknowledge()
{
    overload_alarm.set(0);
}

static void store(const OverloadDetector::Event &d, uint32_t now_ms)
{
    OverloadEvent e = {};
    if ( Clock::isValidUTC() ) {
        const int64_t utc_ms = Clock::getMillisUTC() - (int64_t)(now_ms - d.start_ms);
        e.start_utc = (uint32_t)(utc_ms / 1000);
        e.start_ds = (uint8_t)(utc_ms % 1000 / 100);
    }
    else {
        e.flags |= OverloadEvent::TIME_UNKNOWN;
    }
    e.flags |= d.vne ? OverloadEvent::VNE : OverloadEvent::G_LOAD;
    e.duration_ms = d.duration_ms;
    e.g_peak_cg = (int16_t)std::lround(std::clamp(d.g_peak, -300.f, 300.f) * 100.f);
    e.ias_peak_dms = (uint16_t)std::lround(std::clamp(d.ias_peak, 0.f, 6000.f) * 10.f);
    flightBook.addEvent(e);
}

void OverloadMonitor::second(uint32_t now_ms)
{
    const bool air = airborne.get();
    if ( ! active() || ! accSensor || gflags.inSimulationMode ) {
        _det.reset();
        _last_ms = 0;
        _was_airborne = air;
        return;
    }

    const OverloadDetector::Envelope env{ Units::kmh_to_mps(v_a.get()), Units::kmh_to_mps(v_max.get()),
        gload_pos_limit.get(), gload_neg_limit.get(), gload_pos_limit_low.get(), gload_neg_limit_low.get() };
    const uint32_t dt = accSensor->getNominalDutyCycleMS();
    const uint32_t last = accSensor->getLastUpdateTimeMs();
    int n = _last_ms == 0 ? (int)(1000 / dt) : (int)((last - _last_ms + dt / 2) / dt);
    n = std::clamp(n, 0, MAX_SAMPLES);
    for ( int i = n - 1; i >= 0; i-- ) {
        const vector_f &a = accSensor->getIdx(i);
        if ( a.x == 0.f && a.y == 0.f && a.z == 0.f ) {
            continue; // not filled yet after the boot
        }
        // the airspeed sensor is read in the same sensor loop cycles
        const mps_t ias = asSensor ? Units::pascal_to_mps(std::max(asSensor->getIdx(i), 0.f)) : NAN;
        OverloadDetector::Event ev[2];
        const int k = _det.step(last - i * dt, dt, -a.z, ias, env, ev);
        for ( int j = 0; j < k; j++ ) {
            store(ev[j], now_ms);
            _flight_event |= air;
        }
    }
    _last_ms = last;

    if ( _was_airborne && ! air ) {
        if ( _flight_event ) {
            overload_alarm.set(1);
        }
        _flight_event = false;
    }
    _was_airborne = air;

    if ( overload_alarm.get() && ! air && (_alarm_ms == 0 || now_ms - _alarm_ms >= ALARM_REPEAT_MS) ) {
        _alarm_ms = now_ms;
        if ( MBOX ) {
            MBOX->pushMessage(4, "Overload! Acknowledge in setup", 20);
        }
        if ( AUDIO ) {
            AUDIO->startSound(AUDIO_ALARM_GLOAD);
        }
    }
}
