/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "FlightPhase.h"
#include "math/Units.h"

#include <cstdint>

//
// The launch: its type and the release, from the total energy height (pressure altitude + TAS²/2g), the IAS, the
// pitch and the specific force along the body x axis. Tuned on the logs (tools/vario_sim/analysis,
// RESULTS-2026-12-26-launch.md):
//
// - winch: a 5 s energy climb of 12 m/s or more and a pitch of 35° or more early in the launch; the release is when
//   the 5 s energy climb falls below a quarter of its peak;
// - tow or self launch, the end of the launch whichever comes first: the 20 s energy climb below +0.3 m/s, or, on
//   tow, the 20 s IAS below 1.35 times the min sink speed;
// - tow, not self, when the steady climb's IAS is 1.5 times the min sink speed or more;
// - the release time: the steepest drop of acc_x - sin(pitch) (zero in steady flight, the rope's pull or the
//   thrust while it lasts) shortly before the end found.
//
// A flight that starts airborne (a reboot, a log started in flight) has no launch, nor one that follows less than
// MIN_GROUND_S on ground (a reboot in flight whose first airspeed reading failed).
//
// 10 Hz, pure computation: it proposes the phase changes to the FlightPhase it is given.
//
class LaunchDetector
{
public:
    struct Input {
        uint32_t t_ms;
        bool     airborne;      // the airspeed sensor's, set 10 s after the IAS passed the stall speed
        pascal_t ps;            // static pressure
        mps_t    ias, tas;
        rad_t    pitch;
        gee_t    acc_x;         // specific force, body x
    };

    static constexpr int AIRBORNE_DELAY_MS = 10000; // AirspeedSensor: 10 s above the stall speed
    static constexpr mps_t WINCH_PEAK = 12.f;       // 5 s energy climb
    static constexpr rad_t WINCH_PITCH = Units::deg_to_rad(35.f);
    static constexpr float TOW_RATIO = 1.5f;        // steady climb IAS over the min sink speed
    static constexpr float TOW_END_RATIO = 1.35f;
    static constexpr mps_t END_CLIMB = 0.3f;        // 20 s energy climb
    static constexpr int MAX_LAUNCH_S = 1800;
    static constexpr int MIN_GROUND_S = 30;

    explicit LaunchDetector(FlightPhase &fp) : _fp(fp) {}
    void reset();
    void setMinSinkSpeed(mps_t v) { _v_ms = v; }    // IAS at 1 g; 0: unknown, no tow or self launch type
    void step(const Input &in);

    // for the replay
    bool inLaunch() const { return _state == State::CLIMB; }
    float steadyRatio() const;                      // steady climb IAS over the min sink speed, 0 unknown

private:
    enum class State : uint8_t { START, GROUND, CLIMB, FREE };
    static constexpr int RING = 48;                 // seconds

    void second(const Input &in);
    void release(int k_end, int dip_window, LaunchType type);
    float ring(const float *r, int k) const { return r[((k % RING) + RING) % RING]; }

    FlightPhase &_fp;
    mps_t _v_ms = 0.f;
    State _state = State::START;
    uint32_t _sec_t0 = 0;          // start of the current second
    int _sec_n = 0;
    float _d_sum = 0.f, _ias_sum = 0.f, _ps_sum = 0.f, _tas2_sum = 0.f, _pitch_max = -10.f;
    int _k = 0;                    // seconds since the start of the detector
    int _k_air = 0;                // the second airborne was set
    int _k_ground = 0;             // the second the ground phase began
    uint32_t _t_air = 0;
    // per second: the 1 s means of the energy height, of acc_x - sin(pitch) and of the IAS, and the max pitch
    float _e[RING] = {}, _d[RING] = {}, _ias[RING] = {}, _pmax[RING] = {};
    uint32_t _t[RING] = {};
    float _peak5 = 0.f, _launch_pmax = 0.f;
    double _steady_sum = 0.;
    int _steady_n = 0;
};
