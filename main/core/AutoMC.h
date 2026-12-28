/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "math/Units.h"

#include <algorithm>
#include <cmath>

//
// Auto MC: instead of the MC value the pilot picks a strategy, the MC follows the climb he can expect.
//
// The expected climb is ClimbStats' average_climb, the climb mark on the display. Each strategy takes a fraction of
// it; before the flight has one, a start value. Roll and speed change at the release and at each thermal's end
// (thermal to cruise), with a message, not while cruising: the speed to fly stays put.
//
// Defensive is the XCSoar idea: the full climb, less as the glider gets low in the thermal band explored so far, so
// it flies slower before it falls out of the band's floor. The risk function of the height fraction h, with gamma
// RISK_GAMMA (XCSoar's recommended 0.3) and k = 1/gamma² - 1: F(h) = 2 / (1 + exp(-k h)) - 1, the MC times
// F(h) / F(1); about the full MC above a third of the band, 0 at its floor. It follows the height while cruising.
//
// On the master only, the MC syncs to a client.
//
enum McMode : int { MC_MANUAL, MC_DEFENSIVE, MC_ROLL, MC_SPEED, MC_NUM_MODES };

namespace AutoMC
{
constexpr float FRACTION[MC_NUM_MODES] = { 0.f, 1.f, 0.75f, 1.f };
constexpr mps_t START_MC[MC_NUM_MODES] = { 0.f, 0.5f, 1.f, 1.5f };
constexpr mps_t MC_MAX = 9.9f;
constexpr float RISK_GAMMA = 0.3f;
constexpr meter_t PROMPT_GAIN = 300.f; // of a thermal, for the MC prompt on the vario screen

// the MC's share at the height fraction h of the thermal band (clamped to 0..1)
inline float risk(float h, float gamma = RISK_GAMMA)
{
    h = std::clamp(h, 0.f, 1.f);
    const float k = 1.f / (gamma * gamma) - 1.f;
    auto f = [k](float x) { return 2.f / (1.f + std::exp(-k * x)) - 1.f; };
    return f(h) / f(1.f);
}

// the MC of an auto mode at the expected climb (0 or less: none yet) and, for defensive, the height fraction in the
// thermal band; on the 0.1 m/s steps of the MC setting
inline mps_t value(int mode, mps_t climb, float band_fraction = 1.f)
{
    if ( mode <= MC_MANUAL || mode >= MC_NUM_MODES ) {
        return 0.f;
    }
    mps_t mc = climb > 0.f ? FRACTION[mode] * climb : START_MC[mode];
    if ( mode == MC_DEFENSIVE ) {
        mc *= risk(band_fraction);
    }
    return std::clamp(std::round(mc * 10.f) / 10.f, 0.f, MC_MAX);
}

// The thermal band explored in the flight, of the total energy height: its floor the thermals' bases, their mean
// less one sigma but not below the lowest, its ceiling the tops, their mean plus one sigma but not above the highest,
// and not below the highest height flown.
class WorkingBand
{
public:
    void reset() { *this = WorkingBand(); }
    void addThermal(meter_t base, meter_t top);
    void fly(meter_t e) { if ( e > _flown ) _flown = e; } // after the release
    bool valid() const { return _n > 0 && ceiling() > floor(); }
    meter_t floor() const;
    meter_t ceiling() const;
    float fraction(meter_t e) const { return valid() ? (e - floor()) / (ceiling() - floor()) : 1.f; }

private:
    int _n = 0;
    float _base_sum = 0.f, _base_sum2 = 0.f, _base_min = 0.f;
    float _top_sum = 0.f, _top_sum2 = 0.f, _top_max = 0.f;
    float _flown = -1e9f;
};

inline void WorkingBand::addThermal(meter_t base, meter_t top)
{
    _base_min = _n ? std::min(_base_min, base) : base;
    _top_max = _n ? std::max(_top_max, top) : top;
    _n++;
    _base_sum += base;
    _base_sum2 += base * base;
    _top_sum += top;
    _top_sum2 += top * top;
    fly(top);
}

inline meter_t WorkingBand::floor() const
{
    const float m = _base_sum / _n;
    const float s = std::sqrt(std::max(0.f, _base_sum2 / _n - m * m));
    return std::max(_base_min, m - s);
}

inline meter_t WorkingBand::ceiling() const
{
    const float m = _top_sum / _n;
    const float s = std::sqrt(std::max(0.f, _top_sum2 / _n - m * m));
    return std::max(std::min(_top_max, m + s), _flown);
}

const char* name(int mode);

// device: the flight phase listener, and the MC from the current mode (mc_mode's change, the knob)
void setup();
void apply();
// once a second, the total energy height: the band, and the defensive MC while cruising
void second(meter_t e);
// a connected navigation software sets the MC: the auto MC yields to it, the mode turns manual until the next boot
void external(mps_t mc);
}
