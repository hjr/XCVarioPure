/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

// Vario voices: describe what the vario tone sounds like, as one SynthFrame per update.
// The voices follow the tone style settings (center frequency, tone variation, response, range,
// chopping, dual tone, sink tone); the timbre setting picks the voice:
//  - ProfileVoice: Sine timbre, pure sine plus the 5th harmonic at the set level, rhythm of the sequencer tone, no tables.
//  - Further voices (the "Pur" timbre) may come with an extended ESPAudio.cpp.

#include "VarioSynth.h"

#include <cstdint>

struct VoiceInput {
    float v;                    // value, clamped by the voice: vario in m/s, or S2F delta in 10 km/h (+ = too fast)
    bool  s2f;                  // S2F command
    bool  chopping;             // tone chopping in the current mode
    float vs = 0.f;             // smoothed value (as v without smoothing)
    float trend = 0.f;          // rate of change of the vario, m/s^2 (0 = none)
    float bright = 0.f;         // 0 .. 1, brighter sink tone at speed (0 = none)
};

class VarioVoice
{
public:
    struct Params {
        float center = 500.f;     // Hz at zero
        float toneVar = 2.f;      // max. pitch variation (fold)
        float factor = 1.f;       // response exponent
        float range = 5.f;        // vario range in m/s (S2F: 5 units)
        bool  dual = false;       // dual tone (di/da)
        int   timbre = 28;        // timbre: level of the 5th harmonic, as e_audio_harmonics, or pur
        bool  breathe = false;    // breathing sink tone instead of a steady one
        float trendSt = 0.f;      // pitch slide per m/s^2 within the beep, semitones (0 = off)
    };
    virtual ~VarioVoice() = default;
    void configure(const Params &p);
    float clamp(float v, bool s2f) const;
    // fills everything but on and vol
    virtual void frame(const VoiceInput &in, SynthFrame &f) const = 0;

protected:
    float pitch(float v, bool s2f) const; // pitch of the tone style settings
    Params _p;
    float _minf = 250.f, _maxf = 1000.f, _expMax = 2.f;
};

class ProfileVoice : public VarioVoice
{
public:
    void frame(const VoiceInput &in, SynthFrame &f) const override;
};
