/*
 * ESPAudio.h
 *
 *  Created on: Jan 13, 2018
 *      Author: iltis
 */

#pragma once

#include "driver/time/Clock.h"

#include <driver/dac_continuous.h>

#include <atomic>
#include <cstdint>

class Poti;
class TestSequence;
class Audio;
extern Audio *AUDIO;

enum e_audio_sound_type
{
    AUDIO_NO_SOUND,
    AUDIO_VARIO_SOUND,
    AUDIO_CHECK_SOUND,
    AUDIO_CURBS,
    AUDIO_CMD_CIRCLE_OUT,
    AUDIO_CMD_CIRCLE_IN,
    AUDIO_KNOCK,
    AUDIO_HORIZ_GUST,
    AUDIO_WIND_CHANGE,
    AUDIO_FLAP_FORWARD,
    AUDIO_FLAP_BACK,
    AUDIO_TADDA_SHORT,
    AUDIO_TADDA_LONG,
    AUDIO_ALARMS,
    AUDIO_ALARM_STALL = AUDIO_ALARMS, // first alarm sound, they require a volume raise
    AUDIO_ALARM_GLOAD,
    AUDIO_ALARM_GEAR,
    AUDIO_ALARM_FLARM,
    AUDIO_ALARM_FCODE,
    AUDIO_ALARM_ENVELOPE
};
constexpr uint16_t PRIO_SND_MASK = 1 << 12; // flag to mark priority alarms

enum class alarm_type_t : uint8_t;

class Audio
{
    friend class TestSequence;

public:
    Audio();
    virtual ~Audio();

    void applySetup();                          // incorporate setup changes
    void initVarioVoice();                      // start vario sound for the very first time
    bool isUp() const { return _dac_chan != nullptr; }
    bool isPotiUp() const { return _poti != nullptr; }
    const char *potiName() const;
    bool potiSelfTest(int *readback = nullptr); // poti write/read-back test (see Poti::selfTest), the amplifier is muted meanwhile

    void startSound(uint16_t alarmType, bool overlay = false, uint8_t vol = 0) const; // outputs various alarm sounds according to alarmType
    static uint16_t encFlarmParam(e_audio_sound_type sound_id, uint8_t alevel, uint8_t side, uint8_t alt_diff);

    // system wide the only point to set audio volume !!!
    void setVolume(float vol, bool sync = true); // vol: 0.0 .. 100.0 logarythmic scale
    void updateAudioMode();                      // call on cruise mode change
    void updateTone(uint16_t param);             // call after sensor update
    bool haveCAT5171() const;
    void dump();

    // What the vario tone of this firmware offers. The base implementation (ESPAudio.cpp) has the sine tone
    // styles and a plain dead band; an extended firmware may replace ESPAudio.cpp with one that also has
    // the Pur timbre and the adaptive tone (quieter dead band, steady value, slow flight, brightness).
    // Plain functions without state, usable from static initialization on (setup defaults).
    static bool havePur();
    static bool haveAdaptive();

    // The horizontal gust state from a gust detector, each sensor cycle, lock free. The vario tone shows it, and
    // holds it for GUST_HOLD_MS after the last positive report.
    static constexpr uint32_t GUST_HOLD_MS = 500;
    static void setGust(bool active) {
        if ( active ) {
            const uint32_t now = (uint32_t)Clock::getMillis();
            _gust_ms.store(now ? now : 1, std::memory_order_relaxed);
        }
    }

    // The thermal assistant's stretch: the vario tone turns to a sawtooth for ms from now, also in the dead band, and
    // the gust indication pauses. A new call moves the end, 0 ends it now. Any task, lock free.
    // the vario tone silenced, the alarms not
    static void setVarioQuiet(bool quiet) { _vario_quiet = quiet; }
    static void stretchTone(uint32_t ms) {
        const uint32_t end = (uint32_t)Clock::getMillis() + ms;
        _stretch_end.store(ms ? (end ? end : 1) : 0, std::memory_order_relaxed);
    }

private:
    friend void pin_audio_irq(void *arg);
    void dacInit();
    bool startAudio(int16_t ch = 0); // initialisations and self-test, starts task driving the sequencer
    void stopAudio();                // terminate any sound output
    bool inDeadBand(float a) const { return (a > _deadband_n && a < _deadband_p); }
    void updateVario(float value);          // vario tone from the vario or S2F value
    void writeVolume(float volume);
    static void mute();                     // mute the amplifier entirely
    static void unmute();                   // unmutes
    static bool gustOn() {
        const uint32_t last = _gust_ms.load(std::memory_order_relaxed);
        return last != 0 && (uint32_t)Clock::getMillis() - last < GUST_HOLD_MS;
    }
    static inline std::atomic<uint32_t> _gust_ms{0}; // the last positive gust report, 0 none
    static bool stretchOn() {
        const uint32_t end = _stretch_end.load(std::memory_order_relaxed);
        return end != 0 && (int32_t)(end - (uint32_t)Clock::getMillis()) > 0;
    }
    static inline std::atomic<uint32_t> _stretch_end{0}; // the stretch tone's end, 0 none

    static void dactask_starter(void *arg); // start task to control HW generator
    void dactask();                         // task for control of HW generator

    float vario_mode_volume;
    float s2f_mode_volume;
    float speaker_volume;
    static bool _muted;
    static volatile bool _vario_quiet;
    int volumeadjust = 0; // make a noise when turning the knob
    int16_t _channel;
    dac_continuous_handle_t _dac_chan = nullptr;
    dac_continuous_config_t _dac_cfg;
    Poti *_poti = nullptr;

    float _range = 5.f;
    float _deadband_p;
    float _deadband_n;
    alarm_type_t _alarm_mode = static_cast<alarm_type_t>(0); // enum

    bool _terminate = true;
};

