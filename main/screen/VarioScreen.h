/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "Screen.h"

class PolarGauge;
class WindIcon;

// The vario screen: the vario gauge and around it what the configuration asks for.
class VarioScreen final : public Screen
{
public:
    using Screen::Screen;
    void init() override;
    // may be called from any context
    static void setCruiseChanged() { _mode_dirty = true; }
    static void setQnhChanged() { _qnh_dirty = true; }

    // The MC prompt after a good climb: for PROMPT_MS the big figure shows the new MC, the knob fine tunes it and
    // restarts the time-out with PROMPT_KNOB_MS, a press confirms it; the time-out keeps it as well.
    static constexpr uint32_t PROMPT_MS = 60000;
    static constexpr uint32_t PROMPT_KNOB_MS = 30000;
    static void promptMc(); // any context
    static bool mcPrompt(); // UI context, from here on the functions below
    static void mcPromptRot(int count);
    static bool mcPromptConfirm(); // true when the press was taken

private:
    void update(uint32_t tick) override;

    PolarGauge *_main = nullptr;
    PolarGauge *_wind = nullptr; // the compass rose with the wind, always, as the center aid is placed on it
    WindIcon *_wind_icon = nullptr;
    ScreenElement *_s2f_bar = nullptr;
    ScreenElement *_altimeter = nullptr;
    static volatile bool _mode_dirty;
    static volatile bool _qnh_dirty;
    static volatile bool _prompt_on;
    static volatile uint32_t _prompt_end_ms;
    bool _prompt_shown = false;
};

// The G-meter screen.
class LoadScreen final : public Screen
{
public:
    using Screen::Screen;
    void init() override;
};
