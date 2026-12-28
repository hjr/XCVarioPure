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

private:
    void update(uint32_t tick) override;

    PolarGauge *_main = nullptr;
    PolarGauge *_wind = nullptr; // the compass rose with the wind, always, as the center aid is placed on it
    WindIcon *_wind_icon = nullptr;
    ScreenElement *_s2f_bar = nullptr;
    ScreenElement *_altimeter = nullptr;
    static volatile bool _mode_dirty;
    static volatile bool _qnh_dirty;
};

// The G-meter screen.
class LoadScreen final : public Screen
{
public:
    using Screen::Screen;
    void init() override;
};
