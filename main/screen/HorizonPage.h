/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "Horizon.h"
#include "math/Quaternion.h"

#include <cstdint>

class BasePage
{
public:
    static bool _DIRTY; // valid for all pages, set when page cycles
};

class HorizonPage : public BasePage
{
public:
    static HorizonPage* HORIZON();
    ~HorizonPage() = default;

    void rot(int count);
    bool press(); // in the adjustment: true when it took the press
    void draw(Quaternion q);
    void leave();

    static constexpr const int16_t BOX_SIZE = 200; // the disc's diameter

private:
    HorizonPage();
    static HorizonPage* instance;
    // the attitude drawn last: the screen direction to the sky, and the pitch
    float _sky_x = 0.f, _sky_y = -1.f;
    degree_t _pitch = 0.f;
    bool _drawn = false;
    int16_t _bank_shown = INT16_MIN, _pitch_shown = INT16_MIN;
    int16_t _show_adjustment = 0; // show adjustment for some seconds
    bool _applied = false;        // the mounting estimate went into the reference in this adjustment
    bool _turned = false;         // the knob set the GAA by hand in this adjustment: a press keeps it
    void drawDisc();
    void drawAdjustment();
};
