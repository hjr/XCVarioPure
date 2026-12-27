/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "driver/time/ClockIntf.h"

#include <driver/gpio.h>
#include <cstdint>

class S2fSwitch final : public Clock_I
{
public:
    S2fSwitch() = delete;
    S2fSwitch(gpio_num_t sw);
    virtual ~S2fSwitch();
    void updateSwitchSetup();
    bool getRawState();
    void checkCruiseMode();
    bool tick() override; // polling the switch

private:
    // used gpio for switch
    gpio_num_t _sw;

    // active auto switch filter
    bool (*auto_plug)();
    bool _auto_state = true;
    int16_t _auto_lag;      // checks to S2F
    int16_t _auto_lag_vario; // to vario
    int16_t _lag_counter = 0;

    // switch polling
    int16_t _active_level;
    bool _state;
    bool _lastButtonRead;
    int16_t _debounce = 0;
    int16_t _dcount = 4;
};

extern S2fSwitch *S2FSWITCH;
