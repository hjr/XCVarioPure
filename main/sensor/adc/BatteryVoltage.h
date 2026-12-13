/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "AnalogInput.h"


class BatteryVoltage final : public AnalogInput {
   public:
    explicit BatteryVoltage();
    virtual ~BatteryVoltage();

    // sensor API
    const char* name() const override { return "Battery"; }
    bool setup() override;
    bool doRead(volt_t& val) override;
    // specific API
    void setAdjust(float adj);
    volt_t adjusted() const { return _lpf_volt.get() * _adjust_factor; } // damped reading with the current adjustment
    volt_t selfTest(); // settles the filter on the real reading and returns it

   private:
    LowPassFilterT<float> _lpf_volt;
    static const float _Multiplier;
    float _adjust_factor = 1.f;  // factory voltmeter adjustment, applied after the damping
};

extern BatteryVoltage *batSensor;
