/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "TempVSensor.h"

#include <onewire_types.h>
#include <cstdint>


class OwSens : public TempVSensor
{
public:
    OwSens() = delete;
    OwSens(onewire_device_address_t addr) : TempVSensor(), _address(addr) {}
    virtual uint8_t family() = 0;
    virtual bool primeRead(uint32_t now_ms) = 0;
    onewire_device_address_t getAddress() const { return _address; }
    bool isConverting() const { return _converting; }
    uint32_t getConvertStartMs() const { return _convert_start_ms; }
    // the bus read's result, handed from the background task to the sensor loop, both under the bus lock
    enum Result : uint8_t { NONE, VALUE, FAILED };
    void putResult(Result r, float val = 0.f) { _result = r; _result_val = val; }
    Result takeResult(float &val) { const Result r = _result; _result = NONE; val = _result_val; return r; }

protected:
    onewire_device_address_t _address;
    bool _converting = false;
    uint32_t _convert_start_ms = 0;
    Result   _result = NONE;
    float    _result_val = 0.f;
};
