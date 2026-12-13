/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "sensor/SensorBase.h"
#include "math/Units.h"

class AirspeedSensor : public SensorTP<pascal_t> {
public:
    // do not change, used as nvs stored values
    using ASens_Type = enum : uint8_t { ABPMRR, TE4525, MP3V5004, MCPH21, MAX_TYPES, NONE = 0xff };

    static constexpr pascal_t DYNP_THRESHOLD = Units::mps_to_pascal(12.f / 3.6f); // ca. 12 km/h

    AirspeedSensor();
    virtual ~AirspeedSensor();

    static AirspeedSensor *probeAll();

    bool setup() override;
    bool doRead(pascal_t &val) override;
    void postProcess() override;
    virtual void changeConfig() = 0;
    // sensor die temperature, false if the sensor type has none
    virtual bool readTemperature(celsius_t &t) { return false; } // sensor die temperature, false: not available

protected:
    virtual bool fetch_pressure(int32_t &p, uint16_t &t) = 0;
    virtual bool offsetPlausible(int32_t offset) = 0;
    virtual int getMaxACOffset() = 0;
    void setMultiplier(float multiplier) { _multiplier = multiplier; }
    inline float getMultiplier() const { return _multiplier; }

private:
    ZeroOutGatingLPFilter _dynp_zoglpf;
    float _offset = 0;
    float _multiplier = 1.0f;
    // rest counter
    int _restTimer = 0;
    bool _isResting = false;
    uint16_t _counter = 0; // these counter may roll over, that is fine
    uint16_t _batch_counter = 0;
    uint8_t _ab_counter = 0;
};

extern AirspeedSensor *asSensor;

