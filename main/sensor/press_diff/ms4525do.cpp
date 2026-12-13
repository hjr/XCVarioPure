/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "ms4525do.h"

#include "setup/SetupNG.h"
#include "logdefnone.h"

#include <driver/i2c_master.h>

#define MAX_AUTO_CORRECTED_OFFSET 50

// ABPMRR and MS4525DO share the same I2C identity and are nearly identical, but delivering mirrored results,
// more or lees given by their tube connector setup. (ABPMRR negativ on positive pressure diff)
// This is here taken into account by a flag that can be set in MS4525DO to behave like an ABPMRR.

constexpr char I2C_ADDRESS_MS4525DO   = 0x28;    /**< 7-bit address =0x28. 8-bit is 0x50. Depends on the order code (this is for code "I") */
 
// Register address
// #define ADDR_READ_MR            0x00    /* write to this address to start conversion */
 
// MS4525D sensor full scale range and units
// const int16_t MS4525FullScaleRange = 1;  // 1 psi
 
// MS4525D Sensor type (A or B) comment out the wrong type assignments
// Type A (10% to 90%)
const int16_t MS4525MinScaleCounts = 1638;
const int16_t MS4525FullScaleCounts = 14746;
  
const int16_t MS4525Span = MS4525FullScaleCounts - MS4525MinScaleCounts;
 
// MS4525D sensor differential pressure
// const int16_t MS4525ZeroCounts = (MS4525MinScaleCounts + MS4525FullScaleCounts) / 2;

MS4525DO::MS4525DO(bool is_abpmrr) : AsSensI2c(), _is_abpmrr(is_abpmrr)
{
    changeConfig();
}

const char *MS4525DO::name() const {
    if (_is_abpmrr) {
        return "ABPMRR";
    }
    else {
        return "MS4525DO";
    }
}

bool MS4525DO::probe()
{
    ESP_LOGI(FNAME, "MS4525DO probe");
    
    if ( !probe_i2c(I2C_ADDRESS_MS4525DO) ) {
        ESP_LOGE(FNAME, "MS4525DO probe FAIL");
        return false;
    }

    return true;
}

void MS4525DO::changeConfig()
{
    _is_abpmrr = airspeed_sensor.get() == AirspeedSensor::ABPMRR;
    setMultiplier((2.f * 6894.76 / MS4525Span) * ((100.0 + speedcal.get()) / 100.0) * (_is_abpmrr ? 1.0f : -1.0f));
    ESP_LOGI(FNAME, "changeConfig, speed multiplier %f, speed cal: %f", getMultiplier(), speedcal.get());
}

bool MS4525DO::offsetPlausible(int32_t offset)
{
    ESP_LOGI(FNAME, "offsetPlausible (%ld)", offset);
    if ( _is_abpmrr ) { // typical offset measured 8192, the sensor is temperature compemsated and highly stable +-2.4% are plausible
        constexpr int lower_val = 8192 - 200;
        constexpr int upper_val = 8192 + 200;
        return (offset > lower_val) && (offset < upper_val);
    }
    else {  // typical offset's measured are 8052 for MS4525, type is temperature compensated but not fully stable
	    // range a bit extended for more symmetry and tolerance of older type to ~+-3%
        constexpr int lower_val = 7700;
        constexpr int upper_val = 8350;
        return (offset > lower_val) && (offset < upper_val);
    }
}

int MS4525DO::getMaxACOffset()
{
    return MAX_AUTO_CORRECTED_OFFSET;
}

// 11 bit temperature code, -50..150 °C over 0..2047 (same transfer function on MS4525DO and ABP)
bool MS4525DO::readTemperature(celsius_t &t)
{
    int32_t p;
    uint16_t traw;
    if ( !fetch_pressure(p, traw) ) {
        return false;
    }
    t = traw * 200.f / 2047.f - 50.f; // datasheet transfer function
    return true;
}
