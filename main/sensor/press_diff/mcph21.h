/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "AsSensI2c.h"

#include <cstdint>

// MCP-H21 0..5 kPa differential pressure sensor.
// Two chip versions, detected by their I2C address:
//  - V1.0 (MCP-H21-A5KPP, discontinued): addr 0x7F, data registers 0x06.., config written at each start
//  - V1.2 (MCP-H21-5KPP): addr 0x36, data registers 0xD0.., work mode stored in the sensor's EEPROM
class MCPH21 final : public AsSensI2c
{
public:
    // instance methods
    MCPH21();
    ~MCPH21();

    const char *name() const override { return _v12 ? "MCPH21v12" : "MCPH21"; }
    bool probe() override;
    bool setup() override;
    void changeConfig() override;

protected:
    bool fetch_pressure(int32_t &p, uint16_t &t) override;
    bool offsetPlausible(int32_t offset) override;
    int  getMaxACOffset() override;

private:
    // V1.0
    bool probeV10();
    bool fetchV10(int32_t &p);
    // V1.2
    bool probeV12();
    bool setupV12();
    bool fetchV12(int32_t &p);
    bool writeReg(uint8_t reg, uint8_t val);
    bool readRegs(uint8_t reg, uint8_t *buf, int n);
    bool readStatus(uint8_t &status) { return readRegs(0xD0, &status, 1); }
    bool waitIdle(int timeout_ms);
    bool setContinuousModeNvm();

    float getTemperature(void); // returns temperature of last measurement

    bool    _v12 = false;     // V1.2 chip detected
    bool    _trigger = false; // V1.2 in single measurement mode: trigger every measurement
    uint8_t _stale = 0;       // V1.2 consecutive reads without new data
};
