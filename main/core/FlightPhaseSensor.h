/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "LaunchDetector.h"
#include "CirclingDetector.h"
#include "Turbulence.h"
#include "SniffDetector.h"
#include "SoaringDetector.h"
#include "sensor/SensorBase.h"

//
// The flight phase detectors in the sensor loop: a virtual sensor, post processing only, after the AHRS and the
// airborne state. They propose to the global flightPhase.
//
class FlightPhaseSensor final : public SensorBase
{
public:
    FlightPhaseSensor();
    ~FlightPhaseSensor() = default;

    const char* name() const override { return "FlightPhase"; }
    bool probe() override { return true; }
    bool setup() override;
    bool update(uint32_t) override { return false; } // virtual, no read cycle
    void postProcess() override;
    bool sniffing(int level) const { return _sniff.sniffing(level); }

private:
    LaunchDetector _launch;
    CirclingDetector _circling;
    Turbulence _turb;
    SniffDetector _sniff;
    SoaringDetector _soar;
    uint32_t _n = 0;
};

extern FlightPhaseSensor *flightPhaseSensor;
