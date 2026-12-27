/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "FlightPhaseSensor.h"

#include "S2F.h"
#include "AutoMC.h"
#include "Wind.h"
#include "sensor/imu/Accelerometer.h"
#include "sensor/imu/FlightAHRS.h"
#include "setup/SetupNG.h"
#include "driver/time/Clock.h"
#include "logdefnone.h"

FlightPhaseSensor *flightPhaseSensor = nullptr;

FlightPhaseSensor::FlightPhaseSensor() :
    SensorBase(100, 1),
    _launch(flightPhase),
    _circling(flightPhase),
    _soar(flightPhase)
{
    // virtual sensor, post processing only, after the AHRS and the airspeed
    _id = SensorId(SensorType::FLIGHT_PHASE, 11);
}

bool FlightPhaseSensor::setup()
{
    flightPhase.reset();
    _launch.reset();
    _circling.reset();
    _turb.reset();
    _sniff.reset();
    _soar.reset();
    return true;
}

// 10 Hz
void FlightPhaseSensor::postProcess()
{
    _launch.setMinSinkSpeed(Speed2Fly.getStaticMinsinkSpeed());
    _launch.step({ (uint32_t)Clock::getMillis(), airborne.get() != 0, statp.get(), ias.get(), tas.get(),
        ahrsSensor ? ahrsSensor->getPitch() : 0.f, accSensor ? accSensor->get().x : 0.f });
    // the AHRS's turn rate is ENU, counter-clockwise positive
    _circling.step({ (uint32_t)Clock::getMillis(), statp.get(), tas.get(),
        ahrsSensor ? -Units::deg_to_rad(ahrsSensor->getCircleOmegaENUDeg()) : 0.f });
    if ( airborne.get() && accSensor ) {
        _turb.step(-accSensor->get().z, 0.f, false, 0.1f); // the gust residual only in Pro, not used
    }
    const WindData wind(static_cast<uint32_t>(synoptic_wind.get()));
    _soar.step({ (uint32_t)Clock::getMillis(), statp.get(), tas.get(),
        ahrsSensor ? -Units::deg_to_rad(ahrsSensor->getCircleOmegaENUDeg()) : 0.f,
        synoptic_wind.getValid() && wind.isValid() ? wind.getVal() : 0.f, _turb.vertical() });
    _sniff.step(ias.get(), ahrsSensor ? Units::deg_to_rad(ahrsSensor->getCircleOmegaENUDeg()) : 0.f,
        flightPhase.phase() == Phase::CRUISE, _turb.vertical(), 0.1f);
    if ( ++_n % 10 == 0 ) {
        AutoMC::second(_circling.energyHeight());
    }
}
