/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "sensor/SensorBase.h"
#include "math/vector_3d.h"
#include "math/Quaternion.h"

// Compact 6-axis tilt AHRS, an extended Mahony filter, no heap or dependencies.
// NED, body X forward Y right Z down;
// Accelerometer SPECIFIC FORCE in g: at rest (0,0,-1). 
// Gyro body rad/s.
// Quaternion rotates BODY/NED -> NAV/NED.

class FlightAHRS  final : public SensorTP<vector_f> {
public:
    struct Config {
        second_t tiltTau = 12.f;         // low-dynamics tilt correction time constant (sec)
        second_t dynamicTau = 60.f;      // weak correction during suspected acceleration
        gee_t    accelNormGate = 0.12f;  // deviation from 1g considered dynamic
        rad_t    innovationGate = 0.18f; // ~10deg accel/gyro disagreement
        second_t maxDt = 0.3f;
        // in a steady turn the pitch reference from the accelerometer's x axis, else a pitch rate bias integrates
        // freely while circling (RESULTS-2026-12-26-ahrs-pitch.md)
        bool     turnPitchFromAccel = true;
        // the airspeed change out of the accelerometer's x axis: f_x = sin(pitch) + dTAS/dt / g
        bool     tasDotComp = true;
        second_t tasDotTau = 0.5f;
        // the in flight x and y gyro bias, the integral term of a PI filter settling in softBiasTau, 0: off. Straight
        // flight only: in a banked turn the x axis reads sin(pitch) + sin(aoa) sin(bank) tan(bank). z is the wind
        // filter's.
        second_t softBiasTau = 600.f;
        rps_t    softBiasMax = Units::deg_to_rad(1.f);
        // the yaw rate bias of setTurnRateBias() out of the turn rate
        bool     turnRateBias = true;
    };

    FlightAHRS();
    virtual ~FlightAHRS();
    void setConfig(const Config &c) { _cfg = c; }

    const char *name() const override { return "ahrs"; }
    bool probe() override { return false; }
    bool setup() override;
    bool doRead(vector_f& val) override { return false; }
    void postProcess() override;

    void startCalibration(int8_t duration = 50); // duration in cycles
    float rollRad() const;
    float pitchRad() const;
    // Yaw unobservable without heading source.
    // Gravity-compensated inertial acceleration in BODY axes (m/s^2).
    // This is NOT necessarily TAS derivative (wind, sideslip, rotations).
    // vector_f linearAccelBody(vector_f accelG, float g=9.80665f) const;

    degree_t getRollDeg() const;
    rad_t getRoll() const;
    degree_t getPitchDeg() const;
    rad_t getPitch() const;
    degree_t getYawDeg() const;
    degree_t getMagnHeadingDeg() const;
    dps_t getCircleOmegaENUDeg() const;
    Quaternion getBody2Nav() const; // Conventional NED aerospace roll/pitch, radians.
    Quaternion getNav2Body() const;
    const vector_f& getSoftBias() const { return _soft_bias; } // the in flight x and y gyro bias, rad/s
    // The yaw rate bias about NED down, learned in flight against the GNSS course. The turn rate leaves it out, the
    // attitude vector's z keeps the rate without it: that is the learning's own input.
    void setTurnRateBias(rps_t b) { _turn_bias = b; }
    rps_t getTurnRate() const { return _cfg.turnRateBias ? _omega - _turn_bias : _omega; } // about NED down

private:
    bool fuse(const vector_f& accel_in, const vector_f& gyro_in, mps_t tas, second_t dt);

    Config _cfg = {};
    vector_f _soft_bias{0.f, 0.f, 0.f}; // body rates, subtracted from the gyro
    mps_t _tas_prev = 0.f;
    float _tas_dot = 0.f;               // m/s², low passed
    Quaternion _q = {};
    rad_t _circle_footing = 0.f; // a relative heading (ENU) w/o north reference
    rps_t _omega = 0.f;
    rps_t _turn_bias = 0.f;
    int8_t _calibrating = 0;
    uint32_t _prev_time = 0;
};


extern FlightAHRS *ahrsSensor;
