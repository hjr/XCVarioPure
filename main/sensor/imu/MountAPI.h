/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "math/Units.h"

//
// The hook for the in flight estimation of the IMU mounting reference: what is left in roll and pitch after the
// IMU calibration and the ground angle of attack.
//
// MountAPI::create() lives in MountFactory.cpp and picks the implementation at link time: the public build has
// none and keeps the ground angle of attack setting alone, an overlay replaces MountFactory.cpp.
//
class MountAPI
{
public:
    virtual ~MountAPI() = default;

    // Create and register the estimation, nullptr when there is none
    static MountAPI* create();

    struct Estimate {
        bool  roll_ready = false, pitch_ready = false; // certain enough to be applied
        rad_t roll = 0.f, roll_sigma = 0.f;            // the correction about x
        rad_t pitch = 0.f, pitch_sigma = 0.f;          // the correction about y, nose up; the GAA goes down by it
    };
    // any task
    virtual Estimate estimate() const = 0;
    // UI task: the ready parts into imu_reference and the ground angle of attack; false when none was ready
    virtual bool apply() = 0;
    // UI task: forget what was learned, start over from the prior
    virtual void reset() = 0;
};

// nullptr without the estimation
extern MountAPI *mountEstimator;
