/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "math/vector_3d.h"
#include "sensor/SensorBase.h"
#include "sensor/Filters.h"


class MpuImu;
class Gyroscope;

extern Gyroscope *gyroSensor;

class Gyroscope final : public SensorTP<vector_f>
{
public:
    Gyroscope();
    virtual ~Gyroscope();

    static constexpr float GYRO_THRESHOLD = Units::deg_to_rad(0.2f); // thresholds (VQF-typical)
    static constexpr float GYRO_THRESHOLD2 = GYRO_THRESHOLD * GYRO_THRESHOLD; // squared for variance comparison
    // max. bias corrected rate still accepted as rest; generous on purpose, so a not yet learned bias
    // does not block its own estimation. Steadiness is decided by the variance check.
    static constexpr float GYRO_REST_RATE = Units::deg_to_rad(4.8f);
    static constexpr float GYRO_REST_RATE2 = GYRO_REST_RATE * GYRO_REST_RATE;
    static constexpr int GYRO_REST_DURATION_MS = 30000; // 30 seconds

    const char *name() const override;
    bool probe() override { return false; } // probe is done in MpuImu;
    bool setup() override { return false; } // setup is done in MpuImu;
    bool doRead(vector_f& val) override;
    void postProcess() override;
    bool isResting() const override { return _isResting > 1; }
    void resetRest();
    inline float getAxD() const { return _gyro_lpf_dwydt.get(); }
    bool detectRest();
    void saveBias();
    inline const vector_f& getBias() const { return _bias_estimator.getRef(); }

    // Single axe accessors
    inline float getRollRate() const { return _processed.x; }
    inline float getPitchRate() const { return _processed.y; }
    inline float getYawRate() const { return _processed.z; }

private:
    void pushBias(vector_f& bias);
    const float _scale;
    // low-pass filter for gyro y-axis to get dw/dt
    LowPassFilterT<float> _gyro_lpf_dwydt; // to compensate the accelerometer mounting position in front of CG
    LowPassFilterT<float> _gps_omega_lpf;
    // vqf rest detection and bias estimation
    LowPassFilterT<vector_f> _bias_estimator{0.001};
    uint8_t _bias_update = 0;
    int _restTimer = 0; // milliseconds since last movement
    uint8_t _isResting = 0; // goes in three stages: 0 = moving, 1 = long half rest (bias update enforced), 2 = rest 
};

