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
    // 1 s standard deviation per axis; the gyro noise at rest is about 0.03 deg/s, pushing the glider exceeds it
    static constexpr float GYRO_REST_STD = Units::deg_to_rad(0.3f);
    static constexpr float GYRO_REST_VAR = GYRO_REST_STD * GYRO_REST_STD;
    // follows the warm-up drift; a running mean before, so a short rest gives the full bias already
    static constexpr float BIAS_TAU_S = 30.f;

    const char *name() const override;
    bool probe() override { return false; } // probe is done in MpuImu;
    bool setup() override { return false; } // setup is done in MpuImu;
    bool doRead(vector_f& val) override;
    void postProcess() override;
    bool isResting() const override { return _isResting; }
    void resetRest();
    void resetBias();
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
    // rest detection and bias estimation, on the ground only
    LowPassFilterT<vector_f> _bias_estimator{1.f};
    uint16_t _bias_samples = 0;
    int _restTimer = 0; // milliseconds since last movement
    bool _isResting = false;
};

