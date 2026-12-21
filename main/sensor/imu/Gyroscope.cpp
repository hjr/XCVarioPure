/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "Gyroscope.h"

#include "ImuSensor.h"
#include "Accelerometer.h"
#include "sensor/SensorMgr.h"
#include "setup/SetupNG.h"
#include "logdefnone.h"

#include <mpu/math.hpp>

#include <algorithm>

Gyroscope *gyroSensor = nullptr;

constexpr int SENSOR_HISTORY_DURATION_MS = 10000;  // 10 sec
constexpr int DUTY_CYCLE_MS = 100; // 10Hz
constexpr size_t HSIZE = SENSOR_HISTORY_DURATION_MS / DUTY_CYCLE_MS;
static __attribute__((aligned(4))) vector_f gyro_buffer[ HSIZE + 1 ];

Gyroscope::Gyroscope() :
    SensorTP<vector_f>(gyro_buffer, HSIZE, DUTY_CYCLE_MS, 1),
    _scale(Units::deg_to_rad(mpud::math::gyroResolution(MpuImu::GYRO_SCALE))), // scale factor for raw gyro data to rad/s
    _gyro_lpf_dwydt(LowPassFilterT<float>::alphaFromTau(0.3333, DUTY_CYCLE_MS / 1000.f))
{
    _id = SensorId(SensorType::GYRO_INERTIAL, 0);
    if (imuSensor) {
        _id.flags |= SensorId::SENSOR_LOCAL;
    }

    // push a single previous value
    pushAndPublish(vector_f(0,0,0), 0);
}
Gyroscope::~Gyroscope() {
    gyroSensor = nullptr;
}

const char *Gyroscope::name() const { return imuSensor ? imuSensor->name() : "vMPU";}

bool Gyroscope::doRead(vector_f& val) {
    // Get new gyro values from MPU6050
    mpud::raw_axes_t imuRaw;
    if (imuSensor->rotation(&imuRaw) == ESP_OK) {
        // raw data to rad/s
        vector_f tmpvec = vector_f::make_vector(imuRaw.x, imuRaw.y, imuRaw.z, _scale);

        // Check on irrational changes
        if ((tmpvec - getHead()).get_norm2() > Units::deg_to_rad(30000.f)) {
            ESP_LOGE(FNAME, "gyro angle >300 deg/s in 0.1 sec");
            // return false;
        }

        // into glider reference system
        val = imuSensor->rotate(tmpvec);
        // ESP_LOGI(FNAME, "gyro raw: %d/%d/%d scaled: %f/%f/%f", imuRaw.x, imuRaw.y, imuRaw.z, val.x, val.y, val.z);
        _gyro_lpf_dwydt.filter((val.y - getHead().y) / getDutyCycleS()); // differentiate and filter to get dwy/dt for accelerometer compensation
        return true;
    }

    ESP_LOGE(FNAME, "gyro I2C error, X:%d Y:%d Z:%d", imuRaw.x, imuRaw.y, imuRaw.z);
    return false;
}


void Gyroscope::postProcess() {
    // calm status
    static bool rest_old = false;
    const vector_f& gyro = getHead();

    _processed = gyro - _bias_estimator.getRef(); // a corrected measurment

    // in flight the AirMass filter tracks the remaining bias; straight flight would feed real motion into this one
    bool rest = detectRest() && accSensor->isResting() && !airborne.get();

    // feed the bias filter
    if ( rest ) {
        constexpr float alpha_min = LowPassFilterT<float>::alphaFromTau(BIAS_TAU_S, DUTY_CYCLE_MS / 1000.f);
        if ( _bias_samples < UINT16_MAX ) {
            _bias_samples++;
        }
        _bias_estimator.setAlpha(std::max(1.f / _bias_samples, alpha_min));
        _bias_estimator.filter(gyro);
    }

    if ( rest != rest_old) {
        ESP_LOGI(FNAME, "rest state changed: %c -> %c", rest_old ? 'R' : 'M', rest ? 'R' : 'M');
        rest_old = rest;
    }
}

void Gyroscope::resetRest() {
    resetBias();
    _restTimer = 0;
    _isResting = false;
}

void Gyroscope::resetBias() {
    _bias_estimator.reset();
    _bias_samples = 0;
}

// rest - detection
bool Gyroscope::detectRest() {
    // gyro variance
    vector_f gyrVar = getVariance(1000);
    if ( std::max({gyrVar.x, gyrVar.y, gyrVar.z}) < GYRO_REST_VAR ) {
        _restTimer += getDutyCycleMS();
        if ( _restTimer > 3000) {
            _isResting = true;
        }
    }
    else {
        _restTimer = 0;
        _isResting = false;
    }
    return _isResting;
}

void Gyroscope::saveBias() {
    vector_f bias = _bias_estimator.get();
    if (imuSensor) {
        pushBias(bias);
        // the offset registers now remove it from the raw reading
        resetBias();
    }
}

void Gyroscope::pushBias(vector_f& bias) {
    // rotate back into sensor frame
    // ESP_LOGI(FNAME, "-> bias: %f/%f/%f", bias.x, bias.y, bias.z);
    vector_f bias_sensor = imuSensor->_ref_rot.get_conjugate().rotate(bias);
    ESP_LOGI(FNAME, "backrot: %f/%f/%f", bias_sensor.x, bias_sensor.y, bias_sensor.z);

    // to raw units and scale to 1000 dps
    bias_sensor = bias_sensor / _scale;
    bias_sensor = bias_sensor * static_cast<float>(mpud::gyroSensitivity(mpud::GYRO_FS_1000DPS)) / static_cast<float>(mpud::gyroSensitivity(MpuImu::GYRO_SCALE));
    mpud::raw_axes_t measured(bias_sensor.x, bias_sensor.y, bias_sensor.z);
    ESP_LOGI(FNAME, "measured: %d/%d/%d", measured.x, measured.y, measured.z);

    // subtract the new bias from the current bias to get the new offset
    mpud::raw_axes_t current_bias = imuSensor->getGyroOffset();
    ESP_LOGI(FNAME, "current gyro bias: %d/%d/%d", current_bias.x, current_bias.y, current_bias.z);
    // ESP_LOGI(FNAME, "delta gyro bias: %d/%d/%d", bias_delta.x, bias_delta.y, bias_delta.z);
    mpud::raw_axes_t new_bias = current_bias;
    new_bias -= measured;
    ESP_LOGI(FNAME, "new gyro bias: %d/%d/%d", new_bias.x, new_bias.y, new_bias.z);
    imuSensor->setGyroOffset(new_bias);
    // save to nvs
    gyro_bias.set(axes_i16_abi(new_bias.x, new_bias.y, new_bias.z), false);
}