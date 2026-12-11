/**
 * @file MPU_selftest.cpp
 * Hardware self-test of the MPU6050 / MPU6500 / ICM20602 / ICM20689 IMUs.
 *
 * The chip applies an internal electrostatic stimulus to every accelerometer
 * and gyro axis. The difference between the output with and without the
 * stimulus is compared against the factory reference stored in the OTP
 * self-test registers.
 *
 * The test does not require the sensor to be at rest or level: static
 * gravity and constant turn rates cancel in the difference, and the
 * measurement alternates base and stimulus blocks (B S B S ... B). Each
 * stimulus block is compared against the mean of its two neighbouring base
 * blocks, which also cancels a linear drift of the external motion. The
 * median over all pairs rejects single disturbed blocks.
 *
 * The chip type is detected at runtime from WHO_AM_I, so the same build
 * handles MPU6050 based and ICM20602 based hardware.
 */

#include "MPU.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include <algorithm>
#include <math.h>

static const char* TAG = "MPU-ST";

namespace mpud
{

namespace {

// Register addresses common to all supported chips
constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ST_ACCEL     = 0x0D;  // accel OTP codes (MPU6050: 0x0D..0x10, mixed with gyro)
constexpr uint8_t REG_ST_GYRO_6500 = 0x00;  // gyro OTP codes MPU6500 / ICM20689
constexpr uint8_t REG_ST_GYRO_20602 = 0x50; // gyro OTP codes ICM20602

constexpr uint8_t ST_ENABLE_BITS = 0xE0;  // XYZ self-test enable bits in GYRO_CONFIG and ACCEL_CONFIG
constexpr uint8_t FS_SEL_MASK    = 0x18;  // full scale select bits in GYRO_CONFIG and ACCEL_CONFIG

// Measurement timing. The application runs the DLPF at 10Hz (~14ms group delay),
// so 80ms settling after each stimulus switch is well above five time constants.
constexpr int kPairs     = 4;   // stimulus blocks; base blocks = kPairs + 1
constexpr int kSettleMs  = 80;
constexpr int kSamples   = 20;  // per block
constexpr int kSampleMs  = 2;

enum class StFamily { MPU6050, MPU6500 };

float median(float* v, int n)
{
    std::sort(v, v + n);
    return (n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

} // namespace

/**
 * @brief Run the hardware self-test of accelerometer and gyro.
 * @param result SELF_TEST_PASS, or a combination of SELF_TEST_ACCEL_FAIL and SELF_TEST_GYRO_FAIL.
 * @param report optional, measured responses and their ratio to the factory reference.
 * @return ESP_OK when the test could be executed; the pass/fail verdict is in result.
 * @note Takes about 1.1s. Full scale and self-test bits are restored afterwards.
 * */
esp_err_t MPU::selfTest(selftest_t* result, selftest_report_t* report)
{
    if (result == nullptr) return ESP_ERR_INVALID_ARG;
    *result = SELF_TEST_PASS;
    selftest_report_t rep{};

    // Chip family by WHO_AM_I
    StFamily family;
    uint8_t stGyroReg = REG_ST_GYRO_6500;
    const uint8_t who = whoAmI();
    if (err != ESP_OK) return err;
    switch (who) {
    case 0x68: family = StFamily::MPU6050; break;  // MPU6050 / MPU6000
    case 0x70:                                     // MPU6500
    case 0x98: family = StFamily::MPU6500; break;  // ICM20689
    case 0x12: family = StFamily::MPU6500; stGyroReg = REG_ST_GYRO_20602; break; // ICM20602
    default:
        ESP_LOGE(TAG, "self-test not supported for WHO_AM_I 0x%02X", who);
        return err = ESP_ERR_NOT_SUPPORTED;
    }

    // Factory references in physical units (g and deg/s)
    float accRef[3] = {}, gyrRef[3] = {};
    uint8_t accFs, gyrFs; // full scale the OTP references are specified for
    if (family == StFamily::MPU6050) {
        // MPU6050 register map rev 4.2, ch. 4.1: accel tested at +-8g, gyro at +-250dps
        uint8_t st[4];
        if (readBytes(REG_ST_ACCEL, 4, st) != ESP_OK) return err;
        const uint8_t accCode[3] = {
            uint8_t(((st[0] & 0xE0) >> 3) | ((st[3] & 0x30) >> 4)),
            uint8_t(((st[1] & 0xE0) >> 3) | ((st[3] & 0x0C) >> 2)),
            uint8_t(((st[2] & 0xE0) >> 3) |  (st[3] & 0x03)) };
        for (int i = 0; i < 3; i++) {
            const uint8_t gyrCode = st[i] & 0x1F;
            if (accCode[i]) accRef[i] = 0.34f * powf(0.92f / 0.34f, (accCode[i] - 1) / 30.f);
            if (gyrCode)    gyrRef[i] = 25.f * powf(1.046f, gyrCode - 1);
        }
        accFs = 2; // 8g
        gyrFs = 0; // 250dps
    } else {
        // MPU6500 family: ST_OTP = 2620 * 1.01^(code-1) LSB at +-2g / +-250dps
        uint8_t accCode[3], gyrCode[3];
        if (readBytes(REG_ST_ACCEL, 3, accCode) != ESP_OK) return err;
        if (readBytes(stGyroReg, 3, gyrCode) != ESP_OK) return err;
        for (int i = 0; i < 3; i++) {
            if (accCode[i]) accRef[i] = 2620.f * powf(1.01f, accCode[i] - 1) / 16384.f;
            if (gyrCode[i]) gyrRef[i] = 2620.f * powf(1.01f, gyrCode[i] - 1) / 131.f;
        }
        accFs = 0; // 2g
        gyrFs = 0; // 250dps
    }
    const float accLsb = 16384.f / float(1 << accFs); // LSB per g
    const float gyrLsb = 131.f / float(1 << gyrFs);   // LSB per deg/s

    // Save configuration, switch to the test full scale
    uint8_t savedGyroCfg, savedAccelCfg;
    if (readByte(REG_GYRO_CONFIG, &savedGyroCfg) != ESP_OK) return err;
    if (readByte(REG_ACCEL_CONFIG, &savedAccelCfg) != ESP_OK) return err;
    const uint8_t gyroCfg  = (savedGyroCfg  & ~(ST_ENABLE_BITS | FS_SEL_MASK)) | (gyrFs << 3);
    const uint8_t accelCfg = (savedAccelCfg & ~(ST_ENABLE_BITS | FS_SEL_MASK)) | (accFs << 3);

    auto setStimulus = [&](bool on) -> esp_err_t {
        const uint8_t st = on ? ST_ENABLE_BITS : 0;
        if (writeByte(REG_GYRO_CONFIG, gyroCfg | st) != ESP_OK) return err;
        return writeByte(REG_ACCEL_CONFIG, accelCfg | st);
    };
    // settle, then average one block of samples (accel x,y,z, gyro x,y,z in raw LSB)
    auto sampleBlock = [&](float out[6]) -> esp_err_t {
        vTaskDelay(pdMS_TO_TICKS(kSettleMs));
        int32_t sum[6] = {};
        for (int n = 0; n < kSamples; n++) {
            raw_axes_t a, g;
            if (motion(&a, &g) != ESP_OK) return err;
            sum[0] += a.x; sum[1] += a.y; sum[2] += a.z;
            sum[3] += g.x; sum[4] += g.y; sum[5] += g.z;
            vTaskDelay(pdMS_TO_TICKS(kSampleMs));
        }
        for (int i = 0; i < 6; i++) out[i] = float(sum[i]) / kSamples;
        return ESP_OK;
    };

    // Alternating measurement B S B S ... B
    float base[kPairs + 1][6], stim[kPairs][6];
    esp_err_t testErr = ESP_OK;
    for (int p = 0; p <= kPairs && testErr == ESP_OK; p++) {
        testErr = setStimulus(false);
        if (testErr == ESP_OK) testErr = sampleBlock(base[p]);
        if (p < kPairs) {
            if (testErr == ESP_OK) testErr = setStimulus(true);
            if (testErr == ESP_OK) testErr = sampleBlock(stim[p]);
        }
    }

    // Always try to restore, a sensor left in self-test mode is useless
    esp_err_t restoreErr = writeByte(REG_GYRO_CONFIG, savedGyroCfg & ~ST_ENABLE_BITS);
    if (restoreErr == ESP_OK) restoreErr = writeByte(REG_ACCEL_CONFIG, savedAccelCfg & ~ST_ENABLE_BITS);
    vTaskDelay(pdMS_TO_TICKS(kSettleMs));
    if (testErr != ESP_OK || restoreErr != ESP_OK) {
        ESP_LOGE(TAG, "self-test aborted, I2C error (test %s, restore %s)",
                 esp_err_to_name(testErr), esp_err_to_name(restoreErr));
        return err = (testErr != ESP_OK) ? testErr : restoreErr;
    }

    // Stimulus response per pair against the interpolated base, median over the pairs
    for (int axis = 0; axis < 6; axis++) {
        float resp[kPairs];
        for (int p = 0; p < kPairs; p++) {
            resp[p] = stim[p][axis] - 0.5f * (base[p][axis] + base[p + 1][axis]);
        }
        const float spread = *std::max_element(resp, resp + kPairs) - *std::min_element(resp, resp + kPairs);
        const float r = fabsf(median(resp, kPairs));
        if (axis < 3) {
            rep.accel[axis] = r / accLsb;
            rep.accel_spread[axis] = spread / accLsb;
        } else {
            rep.gyro[axis - 3] = r / gyrLsb;
            rep.gyro_spread[axis - 3] = spread / gyrLsb;
        }
    }

    // Acceptance criteria, per InvenSense self-test application notes
    // MPU6050: within +-14% of the factory trim; MPU6500 family: 50..150% of the OTP reference.
    // Without OTP code: absolute limits of the response.
    const float minRatio = (family == StFamily::MPU6050) ? 0.86f : 0.5f;
    const float maxRatio = (family == StFamily::MPU6050) ? 1.14f : 1.5f;
    const float accAbsMin = (family == StFamily::MPU6050) ? 0.3f : 0.225f;   // g
    const float accAbsMax = (family == StFamily::MPU6050) ? 0.95f : 0.675f;
    const float gyrAbsMin = (family == StFamily::MPU6050) ? 10.f : 20.f;     // deg/s
    const float gyrAbsMax = (family == StFamily::MPU6050) ? 105.f : 60.f;

    auto check = [&](float resp, float ref, float absMin, float absMax, float& ratio) -> bool {
        if (ref > 0.f) {
            ratio = resp / ref;
            return ratio >= minRatio && ratio <= maxRatio;
        }
        ratio = 0.f; // no factory reference
        return resp >= absMin && resp <= absMax;
    };
    const char axisName[3] = {'X', 'Y', 'Z'};
    for (int i = 0; i < 3; i++) {
        const bool accOk = check(rep.accel[i], accRef[i], accAbsMin, accAbsMax, rep.accel_ratio[i]);
        const bool gyrOk = check(rep.gyro[i], gyrRef[i], gyrAbsMin, gyrAbsMax, rep.gyro_ratio[i]);
        if (!accOk) *result |= SELF_TEST_ACCEL_FAIL;
        if (!gyrOk) *result |= SELF_TEST_GYRO_FAIL;
        ESP_LOGI(TAG, "accel %c: %.3fg (ref %.3fg, %3.0f%%, spread %.3fg) %s", axisName[i],
                 rep.accel[i], accRef[i], rep.accel_ratio[i] * 100.f, rep.accel_spread[i], accOk ? "ok" : "FAIL");
        ESP_LOGI(TAG, "gyro  %c: %.1fdps (ref %.1fdps, %3.0f%%, spread %.1fdps) %s", axisName[i],
                 rep.gyro[i], gyrRef[i], rep.gyro_ratio[i] * 100.f, rep.gyro_spread[i], gyrOk ? "ok" : "FAIL");
    }
    ESP_LOGI(TAG, "self-test (WHO_AM_I 0x%02X): accel %s, gyro %s", who,
             (*result & SELF_TEST_ACCEL_FAIL) ? "FAIL" : "pass", (*result & SELF_TEST_GYRO_FAIL) ? "FAIL" : "pass");

    if (report) *report = rep;
    return err = ESP_OK;
}

}  // namespace mpud
