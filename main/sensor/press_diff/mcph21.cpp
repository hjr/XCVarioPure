/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "mcph21.h"

#include "setup/SetupNG.h"
#include "logdefnone.h"

#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>



// V1.0 chip
#define I2C_ADDRESS_MCPH21    0x7F  //  Datasheet testcode: IC_Send(0xFE,..) what is 7F shifted right 1 bit

// V1.2 chip (datasheet MCP-H21 V1.2, chapter 5 and the I2C reference routine)
constexpr uint8_t I2C_ADDRESS_MCPH21_V12 = 0x36;
constexpr uint8_t REG_STATUS  = 0xD0; // busy, mode, EE crc, diag, data ready, init busy
constexpr uint8_t REG_PDATA   = 0xD1; // 24 bit pressure, two's complement
constexpr uint8_t REG_TDATA   = 0xD4; // 16 bit temperature, two's complement, T(°C) = TCode
constexpr uint8_t REG_UUID    = 0xCC; // 4 bytes
constexpr uint8_t REG_CRCOUT  = 0xD8;
constexpr uint8_t REG_SRST    = 0xDD; // write 0x59 for a soft reset
constexpr uint8_t REG_ADC_CTRL = 0xDE; // measurement trigger in single mode
constexpr uint8_t STATUS_BUSY     = 1 << 7;
constexpr uint8_t STATUS_MODE     = 3 << 5;
constexpr uint8_t STATUS_EE_CRC   = 1 << 4;
constexpr uint8_t STATUS_DIAG     = 1 << 3;
constexpr uint8_t STATUS_DATA_RDY = 1 << 1;
constexpr uint8_t STATUS_INIT     = 1 << 0;
constexpr uint8_t MODE_CONTINUOUS = 0;
constexpr uint8_t MODE_SINGLE     = 1;
constexpr uint8_t TRIGGER_MEASURE = 0x28; // as in the reference routine
constexpr int MAX_STALE_READS = 5; // tolerate 5 reads w/o new data (0.5 sec), then report a failure

// Long term stability of Sensor as from datasheet FS* 0.15 + 0.3 (dT) % per year -> 16777216 * 0.00015 = 2516
// pressure for minimum of 60 Pa: 911868 Offset according to datasheet: 838861, difference: ~73000 and ~1% FS of 7549746
// raised to 100000 to be on the safe side, which is ~1.3% FS, but still much less than 10% FS which is the minimum step
// size of the sensor output according to the datasheet (10% of 2^24 counts = 1677721 counts) and also much less than the
// typical long term drift of the sensor (0.15% FS per year = 2516 counts per year)
// V1.0 and V1.2 have the same output range (OL 838861 at 0 kPa, OH 7549746 at 5 kPa).
#define MAX_AUTO_CORRECTED_OFFSET 100000

// MCPH21D sensor full scale range and units
// P(kPa) = A * PCode / FS + B, A = 6.25, B = -0.625 for both 0..5 kPa versions
// FS: V1.0 2^23, V1.2 2^23-1

MCPH21::MCPH21() : AsSensI2c()
{
    changeConfig();
}

MCPH21::~MCPH21()
{
    if (_dev) {
        i2c_master_bus_rm_device(_dev);
        _dev = NULL;
    }
}

bool MCPH21::probe()
{
    ESP_LOGI(FNAME, "MCPH21 probe");
    _v12 = false;
    if ( probeV10() ) {
        return true;
    }
    if ( probeV12() ) {
        _v12 = true;
        changeConfig(); // the scale differs slightly
        return true;
    }
    ESP_LOGE(FNAME, "MCPH21 probe FAIL");
    return false;
}

bool MCPH21::probeV10()
{
    if ( !probe_i2c(I2C_ADDRESS_MCPH21) ) {
        return false;
    }

    uint8_t reg = 0x01;
    uint8_t byte;
    esp_err_t err = i2c_master_transmit_receive(_dev, &reg, 1, &byte, 1, 10);
    if (err != ESP_OK) {
        ESP_LOGI(FNAME, "MCPH21 selftest read Chip ID reg 0x01 failed");
        i2c_master_bus_rm_device(_dev);
        _dev = NULL;
        return false;
    }
    else {
        ESP_LOGI(FNAME, "MCPH21 selftest read Chip ID reg 0x01: %x ", byte);
    }
    reg = 0xA8;
    err = i2c_master_transmit_receive(_dev, &reg, 1, &byte, 1, 10);
    if (err != ESP_OK) {
        ESP_LOGI(FNAME, "MCPH21 selftest read Chip ID reg 0xA8 failed");
        i2c_master_bus_rm_device(_dev);
        _dev = NULL;
        return false;
    }
    else {
        ESP_LOGI(FNAME, "MCPH21 selftest read Chip ID reg 0xA8: %x", byte);
    }
    return true;
}

bool MCPH21::probeV12()
{
    if ( !probe_i2c(I2C_ADDRESS_MCPH21_V12) ) {
        return false;
    }
    // there is no chip id, a readable status register has to do
    uint8_t status;
    if ( !readStatus(status) ) {
        ESP_LOGI(FNAME, "MCPH21 V1.2 status read failed");
        i2c_master_bus_rm_device(_dev);
        _dev = NULL;
        return false;
    }
    ESP_LOGI(FNAME, "MCPH21 V1.2 found, status %02x", status);
    return true;
}

bool MCPH21::setup()
{
    if ( _v12 ) {
        if ( !setupV12() ) {
            return false;
        }
        return AirspeedSensor::setup();
    }

    // V1.0: set continuous mode
    uint8_t tx[2] = { 0x30, 0x0B }; // continuous mode, sleep 62.5msec
    esp_err_t err = i2c_master_transmit(_dev, tx, 2, 10);

    if (err != ESP_OK) {
        ESP_LOGE(FNAME, "MCPH21: failed to set continuous mode: %s", esp_err_to_name(err));
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(6));

    return AirspeedSensor::setup();
}

// The work mode of the V1.2 chip comes from its EEPROM. Program continuous mode once, when needed.
bool MCPH21::setupV12()
{
    uint8_t status = 0;
    if ( !waitIdle(1000) || !readStatus(status) ) {
        ESP_LOGE(FNAME, "MCPH21 V1.2 not ready");
        return false;
    }
    if ( status & STATUS_EE_CRC ) {
        ESP_LOGW(FNAME, "MCPH21 V1.2 warning: EEPROM CRC flag set");
    }
    if ( status & STATUS_DIAG ) {
        ESP_LOGW(FNAME, "MCPH21 V1.2 warning: diagnostic flag set");
    }

    uint8_t mode = (status & STATUS_MODE) >> 5;
    if ( mode == MODE_SINGLE ) {
        ESP_LOGW(FNAME, "MCPH21 V1.2 in single mode, program continuous mode into its EEPROM");
        if ( setContinuousModeNvm() && waitIdle(1000) && readStatus(status) ) {
            mode = (status & STATUS_MODE) >> 5;
            ESP_LOGI(FNAME, "MCPH21 V1.2 after NVM update: status %02x, mode %d", status, mode);
        }
        else {
            ESP_LOGE(FNAME, "MCPH21 V1.2 NVM update failed");
        }
        if ( mode == MODE_SINGLE ) {
            // keep it working anyway, trigger each measurement
            ESP_LOGW(FNAME, "MCPH21 V1.2 stays in single mode, trigger measurements");
            _trigger = true;
            if ( !writeReg(REG_ADC_CTRL, TRIGGER_MEASURE) ) {
                return false;
            }
            vTaskDelay(pdMS_TO_TICKS(20));
            return true;
        }
    }
    if ( mode != MODE_CONTINUOUS ) {
        // debug or MBIST mode
        ESP_LOGE(FNAME, "MCPH21 V1.2 unexpected mode %d, status %02x", mode, status);
        return false;
    }
    _trigger = false;
    return true;
}

void MCPH21::changeConfig()
{
    const float fs = _v12 ? 8388607.f : 8388608.f;
    setMultiplier(6250.f / fs * ((100.0 + speedcal.get()) / 100.0));
    ESP_LOGI(FNAME, "changeConfig, speed multiplier %f, speed cal: %f ", getMultiplier(), speedcal.get());
}

bool MCPH21::fetch_pressure(int32_t &p, uint16_t &t)
{
    return _v12 ? fetchV12(p) : fetchV10(p);
}

bool MCPH21::fetchV10(int32_t &p)
{
    // ESP_LOGI(FNAME,"MCPH21::fetch_pressure");
    uint8_t reg = 0x06;
    uint8_t pres[3];
    esp_err_t err = i2c_master_transmit_receive(_dev, &reg, 1, pres, 3, 10);
    if (err != ESP_OK)
    {
        ESP_LOGW(FNAME, "fetch_pressure readBytes I2C error");
        return false;
    }

    p = (int32_t(pres[0]) << 16) + (int32_t(pres[1]) << 8) + int32_t(pres[2]);
    if (p & 0x800000) p |= 0xFF000000; // sign extend negative numbers

    return true;
}

bool MCPH21::fetchV12(int32_t &p)
{
    uint8_t status;
    if ( !readStatus(status) ) {
        ESP_LOGW(FNAME, "fetch_pressure status I2C error");
        return false;
    }
    if ( status & STATUS_INIT ) {
        // power on or EEPROM load in progress, no valid data
        return false;
    }
    if ( status & STATUS_DATA_RDY ) {
        _stale = 0;
    }
    else if ( ++_stale > MAX_STALE_READS ) { // includes a busy measurement
        // no new data for a while, the sensor stopped measuring
        ESP_LOGW(FNAME, "fetch_pressure no new data, status %02x", status);
        return false;
    }
    // else: the registers still hold the last measurement, take it once more

    uint8_t pres[3];
    if ( !readRegs(REG_PDATA, pres, 3) ) {
        ESP_LOGW(FNAME, "fetch_pressure readBytes I2C error");
        return false;
    }
    p = (int32_t(pres[0]) << 16) | (int32_t(pres[1]) << 8) | int32_t(pres[2]);
    if (p & 0x800000) p |= 0xFF000000; // sign extend negative numbers

    if ( _trigger ) {
        writeReg(REG_ADC_CTRL, TRIGGER_MEASURE); // the next one, ready on the next fetch
    }
    return true;
}

bool MCPH21::offsetPlausible(int32_t offset)
{
    constexpr int lower_val = 838861 - MAX_AUTO_CORRECTED_OFFSET;
    constexpr int upper_val = 838861 + MAX_AUTO_CORRECTED_OFFSET;
    bool plausible = (offset > lower_val) && (offset < upper_val);
    ESP_LOGI(FNAME, "offsetPlausible( %ld ) Deviation: %.1f%% RET:%d", offset, (((float)offset - 838861.0f) / MAX_AUTO_CORRECTED_OFFSET) * 100.0f, plausible);
    return plausible;
}

int MCPH21::getMaxACOffset()
{
    return MAX_AUTO_CORRECTED_OFFSET;
}

float MCPH21::getTemperature()
{
    uint8_t t_buf[2];
    if ( _v12 ) {
        if ( !readRegs(REG_TDATA, t_buf, 2) ) {
            return 0.f;
        }
        return int16_t((t_buf[0] << 8) | t_buf[1]); // T(°C) = TCode
    }

    uint8_t reg = 0x09;
    esp_err_t err = i2c_master_transmit_receive(_dev, &reg, 1, t_buf, 2, 10);

    float temp = 0.f;
    if (err != ESP_OK)
    {
        ESP_LOGI(FNAME, "MCPH21 read temperature 0x09 failed");
        return 0.0;
    }
    else
    {
        int t = t_buf[0] * 256 + t_buf[1];
        temp = t / 256.0;
        ESP_LOGI(FNAME, "MCPH21 T val read ok: T: %.2f", temp);
    }
    return temp;
}

// V1.2 register access
bool MCPH21::writeReg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { reg, val };
    return i2c_master_transmit(_dev, tx, 2, 10) == ESP_OK;
}

bool MCPH21::readRegs(uint8_t reg, uint8_t *buf, int n)
{
    return i2c_master_transmit_receive(_dev, &reg, 1, buf, n, 10) == ESP_OK;
}

bool MCPH21::waitIdle(int timeout_ms)
{
    for (int t = 0; t < timeout_ms; t++) {
        uint8_t status;
        if ( !readStatus(status) ) {
            return false;
        }
        if ( (status & (STATUS_BUSY | STATUS_INIT)) == 0 ) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return false;
}

// One time EEPROM update to continuous measurement mode, sequence and delays exactly as in
// the V1.2 reference routine MCP_H11_H21_Set_Continuous_Mode(). Takes ~3.5 sec.
bool MCPH21::setContinuousModeNvm()
{
    auto wr = [this](uint8_t reg, uint8_t val, int delay_ms) {
        bool ok = writeReg(reg, val);
        if ( delay_ms ) { vTaskDelay(pdMS_TO_TICKS(delay_ms)); }
        return ok;
    };

    // enter debug mode
    if ( !wr(0xE3, 0x6A, 50) || !wr(0xE3, 0xA5, 50) ) { return false; }
    // read the UUID, it unlocks the NVM
    uint8_t uuid[4];
    if ( !readRegs(REG_UUID, uuid, 4) ) { return false; }
    vTaskDelay(pdMS_TO_TICKS(50));
    uint8_t status;
    if ( !readStatus(status) || status != 0x40 ) {
        ESP_LOGE(FNAME, "MCPH21 V1.2 debug mode not entered, status %02x", status);
        return false;
    }
    // unlock the NVM with the UUID complement
    if ( !wr(0xE0, ~uuid[0], 50) || !wr(0xE1, ~uuid[1], 50)
        || !wr(0xE2, ~uuid[2], 50) || !wr(0xE3, ~uuid[3], 100) ) { return false; }
    // continuous mode config
    if ( !wr(0xE0, 0x70, 50) || !wr(0xE1, 0x00, 50) || !wr(0xE2, 0xA5, 500) ) { return false; }
    // trigger the NVM CRC calculation
    if ( !wr(0xE0, 0x00, 50) || !wr(0xE1, 0x7D, 50) || !wr(0xE2, 0x78, 1000) ) { return false; }
    // write the calculated CRC back to the NVM
    uint8_t crc;
    if ( !readRegs(REG_CRCOUT, &crc, 1) ) { return false; }
    vTaskDelay(pdMS_TO_TICKS(50));
    if ( !wr(0xE0, 0x7E, 0) || !wr(0xE1, crc, 50) || !wr(0xE2, 0xA5, 200) ) { return false; }
    // software reset, loads the new config
    bool ok = wr(REG_SRST, 0x59, 1000);
    ESP_LOGI(FNAME, "MCPH21 V1.2 NVM updated, crc %02x", crc);
    return ok;
}
