/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "BatteryVoltage.h"
#include "sensor/SensorMgr.h"
#include "math/Floats.h"
#include "logdefnone.h"

BatteryVoltage *batSensor = nullptr;

constexpr int SENSOR_HISTORY_LENGTH_MS = 100;  // kind of no history
constexpr int DUTY_CYCLE_MS = 100; // 100ms cycle time for adc
constexpr size_t HSIZE = SENSOR_HISTORY_LENGTH_MS / DUTY_CYCLE_MS;
static __attribute__((aligned(4))) volt_t batv_buffer[ HSIZE + 1 ];

// multiplier - Uin(Umeasured) := ? ; including 1/1000, because adc measures in mV
const float BatteryVoltage::_Multiplier = (22.0+1.2)/1200.f;

BatteryVoltage::BatteryVoltage() :
    AnalogInput(batv_buffer, HSIZE, DUTY_CYCLE_MS, 0),
    _lpf_volt(0.35)
{
    _id = SensorId(SensorType::BATTERY_VOLTAGE, SensorId::SENSOR_LOCAL | SensorId::SENSOR_ESSENTIAL | 15);
    // it is essential, because it is not part of the Sim dataset
    _valid_time_ms = 10000; // 10 seconds
    _lpf_volt.reset(12.8f); // expect a 12V system by default
    // do not implant the filter, because it would mess the .1 rounded values
}

BatteryVoltage::~BatteryVoltage() {
    batSensor = nullptr;
}

bool BatteryVoltage::setup() {
    begin(ADC_ATTEN_DB_0, ADC_UNIT_1, ADC_CHANNEL_7, true);
    setAdjust(factory_volt_adjust.get());

    volt_t v = selfTest();
    return v > 1 && v < 28.0; // plausible
}

// The low pass filter starts at 12.8V (alpha 0.35), read until the start value is gone (0.65^18 < 0.1%).
// A read that collides with the sensor task fails and is skipped (the ADC oneshot driver locks the unit).
volt_t BatteryVoltage::selfTest() {
    constexpr int SETTLE_READS = 18;
    volt_t v;
    for (int i = 0; i < SETTLE_READS; i++) {
        if (doRead(v)) {
            pushAndPublish(v, Clock::getMillis());
        }
    }
    return get();
}

void BatteryVoltage::setAdjust(float adj){
    _adjust_factor = (100.f + adj) / 100.f;
}

bool BatteryVoltage::doRead(volt_t& val) {

    if ( AnalogInput::doRead(val) ) {
        ESP_LOGI(FNAME, "Battery reading: %.3f/%.3f", val, val * _Multiplier);
        // damp the plain reading, apply the adjustment on the output: an adjustment change takes effect at once
        val = _lpf_volt.filter(val * _Multiplier) * _adjust_factor;
        // only push changes beyond .1V difference to the blackboard
        // a way to avoid frequent updates for minor voltage changes
        // and non conform with the sensor base's usual behavior
        if (std::fabsf(val - battery_voltage.get()) > 0.1) {
            // round and set
            val = fast_roundf(val);
            battery_voltage.set(val);
        }
        return true;
    }
    return false;
}

