/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "PressureSensor.h"

#include "bme280_spi.h"
#include "spl06_007.h"
#include "math/Units.h"
#include "../SensorMgr.h"
#include "setup/SetupNG.h"
#include "math/Floats.h"
#include "logdefnone.h"

#include <freertos/FreeRTOS.h>

PressureSensor *baroSensor = nullptr;
PressureSensor *teSensor = nullptr;

constexpr int DUTY_CYCLE_MS = 100; // 100ms cycle time for pressure sensors
// the static pressure for the 5 s average of the altimeter setup, the TE only for its latest readings
constexpr size_t HSIZE_STATIC = 5000 / DUTY_CYCLE_MS;
constexpr size_t HSIZE_TE = 1000 / DUTY_CYCLE_MS;

PressureSensor::PressureSensor(SensorId id) :
    SensorTP<pascal_t>(nullptr, (id.type == SensorType::STATIC_PRESSURE) ? HSIZE_STATIC : HSIZE_TE, DUTY_CYCLE_MS, 100)
{
    _id = id;
    if ( SetupCommon::isMaster() ) {
        _id.flags |= SensorId::SENSOR_LOCAL;
    }
    if (id.type == SensorType::STATIC_PRESSURE) {
        _valid_time_ms = 3000; // 3 seconds for the barometric altimeter
        setNVSVar(&statp);
    }
}

PressureSensor::~PressureSensor() {
    if (this == baroSensor) {
        baroSensor = nullptr;
    } else if (this == teSensor) {
        teSensor = nullptr;
    }
}

// void PressureSensor::postProcess() {
//     // dump sigma
//     ESP_LOGI(FNAME, "PressureSensor sigma: %.3f", std::sqrt(getVariance(10000)));
// }

meter_t PressureSensor::readAltitude(pascal_t qnh, bool& success) {
    success = getHeadValid();
    return Units::calcAltitude( qnh, getHead() );
}

meter_t PressureSensor::readAltitudeISA(bool& success) {
    success = getHeadValid();
    return Units::calcAltitudeISA(getHead());
}

static PressureSensor* factory(PressureSensor::PSens_Type type, SensorType t)
{
    PressureSensor* ret = nullptr;
    switch (type) {
    case PressureSensor::SPL06_007:
    {
        ret = new SPL06_007(t);
        break;
    }
    case PressureSensor::BME280_SPI:
        ret = new BME280_SPI(t);
        break;
    default:
        ESP_LOGI(FNAME, "Not supported sensor");
        break;
    }
    return ret;
}

PressureSensor* PressureSensor::probeAll(SensorType typ) {
    PressureSensor* p_sens = nullptr;
    // Probe any kind of ever known sensors
    for ( PSens_Type pst = SPL06_007; pst < PS_MAX_TYPES; pst = static_cast<PSens_Type>(pst + 1) ) {
        p_sens = factory(pst, typ);
        if ( p_sens ) {
            if (p_sens->probe() ) {
                ESP_LOGI(FNAME, "Found %s as sensor %d", p_sens->name(), typ);
                p_sens->setup();
                break;
            }
            else {
                delete p_sens;
                p_sens = nullptr;
            }
        }
        vTaskDelay(20 / portTICK_PERIOD_MS);
    }

    if ( ! p_sens ) {
        ESP_LOGW(FNAME, "Sensor not found for type %d", typ);
    }

    return p_sens;
}
