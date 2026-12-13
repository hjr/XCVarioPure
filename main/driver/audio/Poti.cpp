/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "Poti.h"
#include "driver/time/Clock.h"
#include "logdefnone.h"

#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_system.h>

#include <cmath>


float Poti::RANGE;

Poti::Poti(void (*mcb)(), void (*ucb)()) :
    Clock_I(1),
    _mute_cb(mcb),
    _unmute_cb(ucb)
{
}

// write/read-back self-test. In: *readback the value to write (default TEST_WIPER), out: the value read
// (-1: no answer). Waits for a running volume ramp to end, and restores the wiper afterwards.
// The caller has to mute the amplifier, the test value is a volume setting.
bool Poti::selfTest(int *readback) {
    const uint16_t test = readback ? *readback : TEST_WIPER;
    for (int i = 0; i < 50 && lastWiperValue != targetWiperValue; i++) {
        vTaskDelay(pdMS_TO_TICKS(20)); // volume ramp still running
    }
    uint16_t wiper = 0xffff;
    bool answered = writeWiper(test) && readWiper(wiper);
    if (readback) { *readback = answered ? wiper : -1; }
    writeWiper(lastWiperValue); // restore the volume
    if (!answered) {
        ESP_LOGE(FNAME, "Poti read-back failed, write %d, no answer, error count %d", test, errorcount);
        return false;
    }
    if (wiper != test) {
        ESP_LOGE(FNAME, "Poti read-back failed, write %d != read %d", test, wiper);
        return false;
    }
    ESP_LOGI(FNAME, "Poti read-back OK");
    return true;
}

bool Poti::tick() {
    if (lastWiperValue != targetWiperValue) {
        int step = (targetWiperValue > lastWiperValue) ? 1 : -1;
        lastWiperValue += std::abs(targetWiperValue - lastWiperValue) > 5 ? step * 5 : step;
        writeWiper(lastWiperValue);
        ESP_LOGI(FNAME, "write %d", lastWiperValue);
        if ( lastWiperValue == 0 ) {
            _mute_cb();
        }
        return false;
    }
    ESP_LOGI(FNAME, "soft %d, ival %d", targetWiperValue, lastWiperValue);

    return true;
}

void Poti::softSetVolume(float val)
{
    targetWiperValue = calcDbFromVolume(val);
    if (targetWiperValue > 0) {
        _unmute_cb();
    }

    if (lastWiperValue != targetWiperValue)
    {
        Clock::start(this);
    }
}

// bool Poti::readVolume( float &val ) {
// ...
// }

// 0 .. 100%
bool Poti::writeVolume(float val)
{
    int ival = calcDbFromVolume(val);
    ESP_LOGI(FNAME, "range %d, ival %d", (int)RANGE, ival);

    return writeWiper(ival);
}

// db mapping of volume 0..100% range
constexpr int Poti::calcDbFromVolume(float val)
{
    float db = (powf(1. + 9., val / 100.) - 1.) / 9.;
    return (int)(db * RANGE);
}
