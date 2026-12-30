/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "FlightBook.h"

#include "driver/time/Clock.h"
#include "logdefnone.h"

#include <nvs.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

FlightBook flightBook;

static constexpr const char *NVS_NAMESPACE = "FlightBook";
static constexpr const char *KEY_INDEX = "idx"; // the next slot in the low byte, the count in the high byte
// the airborne state follows the takeoff by this much
static constexpr uint32_t AIRBORNE_DELAY_MS = 11000;
static constexpr uint32_t GROUND_BUCKET_MS = 8000;

void FlightBook::Peaks::add(gee_t gx, gee_t gn, mps_t tas)
{
    g_max = std::max(g_max, gx);
    g_min = std::min(g_min, gn);
    tas_max = std::max(tas_max, tas);
}

static int16_t centiG(gee_t g)
{
    return (int16_t)std::lround(std::clamp(g, -300.f, 300.f) * 100.f);
}

void FlightBook::step(uint32_t now_ms, bool airborne, gee_t g_max, gee_t g_min, mps_t tas)
{
    if ( ! _flying && ! airborne ) {
        if ( _bucket_ms == 0 || now_ms - _bucket_ms >= GROUND_BUCKET_MS ) {
            _ground[1] = _ground[0];
            _ground[0].start(g_max, g_min, tas);
            if ( _bucket_ms == 0 ) {
                _ground[1] = _ground[0];
            }
            _bucket_ms = now_ms;
        }
        else {
            _ground[0].add(g_max, g_min, tas);
        }
        return;
    }
    if ( airborne && ! _flying ) {
        _flying = true;
        _takeoff_ms = now_ms - AIRBORNE_DELAY_MS;
        _air.start(g_max, g_min, tas);
        if ( _bucket_ms != 0 ) {
            _air.add(_ground[0]);
            _air.add(_ground[1]);
        }
        _bucket_ms = 0;
        return;
    }
    if ( airborne ) {
        _air.add(g_max, g_min, tas);
        return;
    }
    _flying = false;
    const uint32_t dur_ms = now_ms - _takeoff_ms;
    FlightRecord r = {};
    if ( Clock::isValidUTC() ) {
        r.takeoff_utc = (uint32_t)((Clock::getMillisUTC() - (int64_t)dur_ms) / 1000);
    }
    else {
        r.flags |= FlightRecord::TIME_UNKNOWN;
    }
    r.duration_s = (uint16_t)std::min<uint32_t>(dur_ms / 1000, UINT16_MAX);
    r.g_max_cg = centiG(_air.g_max);
    r.g_min_cg = centiG(_air.g_min);
    r.tas_max_dms = (uint16_t)std::lround(std::clamp(_air.tas_max, 0.f, 6000.f) * 10.f);
    store(r);
}

void FlightBook::store(const FlightRecord &r)
{
    nvs_handle_t h;
    if ( nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK ) {
        ESP_LOGE(FNAME, "flight book: NVS open failed");
        return;
    }
    uint16_t idx = 0;
    nvs_get_u16(h, KEY_INDEX, &idx);
    int next = (idx & 0xff) % CAPACITY;
    int count = std::min(idx >> 8, CAPACITY);
    char key[8];
    snprintf(key, sizeof(key), "f%02d", next);
    esp_err_t e = nvs_set_blob(h, key, &r, sizeof(r));
    if ( e == ESP_OK ) {
        next = (next + 1) % CAPACITY;
        count = std::min(count + 1, CAPACITY);
        e = nvs_set_u16(h, KEY_INDEX, (uint16_t)(next | (count << 8)));
    }
    if ( e == ESP_OK ) {
        e = nvs_commit(h);
    }
    nvs_close(h);
    if ( e != ESP_OK ) {
        ESP_LOGE(FNAME, "flight book: NVS write failed %d", (int)e);
    }
}

int FlightBook::count() const
{
    nvs_handle_t h;
    if ( nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK ) {
        return 0; // nothing stored yet
    }
    uint16_t idx = 0;
    nvs_get_u16(h, KEY_INDEX, &idx);
    nvs_close(h);
    return std::min(idx >> 8, CAPACITY);
}

bool FlightBook::read(int i, FlightRecord &r) const
{
    nvs_handle_t h;
    if ( i < 0 || nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK ) {
        return false;
    }
    uint16_t idx = 0;
    nvs_get_u16(h, KEY_INDEX, &idx);
    bool ok = i < std::min(idx >> 8, CAPACITY);
    if ( ok ) {
        char key[8];
        snprintf(key, sizeof(key), "f%02d", ((idx & 0xff) + 2 * CAPACITY - 1 - i) % CAPACITY);
        size_t len = sizeof(r);
        ok = nvs_get_blob(h, key, &r, &len) == ESP_OK && len == sizeof(r);
    }
    nvs_close(h);
    return ok;
}
