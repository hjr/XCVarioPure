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
// the next slot in the low byte, the count in the high byte
static constexpr const char *KEY_INDEX = "idx";
static constexpr const char *KEY_EVENT_INDEX = "eidx";
static constexpr const char *KEY_SEQ = "seq";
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
        _seq = nextSeq();
        _events = 0;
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
    r.events = _events;
    if ( _events ) {
        r.flags |= FlightRecord::OVERLOAD;
    }
    r.seq = _seq;
    store(r);
}

void FlightBook::addEvent(OverloadEvent e)
{
    e.flight_seq = _flying ? _seq : 0;
    if ( _flying && _events < UINT8_MAX ) {
        _events++;
    }
    if ( ! ringWrite(KEY_EVENT_INDEX, 'e', &e, sizeof(e)) ) {
        ESP_LOGE(FNAME, "flight book: event write failed");
    }
}

void FlightBook::logFactoryReset()
{
    FlightRecord r = {};
    if ( Clock::isValidUTC() ) {
        r.takeoff_utc = (uint32_t)(Clock::getMillisUTC() / 1000);
    }
    else {
        r.flags |= FlightRecord::TIME_UNKNOWN;
    }
    r.duration_s = 88;
    r.flags |= FlightRecord::FACTORY_RESET;
    r.seq = nextSeq();
    store(r);
}

uint16_t FlightBook::nextSeq()
{
    nvs_handle_t h;
    uint16_t seq = 0;
    if ( nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK ) {
        nvs_get_u16(h, KEY_SEQ, &seq);
        if ( ++seq == 0 ) {
            seq = 1; // 0 means no flight
        }
        if ( nvs_set_u16(h, KEY_SEQ, seq) == ESP_OK ) {
            nvs_commit(h);
        }
        nvs_close(h);
    }
    return seq;
}

void FlightBook::store(const FlightRecord &r)
{
    if ( ! ringWrite(KEY_INDEX, 'f', &r, sizeof(r)) ) {
        ESP_LOGE(FNAME, "flight book: flight write failed");
    }
}

// a ring of CAPACITY blobs, keys <prefix>00 .. <prefix>49, and its index
bool FlightBook::ringWrite(const char *index_key, char prefix, const void *rec, size_t len)
{
    nvs_handle_t h;
    if ( nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK ) {
        return false;
    }
    uint16_t idx = 0;
    nvs_get_u16(h, index_key, &idx);
    int next = (idx & 0xff) % CAPACITY;
    int count = std::min(idx >> 8, CAPACITY);
    char key[8];
    snprintf(key, sizeof(key), "%c%02d", prefix, next);
    esp_err_t e = nvs_set_blob(h, key, rec, len);
    if ( e == ESP_OK ) {
        next = (next + 1) % CAPACITY;
        count = std::min(count + 1, CAPACITY);
        e = nvs_set_u16(h, index_key, (uint16_t)(next | (count << 8)));
    }
    if ( e == ESP_OK ) {
        e = nvs_commit(h);
    }
    nvs_close(h);
    return e == ESP_OK;
}

int FlightBook::ringCount(const char *index_key)
{
    nvs_handle_t h;
    if ( nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK ) {
        return 0; // nothing stored yet
    }
    uint16_t idx = 0;
    nvs_get_u16(h, index_key, &idx);
    nvs_close(h);
    return std::min(idx >> 8, CAPACITY);
}

bool FlightBook::ringRead(const char *index_key, char prefix, int i, void *rec, size_t len)
{
    nvs_handle_t h;
    if ( i < 0 || nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK ) {
        return false;
    }
    uint16_t idx = 0;
    nvs_get_u16(h, index_key, &idx);
    bool ok = i < std::min(idx >> 8, CAPACITY);
    if ( ok ) {
        char key[8];
        snprintf(key, sizeof(key), "%c%02d", prefix, ((idx & 0xff) + 2 * CAPACITY - 1 - i) % CAPACITY);
        size_t got = len;
        ok = nvs_get_blob(h, key, rec, &got) == ESP_OK && got == len;
    }
    nvs_close(h);
    return ok;
}

int FlightBook::count() const
{
    return ringCount(KEY_INDEX);
}

bool FlightBook::read(int i, FlightRecord &r) const
{
    return ringRead(KEY_INDEX, 'f', i, &r, sizeof(r));
}

int FlightBook::eventCount() const
{
    return ringCount(KEY_EVENT_INDEX);
}

bool FlightBook::readEvent(int i, OverloadEvent &e) const
{
    return ringRead(KEY_EVENT_INDEX, 'e', i, &e, sizeof(e));
}
