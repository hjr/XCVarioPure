/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/
 
/*
 * Factory test catalog. Lives in flash only, not in NVS.
 *
 *  scale  raw steps per unit, e.g. unit "V" with scale 100 -> ft::check()/ft::set() take 1/100 V.
 *         0 = pure pass/fail test, the value is an optional error code.
 *  lo/hi  limits in the unit, converted to raw values at compile time.
 *         lo == hi == 0: no limit window, the value is informational and the
 *         verdict comes from the caller (ft::set()).
 *         lo == hi != 0: the value must match exactly.
 *  Raw values are stored as int16 (-32768 ... 32767).
 *
 *  Adding a test: append an id to Test and an entry to catalog, in the same order
 *  (checked at compile time). This changes the blob layout; an old blob is then
 *  rejected (test count check) and the log starts empty.
 *
 *  The report lists the tests in this order.
 */
#pragma once

#include "math/Units.h"

#include <cstdint>

namespace ft {

enum Test : uint8_t {
    // same order as catalog
    SERIAL_S1,
    SERIAL_S2,
    CAN,
    IMU_ACC,
    IMU_GYRO,
    ACC_RES,
    ACC_BIAS,
    ACC_REF,
    AS_SENSOR,
    AS_TEMP,
    BARO,
    BARO_TEMP,
    TE,
    TE_TEMP,
    P_TEMP_D,
    P_DELTA,
    LEAK,
    BAT_METER,
    VOLT_ADJ,
    DIGI_POTI,
    AUDIO_OUT,
    DISPLAY,
    COUNT
};

struct Def {
    Test id;
    const char *name;
    const char *unit;
    int32_t scale;
    int32_t lo, hi; // raw
};

constexpr int32_t toRaw(float x, int32_t scale)
{
    return static_cast<int32_t>(x * scale + (x < 0 ? -0.5 : 0.5));
}

constexpr Def def(Test id, const char *name, const char *unit, int32_t scale, float lo, float hi)
{
    return Def{id, name, unit, scale, toRaw(lo, scale), toRaw(hi, scale)};
}

// airspeed sensor at rest: residual bias must stay below the dynamic pressure of 15 km/h (~10.6 Pa)
inline constexpr float AS_BIAS_MAX = Units::mps_to_pascal(Units::kmh_to_mps(15.f));

inline constexpr Def catalog[] = {
    def(SERIAL_S1, "Serial S1 loopback",             "bytes", 1,   43, 43),  // must match SerialLine::TEST_LEN
    def(SERIAL_S2, "Serial S2 loopback",             "bytes", 1,   43, 43),
    def(CAN,       "CAN interface loopback",         "bytes", 1,   7, 7),    // best frame, must match CANbus::TEST_LEN
    def(IMU_ACC,   "IMU accelerometer self-test",    "%",    1,    85, 115),    // worst axis, response vs. factory reference
    def(IMU_GYRO,  "IMU gyro self-test",             "%",    1,    85, 115),
    def(ACC_RES,   "Acc. calibration residual",      "m/s²", 1000, 0, 0.2),  // RMS of |g| mismatch over the 6 positions
    def(ACC_BIAS,  "Acc. calibration bias",          "m/s²", 1000, 0, 0.6),  // norm of the extracted bias
    def(ACC_REF,   "Acc. reference rotation",        "°",    100,  0, 3),    // sensor -> housing frame
    def(AS_SENSOR, "Airspeed sensor",                "Pa",   10,   -AS_BIAS_MAX, AS_BIAS_MAX), // offset corrected pressure, ~0 at rest
    def(AS_TEMP,   "Airspeed sensor temperature",    "°C",   1,   25, 55),
    def(BARO,      "Static pressure sensor",         "hPa",  10,   940, 1035), // self-test, and ambient pressure at the test site
    def(BARO_TEMP, "Static sensor temperature",      "°C",   1,   20, 55),
    def(TE,        "TE pressure sensor",             "hPa",  10,   940, 1035), // self-test, and ambient pressure at the test site
    def(TE_TEMP,   "TE sensor temperature",          "°C",   1,   20, 55),
    def(P_TEMP_D,  "Static/TE temperature delta",    "°C",   10,   0, 4),    // same limit as the boot check in sensor.cpp
    def(P_DELTA,   "Static/TE pressure delta",       "hPa",  100,  0, 2.5),  // limit depends on calibration state
    def(LEAK,      "Pressure system leak test",      "%",    1000, 0, 0.05),
    def(BAT_METER, "Battery voltage meter",          "V",    100,  11.8, 16.0), // reading with the factory adjustment, bench supply
    def(VOLT_ADJ,  "Voltmeter adjustment",           "%",    100,  0, 0),    // the correction parameter set in the factory menu
    def(DIGI_POTI,      "Digital poti read-back",         "",     1,    0x55, 0x55),  // test value written and read back (sensor.cpp), -1: no answer
    def(AUDIO_OUT, "Audio output (operator)",        "",     0,    0, 0),    // DAC, amplifier and speaker: check tone heard
    def(DISPLAY,   "Display black/white (operator)", "",     0,    0, 0),
};

constexpr bool catalogInOrder()
{
    for (int i = 0; i < COUNT; i++) {
        if (catalog[i].id != i) return false;
    }
    return true;
}
static_assert(sizeof(catalog) / sizeof(catalog[0]) == COUNT, "ft::catalog: one entry per ft::Test");
static_assert(catalogInOrder(), "ft::catalog: entries must follow the ft::Test order");

} // namespace ft
