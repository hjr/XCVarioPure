/*
 * Factory test catalog. Lives in flash only, not in NVS.
 *
 *  scale  raw steps per unit, e.g. unit "V" with scale 100 -> ft::check()/ft::set() take 1/100 V.
 *         0 = pure pass/fail test, the value is an optional error code.
 *  lo/hi  limits in the unit, converted to raw values at compile time.
 *         lo == hi: no limit window, the value is informational and the
 *         verdict comes from the caller (ft::set()).
 *  Raw values are stored as int16 (-32768 ... 32767).
 *
 *  Adding a test: append an id to Test and an entry to catalog, in the same order
 *  (checked at compile time). This changes the blob layout; an old blob is then
 *  rejected (test count check) and the log starts empty.
 *
 *  The report lists the tests in this order.
 */
#pragma once

#include <cstdint>

namespace ft {

enum Test : uint8_t {
    // Automatic, recorded at every boot in factory mode
    SERIAL,
    CAN,
    IMU_ACC,
    IMU_GYRO,
    AS_SENSOR,
    BARO,
    TE,
    P_TEMP_D,
    P_DELTA,
    BAT_METER,
    AUDIO,
    // Factory menu, operator driven
    DISPLAY,
    VOLT_ADJ,
    ACC_CALIB,
    LEAK,
    COUNT
};

struct Def {
    Test id;
    const char *name;
    const char *unit;
    int32_t scale;
    int32_t lo, hi; // raw
};

constexpr int32_t toRaw(double x, int32_t scale)
{
    return static_cast<int32_t>(x * scale + (x < 0 ? -0.5 : 0.5));
}

constexpr Def def(Test id, const char *name, const char *unit, int32_t scale, double lo, double hi)
{
    return Def{id, name, unit, scale, toRaw(lo, scale), toRaw(hi, scale)};
}

inline constexpr Def catalog[] = {
    def(SERIAL,    "Serial interfaces S1/S2",        "",     0,    0, 0),
    def(CAN,       "CAN interface",                  "",     0,    0, 0),
    def(IMU_ACC,   "IMU accelerometer self-test",    "%",    1,    0, 0),    // worst axis, response vs. factory reference
    def(IMU_GYRO,  "IMU gyro self-test",             "%",    1,    0, 0),
    def(AS_SENSOR, "Airspeed sensor",                "",     0,    0, 0),
    def(BARO,      "Static pressure sensor",         "",     0,    0, 0),
    def(TE,        "TE pressure sensor",             "",     0,    0, 0),
    def(P_TEMP_D,  "Static/TE temperature delta",    "°C",   10,   0, 4),    // same limit as the boot check in sensor.cpp
    def(P_DELTA,   "Static/TE pressure delta",       "hPa",  100,  0, 0),    // limit depends on calibration state
    def(BAT_METER, "Battery voltage meter",          "V",    100,  0, 0),
    def(AUDIO,     "Audio amplifier & poti",         "",     0,    0, 0),
    def(DISPLAY,   "Display black/white (operator)", "",     0,    0, 0),
    def(VOLT_ADJ,  "Voltmeter adjustment",           "%",    100,  0, 0),
    def(ACC_CALIB, "Accelerometer calibration",      "",     0,    0, 0),
    def(LEAK,      "Pressure system leak test",      "%",    1000, 0, 0.05),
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
