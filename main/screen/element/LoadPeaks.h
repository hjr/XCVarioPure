#pragma once

#include "ScreenElement.h"

#include <cstdint>

// the headings and the peak values of the g-load screen
class LoadPeaks : public ScreenElement
{
public:
    LoadPeaks(int16_t right, int16_t g_y, int16_t ias_y);
    void set(float gmax, float gmin, float ias_max);
    void update(uint32_t tick) override;
    void paint(const BoundingBox &area) const override;

private:
    static BoundingBox titleBox() { return BoundingBox(0, 0, 100, 26); }
    BoundingBox lineBox(int16_t y) const { return BoundingBox(_ref.x - 160, y - 18, 161, 22); }
    void printRight(const char *text, int16_t y) const;

    const int16_t _g_y;
    const int16_t _ias_y;
    float _gmax = 100.f;
    float _gmin = -100.f;
    float _ias_max = -1.f;
};
