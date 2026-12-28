/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "S2FBar.h"

#include "setup/SetupNG.h"
#include "setup/CruiseMode.h"
#include "S2F.h"
#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "math/Floats.h"
#include "logdefnone.h"

#include <cmath>
#include <algorithm>


static constexpr const int16_t SYMBOL_SIZE = 10;


S2FBar::S2FBar(int16_t cx, int16_t cy, int16_t width, int16_t gap) :
    ScreenElement(cx, cy),
    _width_half(width/2),
    _gap_half(gap/2),
    _step(stepFromWidth(width))
{
    updateBounds();
}

void S2FBar::updateBounds()
{
    const int16_t half_height = std::max<int16_t>(_gap_half + 4 * _step + 4, SYMBOL_SIZE + 6);
    setBounds(BoundingBox(_ref.x - _width_half - 2, _ref.y - half_height, 2 * _width_half + 5, 2 * half_height + 1));
}


void S2FBar::drawArrow(int16_t x, int16_t y, int16_t level) const
{
    constexpr int16_t gap = 2;
    int16_t height = _step;

    if (level == 0)
        return;

    int16_t init = 1;
    if (std::abs(level) == 4)
    {
        init = 2;
        Lcd.setColor(COLOR_WHITE);
    }
    else {
        Lcd.setColor(COLOR_S2F_ARROW);
    }

    int16_t l = level - init;
    if (level < 0) {
        height = -height;
        l = level + init;
    }
    Lcd.fillPolygon({Point(x, y + l * (_step + gap)), Point(x, y + l * (_step + gap) + height), Point(x - _width_half, y + l * gap)});
    Lcd.fillPolygon({Point(x, y + l * (_step + gap)), Point(x + _width_half, y + l * gap), Point(x, y + l * (_step + gap) + height)});
}

void S2FBar::drawBlock(int16_t level) const
{
    if ( level == 0 ) {
        Lcd.setColor(COLOR_DGREEN);
    }
    else {
        Lcd.setColor(COLOR_S2F_ARROW);
    }
    Lcd.fillRoundRect(_ref.x - _width_half + 3, _ref.y - _gap_half + 1, 2 * _width_half - 6, 2 * _gap_half - 2, 2);
}

void S2FBar::drawCircle(int16_t score) const
{
    // draw circle
    Lcd.setColor(COLOR_S2F_ARROW);
    Lcd.fillRingAA(_ref.x, _ref.y + 4, SYMBOL_SIZE - 1.5f, SYMBOL_SIZE + .5f, UPPER_RIGHT | LOWER_RIGHT | LOWER_LEFT);
    int tipx = _ref.x - SYMBOL_SIZE;
    constexpr const int16_t S2FTS = SYMBOL_SIZE/2;
    Lcd.fillPolygon({Point(tipx - S2FTS +2, _ref.y + 4 + S2FTS +1), Point(tipx + S2FTS+2, _ref.y + 4 + S2FTS -2), Point(tipx, _ref.y + 4)});

    if ( score < 25 ) {
        return;
    }

    // draw score
    Lcd.setFont(Font::Sans20);
    Lcd.setColor(COLOR_WHITE);

    Lcd.printText(_ref.x - 12, _ref.y + 6, "%d", score);
}

// speed to fly delta given in m/s, s2fd > 0 means speed up
// bars dice up 10 km/h steps
void S2FBar::draw(mps_t s2fd, bool cruise)
{
    ESP_LOGI(FNAME,"S2FBar::draw cruise: %d", cruise);
    Hash current = _prev_hash;
    if ( cruise ) {
        // dice up into 10 kmh steps, map to -4..+4, 0 means no speed up/down
        // draw max. three bars, then change color of the last one
        current._s2f_level = std::clamp(fast_iroundf(s2fd / LEVEL_DELTA), -4, 4);
        current._cruise_mode = 1;
    }
    else {
        current._score = std::clamp(fast_iroundf(thermal_score.get() * 100), 0, 99);
        current._cruise_mode = 0;
    }

    if ( current._raw == _prev_hash._raw ) {
        return;
    }
    _prev_hash._raw = current._raw;
    invalidate();
}

void S2FBar::paint(const BoundingBox &area) const
{
    const Hash &current = _prev_hash;
    if ( current._cruise_mode ) {
        int16_t inc = (current._s2f_level > 0) ? 1 : -1;
        for (int16_t i = 0; i != current._s2f_level + inc; i += inc) {
            if (i != 0 || ((std::abs(i) == 3) && std::abs(current._s2f_level) != 3))
            {
                drawArrow(_ref.x, _ref.y + (i > 0 ? 1 : -1) * _gap_half, i);
            }
        }

        // Fill the gap with a block, color it if the speed is close to the target
        drawBlock(current._s2f_level);
    }
    else {
        drawCircle(current._score);
    }
}

// at once after a forced redraw, e.g. a changed cruise mode
void S2FBar::update(uint32_t tick)
{
    if ( !(tick % 11) || _dirty ) {
        _dirty = false;
        draw(Speed2Fly.getDelta(), CRMOD.getCMode());
    }
}
