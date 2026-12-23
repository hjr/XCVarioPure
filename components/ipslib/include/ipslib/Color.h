/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include <algorithm>
#include <cstdint>

// An RGB565 color, the only pixel format of the display.
struct Color
{
    uint16_t rgb565 = 0;

    constexpr Color() = default;
    constexpr Color(uint8_t r, uint8_t g, uint8_t b) : rgb565(uint16_t((r & 0xf8) << 8 | (g & 0xfc) << 3 | b >> 3)) {}

    // 8 bit channels, the lowest bits repeat the highest ones, so black and white stay exact
    constexpr uint8_t r() const { return uint8_t(rgb565 >> 8 & 0xf8) | uint8_t(rgb565 >> 13); }
    constexpr uint8_t g() const { return uint8_t(rgb565 >> 3 & 0xfc) | uint8_t(rgb565 >> 9 & 0x03); }
    constexpr uint8_t b() const { return uint8_t(rgb565 << 3) | uint8_t(rgb565 >> 2 & 0x07); }

    // the byte order in the pixel buffer and on the bus, high byte first
    constexpr uint16_t wire() const { return swapped(rgb565); }
    static constexpr uint16_t swapped(uint16_t v) { return uint16_t(v << 8 | v >> 8); }

    // from the display's inverted black at 0 to this color at 1
    constexpr Color faded(float fade) const { return Color(fadeChannel(r(), fade), fadeChannel(g(), fade), fadeChannel(b(), fade)); }

    // from a at 0 to b at 1
    static constexpr Color mixed(Color a, Color b, float t)
    {
        return Color(mixChannel(a.r(), b.r(), t), mixChannel(a.g(), b.g(), t), mixChannel(a.b(), b.b(), t));
    }

    constexpr bool operator==(Color c) const { return rgb565 == c.rgb565; }
    constexpr bool operator!=(Color c) const { return rgb565 != c.rgb565; }

private:
    static constexpr uint8_t mixChannel(int a, int b, float t) { return uint8_t(a + (b - a) * t); }
    static constexpr uint8_t fadeChannel(int target, float fade) { return uint8_t(255 - std::clamp(int((256 - target) * fade), 0, 255)); }
};
