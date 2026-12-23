/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include <cstdint>

struct Glyph
{
    uint16_t offset;       // of its pixels in Font::pixels
    uint8_t width, height; // the inked box
    int8_t left, top;      // the box from the pen position to the right, and from the baseline up
    uint8_t advance;
};

// consecutive characters
struct GlyphRange
{
    uint16_t first, last;
    uint16_t glyph; // index of the first one in Font::glyphs
};

// A font with 2 bit anti-aliased glyphs, made by fonts/aa_font.py.
// Pixels are the coverage 0..3, high bits first, without padding between the rows.
struct Font
{
    uint8_t size;
    int8_t ascent, descent; // from the baseline up, descent is negative
    uint8_t nr_ranges;
    const GlyphRange *ranges;
    const Glyph *glyphs;
    const uint8_t *pixels;

    constexpr int16_t height() const { return ascent - descent; }
    const Glyph *find(uint32_t code) const; // nullptr for a missing glyph
    int16_t advance(uint32_t code) const;
    int16_t width(const char *utf8) const;
    static uint32_t nextChar(const char *&utf8);

    // only the characters the firmware shows
    static const Font Sans17; // ASCII
    static const Font Sans18; // ASCII
    static const Font Sans20; // ASCII ° ²
    static const Font Sans28; // ASCII °
    static const Font Sans32; // ASCII °
    static const Font Sans48; // digits, space, '-', '.' and 'o'
};
