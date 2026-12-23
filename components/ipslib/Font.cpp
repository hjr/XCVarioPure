/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "ipslib/Font.h"

const Glyph *Font::find(uint32_t code) const
{
    for (int i = 0; i < nr_ranges; i++) {
        if (code >= ranges[i].first && code <= ranges[i].last) {
            return glyphs + ranges[i].glyph + (code - ranges[i].first);
        }
    }
    return nullptr;
}

int16_t Font::advance(uint32_t code) const
{
    if (const Glyph *g = find(code)) {
        return g->advance;
    }
    return code == '\n' || code == '\r' ? 0 : size;
}

int16_t Font::width(const char *utf8) const
{
    int16_t w = 0;
    while (*utf8) {
        w += advance(nextChar(utf8));
    }
    return w;
}

// a byte that is not part of a valid sequence stands for itself
uint32_t Font::nextChar(const char *&utf8)
{
    const uint8_t lead = uint8_t(*utf8++);
    const int follow = lead >= 0xf0 ? 3 : lead >= 0xe0 ? 2 : lead >= 0xc0 ? 1 : 0;
    uint32_t code = follow ? lead & (0x3f >> follow) : lead;
    for (int i = 0; i < follow; i++) {
        const uint8_t c = uint8_t(utf8[i]);
        if ((c & 0xc0) != 0x80) {
            return lead;
        }
        code = code << 6 | (c & 0x3f);
    }
    utf8 += follow;
    return code;
}
