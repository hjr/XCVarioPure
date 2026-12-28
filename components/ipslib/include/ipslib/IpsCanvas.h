/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "Color.h"
#include "Compositor.h"
#include "Font.h"
#include "Geometry.h"
#include "Ili9341.h"

#include <cstdint>
#include <initializer_list>
#include <mutex>

enum Quadrant : uint8_t {
    UPPER_RIGHT = 0x01,
    UPPER_LEFT = 0x02,
    LOWER_LEFT = 0x04,
    LOWER_RIGHT = 0x08,
    ALL_QUADRANTS = 0x0f
};

enum class TextAlign : uint8_t { Bottom, Center }; // what of the font's height is at y

// Draws on the display: into a tile, an off-screen area that is sent as a whole by endTile(), or without one directly.
// Edges are anti-aliased in tiles, where the pixels below are known, and jagged when drawn directly.
//
// Several tasks may draw: a shape, a text and a whole tile are each drawn without interruption. Color, font and clip range
// are shared by all tasks.
//
// Sizes count pixels: a w x h shape covers x .. x + w - 1. Lines and polygons include their end points.
class IpsCanvas final : public TileCanvas
{
public:
    static constexpr int TILE_PIXELS = 4700;
    static constexpr int MAX_VERTICES = Polygon::MAX_POINTS;

    void begin(const Ili9341::Config &config);
    int16_t width() const { return _panel.width(); }
    int16_t height() const { return _panel.height(); }
    Ili9341 &panel() { return _panel; }

    // A tile starts filled with the background color. The clip range is limited to it until the end.
    bool beginTile(const BoundingBox &area) override;
    void endTile() override;
    bool inTile() const { return _in_tile; }

    // limit drawing to the area within the current clip range, until undone
    bool setClip(const BoundingBox &area);
    void undoClip();

    void setColor(Color c) { _color = c; }
    void setBackground(Color c) { _background = c; }

    void drawPixel(int16_t x, int16_t y, Color c);
    void drawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1);
    void drawFrame(int16_t x, int16_t y, int16_t w, int16_t h);
    void drawRoundFrame(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r);
    void drawCircle(int16_t x, int16_t y, int16_t r, uint8_t quadrants = ALL_QUADRANTS);
    void fillRect(int16_t x, int16_t y, int16_t w, int16_t h);
    void fillRoundRect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r);
    void fillDisc(int16_t x, int16_t y, int16_t r);
    // convex, in any direction
    void fillPolygon(const Point *pts, int n);
    void fillPolygon(const Polygon &p) { fillPolygon(p.pts, p.n); }
    void fillPolygon(std::initializer_list<Point> pts) { fillPolygon(pts.begin(), pts.size()); }

    // At sub-pixel positions, drawn in tiles only. Pixel centers are at integer positions.
    // inset moves edge i, from vertex i to the next one, inwards by inset[i]
    void fillPolygonAA(const float *xs, const float *ys, int n, const float *inset = nullptr);
    void fillPolygonAA(std::initializer_list<Point> pts, const float *inset = nullptr) { fillPolygonAA(pts.begin(), pts.size(), inset); }
    void fillDiscAA(float x, float y, float r);
    // the outline of the given width along the inside only, when stroke > 0
    void fillRoundRectAA(float x0, float y0, float x1, float y1, float r, float stroke = 0.f);
    void fillRingAA(float x, float y, float r_in, float r_out, uint8_t quadrants = ALL_QUADRANTS);

    // Text. Drawn directly it replaces its whole box with the background color.
    void setFont(const Font &f) { _font = &f; }
    const Font &font() const { return *_font; }
    void setTextAlign(TextAlign a) { _align = a; }
    int16_t textWidth(const char *utf8) const { return _font->width(utf8); }
    int16_t charWidth(char c) const { return _font->advance(uint8_t(c)); }
    // both return the advance
    int16_t drawText(int16_t x, int16_t y, const char *utf8);
    int16_t printText(int16_t x, int16_t y, const char *format, ...) __attribute__((format(printf, 4, 5)));

private:
    void fillPolygonAA(const Point *pts, int n, const float *inset);

    struct Clip {
        int16_t x0, y0, x1, y1; // x1 and y1 are outside
    };
    struct RoundRect;
    class Runs;

    static constexpr int CLIP_LEVELS = 6;

    uint16_t *at(int x, int y) { return _pixels + (y - _tile.origin.y) * _tile.size.x + (x - _tile.origin.x); }
    void fill(int x, int y, int w, int h, Color c);
    bool clipped(float x0, float y0, float x1, float y1, Clip &px) const;
    template <class Cover>
    void rowAA(int y, int x0, int x1, int full0, int full1, const Cover &cover);
    void fillRoundRectAA(const RoundRect &rr, float x0, float y0, float x1, float y1);
    void drawGlyph(int x, int baseline, const Glyph &g);

    using Lock = std::lock_guard<std::recursive_mutex>;

    std::recursive_mutex _mutex; // held from beginTile() to endTile()
    Ili9341 _panel;
    BoundingBox _tile;
    bool _in_tile = false;
    Clip _clip = {};
    Clip _clips[CLIP_LEVELS];
    int _clip_level = 0;
    Color _color;
    Color _background;
    const Font *_font = &Font::Sans17;
    TextAlign _align = TextAlign::Bottom;

    static uint16_t _pixels[TILE_PIXELS]; // the tile, or a run of one color, in wire order
};
