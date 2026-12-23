/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "ipslib/IpsCanvas.h"

#include <esp_log.h>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

constexpr const char *TAG = "IpsCanvas";

// inline, the libm versions are calls on this CPU
inline float min_f(float a, float b) { return a < b ? a : b; }
inline float max_f(float a, float b) { return a > b ? a : b; }
inline float clamp01(float v) { return v < 0.f ? 0.f : (v > 1.f ? 1.f : v); }
inline int floor_i(float v) { const int i = int(v); return i - (v < i); }
inline int ceil_i(float v) { const int i = int(v); return i + (v > i); }

// the half width of a disc of pixels dy rows from its center
inline int discHalf(int r, int dy) { return int(std::sqrt((r + .5f) * (r + .5f) - float(dy * dy))); }

inline void fillPixels(uint16_t *p, uint16_t wire, int n)
{
    std::fill_n(p, n, wire);
}

// fg over the pixel with alpha 0..32: red and blue spread apart from green in one 32 bit word, blended at once
inline void blend(uint16_t &pixel, Color fg, uint32_t alpha)
{
    if (alpha >= 32) {
        pixel = fg.wire();
    }
    else if (alpha) {
        const uint32_t bg = Color::swapped(pixel);
        const uint32_t b = (bg | bg << 16) & 0x07e0f81f;
        const uint32_t f = (fg.rgb565 | uint32_t(fg.rgb565) << 16) & 0x07e0f81f;
        const uint32_t m = ((((f - b) * alpha) >> 5) + b) & 0x07e0f81f;
        pixel = Color::swapped(uint16_t(m >> 16 | m));
    }
}

inline void blendCovered(uint16_t &pixel, Color fg, float cover)
{
    blend(pixel, fg, cover >= 1.f ? 32 : (cover > 0.f ? uint32_t(cover * 32.f + 0.5f) : 0));
}

}

uint16_t IpsCanvas::_pixels[TILE_PIXELS];

// rows of a shape: equal ones are filled at once, each fill is a transfer when drawn directly
class IpsCanvas::Runs
{
public:
    explicit Runs(IpsCanvas &canvas) : _canvas(canvas) {}
    ~Runs() { flush(); }
    void add(int y, int x0, int x1)
    {
        if (_rows && y == _y + _rows && x0 == _x0 && x1 == _x1) {
            _rows++;
            return;
        }
        flush();
        _y = y;
        _x0 = x0;
        _x1 = x1;
        _rows = 1;
    }

private:
    void flush()
    {
        if (_rows) {
            _canvas.fill(_x0, _y, _x1 - _x0 + 1, _rows, _canvas._color);
        }
    }
    IpsCanvas &_canvas;
    int _y = 0, _x0 = 0, _x1 = 0, _rows = 0;
};

void IpsCanvas::begin(const Ili9341::Config &config)
{
    _panel.begin(config);
    _clip = {0, 0, width(), height()};
    _clip_level = 0;
}

////////////////////////////
// tiles and clipping

bool IpsCanvas::beginTile(const BoundingBox &area)
{
    Lock lock(_mutex);
    if (_in_tile) {
        ESP_LOGE(TAG, "beginTile() already in a tile");
        return false;
    }
    if (area.isEmpty() || area.area() > TILE_PIXELS) {
        ESP_LOGE(TAG, "beginTile() area w:%d h:%d does not fit", area.size.x, area.size.y);
        return false;
    }
    if (!setClip(area)) {
        return false;
    }
    _mutex.lock(); // until endTile()
    _tile = area;
    _in_tile = true;
    fillPixels(_pixels, _background.wire(), area.area());
    return true;
}

void IpsCanvas::endTile()
{
    Lock lock(_mutex);
    if (!_in_tile) {
        return;
    }
    const int w = _clip.x1 - _clip.x0, h = _clip.y1 - _clip.y0;
    if (w > 0 && h > 0) {
        if (w != _tile.size.x || _clip.y0 != _tile.origin.y) {
            for (int row = 0; row < h; row++) {
                memmove(_pixels + row * w, at(_clip.x0, _clip.y0 + row), w * sizeof(_pixels[0]));
            }
        }
        _panel.write(_clip.x0, _clip.y0, w, h, _pixels);
    }
    _in_tile = false;
    undoClip();
    _mutex.unlock();
}

bool IpsCanvas::setClip(const BoundingBox &a)
{
    Lock lock(_mutex);
    if (_clip_level >= CLIP_LEVELS) {
        ESP_LOGE(TAG, "clip stack overflow");
        return false;
    }
    _clips[_clip_level++] = _clip;
    _clip.x0 = std::max(_clip.x0, a.origin.x);
    _clip.y0 = std::max(_clip.y0, a.origin.y);
    _clip.x1 = std::max(_clip.x0, std::min(_clip.x1, a.right()));
    _clip.y1 = std::max(_clip.y0, std::min(_clip.y1, a.bottom()));
    return true;
}

void IpsCanvas::undoClip()
{
    Lock lock(_mutex);
    if (_clip_level > 0) {
        _clip = _clips[--_clip_level];
    }
}

////////////////////////////
// shapes on whole pixels

void IpsCanvas::fill(int x, int y, int w, int h, Color c)
{
    const int x1 = std::min<int>(x + w, _clip.x1), y1 = std::min<int>(y + h, _clip.y1);
    x = std::max<int>(x, _clip.x0);
    y = std::max<int>(y, _clip.y0);
    w = x1 - x;
    h = y1 - y;
    if (w <= 0 || h <= 0) {
        return;
    }
    if (_in_tile) {
        for (; y < y1; y++) {
            fillPixels(at(x, y), c.wire(), w);
        }
        return;
    }
    // in parts, the bus is free for the pressure sensor in between
    const int rows = std::min(h, TILE_PIXELS / w);
    fillPixels(_pixels, c.wire(), w * rows);
    for (; y < y1; y += rows) {
        _panel.write(x, y, w, std::min(rows, y1 - y), _pixels);
    }
}

void IpsCanvas::fillRect(int16_t x, int16_t y, int16_t w, int16_t h)
{
    Lock lock(_mutex);
    fill(x, y, w, h, _color);
}

void IpsCanvas::drawPixel(int16_t x, int16_t y, Color c)
{
    Lock lock(_mutex);
    fill(x, y, 1, 1, c);
}

// Bresenham, in runs of pixels along the longer axis
void IpsCanvas::drawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1)
{
    Lock lock(_mutex);
    const bool steep = std::abs(y1 - y0) > std::abs(x1 - x0);
    int a = steep ? y0 : x0, b = steep ? x0 : y0;
    const int end = steep ? y1 : x1;
    const int len = std::abs(end - a), minor = std::abs((steep ? x1 : y1) - b);
    const int step_a = end >= a ? 1 : -1, step_b = (steep ? x1 : y1) >= b ? 1 : -1;
    int err = len / 2;
    int start = a;
    for (int i = 0; i <= len; i++, a += step_a) {
        err -= minor;
        if (err >= 0 && i < len) {
            continue;
        }
        const int first = std::min(start, a), n = std::abs(a - start) + 1;
        if (steep) {
            fill(b, first, 1, n, _color);
        }
        else {
            fill(first, b, n, 1, _color);
        }
        start = a + step_a;
        b += step_b;
        err += len;
    }
}

void IpsCanvas::drawFrame(int16_t x, int16_t y, int16_t w, int16_t h)
{
    Lock lock(_mutex);
    fillRect(x, y, w, 1);
    fillRect(x, y + h - 1, w, 1);
    fillRect(x, y + 1, 1, h - 2);
    fillRect(x + w - 1, y + 1, 1, h - 2);
}

void IpsCanvas::drawRoundFrame(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r)
{
    Lock lock(_mutex);
    if (_in_tile) {
        fillRoundRectAA(x - .5f, y - .5f, x + w - .5f, y + h - .5f, r + .5f, 1.f);
        return;
    }
    const int16_t right = x + w - 1, bottom = y + h - 1;
    drawCircle(x + r, y + r, r, UPPER_LEFT);
    drawCircle(right - r, y + r, r, UPPER_RIGHT);
    drawCircle(x + r, bottom - r, r, LOWER_LEFT);
    drawCircle(right - r, bottom - r, r, LOWER_RIGHT);
    fillRect(x + r, y, w - 2 * r, 1);
    fillRect(x + r, bottom, w - 2 * r, 1);
    fillRect(x, y + r, 1, h - 2 * r);
    fillRect(right, y + r, 1, h - 2 * r);
}

// the midpoint algorithm, in runs of equal rows and columns
void IpsCanvas::drawCircle(int16_t cx, int16_t cy, int16_t r, uint8_t quadrants)
{
    Lock lock(_mutex);
    int f = 1 - r;
    int x = 0, y = r, start = 0;
    while (true) {
        const bool last = x >= y;
        const bool step = f >= 0;
        if (step || last) {
            const int n = x - start + 1;
            for (int q = 0; q < 4; q++) {
                static constexpr struct { uint8_t bit; bool left, up; } Q[4] =
                    {{UPPER_RIGHT, false, true}, {UPPER_LEFT, true, true}, {LOWER_LEFT, true, false}, {LOWER_RIGHT, false, false}};
                if (quadrants & Q[q].bit) {
                    fill(Q[q].left ? cx - x : cx + start, Q[q].up ? cy - y : cy + y, n, 1, _color);
                    fill(Q[q].left ? cx - y : cx + y, Q[q].up ? cy - x : cy + start, 1, n, _color);
                }
            }
            start = x + 1;
        }
        if (last) {
            return;
        }
        if (step) {
            y--;
            f -= 2 * y;
        }
        x++;
        f += 2 * x + 1;
    }
}

void IpsCanvas::fillDisc(int16_t x, int16_t y, int16_t r)
{
    Lock lock(_mutex);
    if (_in_tile) {
        fillDiscAA(x, y, r + .5f);
        return;
    }
    Runs runs(*this);
    for (int dy = -r; dy <= r; dy++) {
        const int half = discHalf(r, dy);
        runs.add(y + dy, x - half, x + half);
    }
}

void IpsCanvas::fillRoundRect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r)
{
    Lock lock(_mutex);
    if (_in_tile) {
        fillRoundRectAA(x - .5f, y - .5f, x + w - .5f, y + h - .5f, r + .5f);
        return;
    }
    Runs runs(*this);
    for (int row = 0; row < h; row++) {
        const int dy = std::max(r - row, row - (h - 1 - r));
        const int cut = dy > 0 ? r - discHalf(r, dy) : 0;
        runs.add(y + row, x + cut, x + w - 1 - cut);
    }
}

void IpsCanvas::fillPolygon(const Point *p, int n)
{
    Lock lock(_mutex);
    if (n < 3 || n > MAX_VERTICES) {
        return;
    }
    if (_in_tile) {
        // the edge pixels are inside, so the edges lie half a pixel further out
        float inset[MAX_VERTICES];
        std::fill_n(inset, n, -.5f);
        fillPolygonAA(p, n, inset);
        return;
    }
    int top = p[0].y, bottom = p[0].y;
    for (int i = 1; i < n; i++) {
        top = std::min<int>(top, p[i].y);
        bottom = std::max<int>(bottom, p[i].y);
    }
    top = std::max<int>(top, _clip.y0);
    bottom = std::min<int>(bottom, _clip.y1 - 1);
    Runs runs(*this);
    for (int y = top; y <= bottom; y++) {
        // a convex shape covers one run per row, between the outermost edges
        float lo = 1e6f, hi = -1e6f;
        for (int i = 0; i < n; i++) {
            const Point &a = p[i], &b = p[(i + 1) % n];
            if (y < std::min(a.y, b.y) || y > std::max(a.y, b.y)) {
                continue;
            }
            if (a.y == b.y) {
                lo = min_f(lo, std::min(a.x, b.x));
                hi = max_f(hi, std::max(a.x, b.x));
            }
            else {
                const float x = a.x + float(b.x - a.x) * (y - a.y) / (b.y - a.y);
                lo = min_f(lo, x);
                hi = max_f(hi, x);
            }
        }
        runs.add(y, floor_i(lo + .5f), floor_i(hi + .5f));
    }
}

////////////////////////////
// anti-aliased shapes

// the pixels from min to max within the clip range, x1 and y1 are the last ones; false if there are none
bool IpsCanvas::clipped(float x0, float y0, float x1, float y1, Clip &px) const
{
    px.x0 = std::max<int>(floor_i(x0), _clip.x0);
    px.y0 = std::max<int>(floor_i(y0), _clip.y0);
    px.x1 = std::min<int>(ceil_i(x1), _clip.x1 - 1);
    px.y1 = std::min<int>(ceil_i(y1), _clip.y1 - 1);
    return _in_tile && px.x0 <= px.x1 && px.y0 <= px.y1;
}

// one row from x0 to x1: the run full0..full1 solid, the pixels around it blended by their coverage
template <class Cover>
void IpsCanvas::rowAA(int y, int x0, int x1, int full0, int full1, const Cover &cover)
{
    full0 = std::max(full0, x0);
    full1 = std::min(full1, x1);
    if (full0 > full1) {
        full0 = x1 + 1;
        full1 = x1;
    }
    uint16_t *row = at(0, y);
    for (int x = x0; x < full0; x++) {
        blendCovered(row[x], _color, cover(x));
    }
    if (full0 <= full1) {
        fillPixels(row + full0, _color.wire(), full1 - full0 + 1);
    }
    for (int x = full1 + 1; x <= x1; x++) {
        blendCovered(row[x], _color, cover(x));
    }
}

void IpsCanvas::fillPolygonAA(const Point *pts, int n, const float *inset)
{
    float xs[MAX_VERTICES], ys[MAX_VERTICES];
    if (n > MAX_VERTICES) {
        return;
    }
    for (int i = 0; i < n; i++) {
        xs[i] = pts[i].x;
        ys[i] = pts[i].y;
    }
    fillPolygonAA(xs, ys, n, inset);
}

void IpsCanvas::fillPolygonAA(const float *xs, const float *ys, int n, const float *inset)
{
    Lock lock(_mutex);
    if (!_in_tile || n < 3 || n > MAX_VERTICES) {
        return;
    }
    float area = 0;
    float minx = xs[0], maxx = xs[0], miny = ys[0], maxy = ys[0];
    for (int i = 0; i < n; i++) {
        const int j = i + 1 < n ? i + 1 : 0;
        area += xs[i] * ys[j] - xs[j] * ys[i];
        minx = min_f(minx, xs[i]); maxx = max_f(maxx, xs[i]);
        miny = min_f(miny, ys[i]); maxy = max_f(maxy, ys[i]);
    }
    Clip px;
    if (!clipped(minx - 1, miny - 1, maxx + 1, maxy + 1, px)) {
        return;
    }

    // signed distance a * x + b * y + c to each edge, positive inside, shifted so that 0.5 is a pixel center on the edge
    struct Edge {
        float a, b, c, inv_a;
        float row; // b * y + c
    } edges[MAX_VERTICES];
    int nr_edges = 0;
    const float side = area >= 0 ? 1.f : -1.f;
    for (int i = 0; i < n; i++) {
        const int j = i + 1 < n ? i + 1 : 0;
        const float dx = xs[j] - xs[i], dy = ys[j] - ys[i];
        const float len = std::sqrt(dx * dx + dy * dy);
        if (len < 1e-3f) {
            continue;
        }
        Edge &e = edges[nr_edges++];
        e.a = -dy * side / len;
        e.b = dx * side / len;
        e.c = 0.5f - e.a * xs[i] - e.b * ys[i] - (inset ? inset[i] : 0.f);
        e.inv_a = (e.a > 1e-6f || e.a < -1e-6f) ? 1.f / e.a : 0.f;
    }

    for (int y = px.y0; y <= px.y1; y++) {
        // per row each edge bounds x where it covers a pixel at all (d > 0) and fully (d >= 1)
        float lo = px.x0, hi = px.x1, full_lo = px.x0, full_hi = px.x1;
        bool empty = false;
        for (int i = 0; i < nr_edges; i++) {
            Edge &e = edges[i];
            e.row = e.b * y + e.c;
            if (e.inv_a == 0.f) {
                if (e.row <= 0.f) {
                    empty = true;
                }
                else if (e.row < 1.f) {
                    full_lo = px.x1 + 1;
                }
                continue;
            }
            const float at0 = -e.row * e.inv_a, at1 = (1.f - e.row) * e.inv_a;
            if (e.a > 0) {
                lo = max_f(lo, at0);
                full_lo = max_f(full_lo, at1);
            }
            else {
                hi = min_f(hi, at0);
                full_hi = min_f(full_hi, at1);
            }
        }
        if (empty || lo > hi) {
            continue;
        }
        rowAA(y, floor_i(lo), ceil_i(hi), ceil_i(full_lo), floor_i(full_hi), [&](int x) {
            float cover = 1.f;
            for (int i = 0; i < nr_edges; i++) {
                cover = min_f(cover, edges[i].a * x + edges[i].row);
            }
            return cover;
        });
    }
}

void IpsCanvas::fillDiscAA(float cx, float cy, float r)
{
    Lock lock(_mutex);
    const float outer = r + 0.5f, inner = r - 0.5f;
    Clip px;
    if (r <= 0.f || !clipped(cx - outer, cy - outer, cx + outer, cy + outer, px)) {
        return;
    }
    // per row the full run lies within r - 0.5 of the center, the rim pixels up to r + 0.5 are blended
    for (int y = px.y0; y <= px.y1; y++) {
        const float dy = y - cy, dy2 = dy * dy;
        if (dy2 >= outer * outer) {
            continue;
        }
        const float half_out = std::sqrt(outer * outer - dy2);
        const int x0 = std::max<int>(px.x0, floor_i(cx - half_out)), x1 = std::min<int>(px.x1, ceil_i(cx + half_out));
        int full0 = x1 + 1, full1 = x1;
        if (inner > 0.f && dy2 < inner * inner) {
            const float half_in = std::sqrt(inner * inner - dy2);
            full0 = ceil_i(cx - half_in);
            full1 = floor_i(cx + half_in);
        }
        rowAA(y, x0, x1, full0, full1, [&](int x) {
            const float dx = x - cx;
            return outer - std::sqrt(dx * dx + dy2);
        });
    }
}

struct IpsCanvas::RoundRect
{
    float cx, cy, hx, hy; // the center, and from there the centers of the corners
    float r, stroke;
    uint8_t quadrants;

    // from the signed distance to the rounded outline, negative inside; the square root only where it decides
    float cover(int x, int y) const
    {
        const float dx = x - cx, dy = y - cy;
        const uint8_t quadrant = dy < 0 ? (dx < 0 ? UPPER_LEFT : UPPER_RIGHT) : (dx < 0 ? LOWER_LEFT : LOWER_RIGHT);
        if (!(quadrants & quadrant)) {
            return 0.f;
        }
        const float qx = (dx < 0 ? -dx : dx) - hx, qy = (dy < 0 ? -dy : dy) - hy;
        float d;
        if (qx > 0.f && qy > 0.f) {
            const float q2 = qx * qx + qy * qy;
            const float outside = r + 0.5f;
            if (q2 >= outside * outside) {
                return 0.f;
            }
            const float hole = r - stroke - 0.5f;
            if (stroke > 0.f && hole > 0.f && q2 <= hole * hole) {
                return 0.f;
            }
            d = std::sqrt(q2) - r;
        }
        else {
            d = max_f(qx, qy) - r;
        }
        const float c = clamp01(0.5f - d);
        return stroke > 0.f ? c - clamp01(0.5f - d - stroke) : c;
    }
};

void IpsCanvas::fillRoundRectAA(const RoundRect &rr, float x0, float y0, float x1, float y1)
{
    Clip px;
    if (!clipped(x0, y0, x1, y1, px)) {
        return;
    }
    const bool solid = rr.stroke <= 0.f && rr.quadrants == ALL_QUADRANTS;
    const float inner = rr.r - 0.5f;
    for (int y = px.y0; y <= px.y1; y++) {
        // a filled shape is solid where the distance stays below -0.5
        int full0 = px.x1 + 1, full1 = px.x1;
        if (solid) {
            const float dy = y - rr.cy;
            const float qy = (dy < 0 ? -dy : dy) - rr.hy;
            float half = -1.f;
            if (qy <= 0.f) {
                half = rr.hx + inner;
            }
            else if (qy < inner) {
                half = rr.hx + std::sqrt(inner * inner - qy * qy);
            }
            if (half >= 0.f) {
                full0 = ceil_i(rr.cx - half);
                full1 = floor_i(rr.cx + half);
            }
        }
        rowAA(y, px.x0, px.x1, full0, full1, [&](int x) { return rr.cover(x, y); });
    }
}

void IpsCanvas::fillRoundRectAA(float x0, float y0, float x1, float y1, float r, float stroke)
{
    Lock lock(_mutex);
    fillRoundRectAA({(x0 + x1) * 0.5f, (y0 + y1) * 0.5f, (x1 - x0) * 0.5f - r, (y1 - y0) * 0.5f - r, r, stroke, ALL_QUADRANTS},
        x0, y0, x1, y1);
}

void IpsCanvas::fillRingAA(float x, float y, float r_in, float r_out, uint8_t quadrants)
{
    Lock lock(_mutex);
    fillRoundRectAA({x, y, 0.f, 0.f, r_out, r_out - r_in, quadrants}, x - r_out - 1, y - r_out - 1, x + r_out + 1, y + r_out + 1);
}

////////////////////////////
// text

void IpsCanvas::drawGlyph(int x, int baseline, const Glyph &g)
{
    static constexpr uint8_t ALPHA[4] = {0, 11, 21, 32};
    x += g.left;
    const int y = baseline - g.top;
    const int col0 = std::max(0, _clip.x0 - x), col1 = std::min<int>(g.width, _clip.x1 - x);
    const int row0 = std::max(0, _clip.y0 - y), row1 = std::min<int>(g.height, _clip.y1 - y);
    const uint8_t *data = _font->pixels + g.offset;
    for (int row = row0; row < row1; row++) {
        uint16_t *p = at(x, y + row);
        for (int col = col0, i = row * g.width + col0; col < col1; col++, i++) {
            blend(p[col], _color, ALPHA[data[i >> 2] >> (6 - 2 * (i & 3)) & 3]);
        }
    }
}

int16_t IpsCanvas::drawText(int16_t x, int16_t y, const char *utf8)
{
    Lock lock(_mutex);
    const int height = _font->height();
    const int top = _align == TextAlign::Center ? y - height / 2 : y - height;
    const int16_t start = x;
    while (*utf8) {
        // drawn directly, as many characters at once as fit into a tile
        const bool direct = !_in_tile;
        if (direct) {
            int w = 0;
            for (const char *p = utf8; *p; ) {
                const int a = _font->advance(Font::nextChar(p));
                if (w && (w + a) * height > TILE_PIXELS) {
                    break;
                }
                w += a;
            }
            if (w == 0) {
                return x - start; // line ends only
            }
            if (!beginTile(BoundingBox(x, top, w, height))) {
                return x - start;
            }
        }
        const int end = direct ? _tile.right() : INT16_MAX;
        while (*utf8 && x < end) {
            const uint32_t c = Font::nextChar(utf8);
            const int a = _font->advance(c);
            if (const Glyph *g = _font->find(c)) {
                drawGlyph(x, top + _font->ascent, *g);
            }
            else if (a) {
                drawFrame(x + 1, top + 1, a - 2, height - 2);
            }
            x += a;
        }
        if (direct) {
            endTile();
        }
        else {
            break;
        }
    }
    return x - start;
}

int16_t IpsCanvas::printText(int16_t x, int16_t y, const char *format, ...)
{
    char buf[128];
    va_list arg;
    va_start(arg, format);
    vsnprintf(buf, sizeof(buf), format, arg);
    va_end(arg);
    return drawText(x, y, buf);
}
