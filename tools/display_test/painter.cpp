#include "Painter.h"

#include <eglib.h>
#include <eglib/display.h>
#include <eglib/hal.h>
#include "aa2.h"

#include <algorithm>

namespace painter {

uint16_t screen[H][W];

namespace {

eglib_t lib;

void put(int x, int y, const uint8_t *p)
{
    if (x >= 0 && x < W && y >= 0 && y < H) {
        screen[y][x] = p[0] << 8 | p[1];
    }
}
void noInit(eglib_t *) {}
void dimension(eglib_t *, coordinate_t *w, coordinate_t *h) { *w = W; *h = H; }
void drawPixel(eglib_t *, coordinate_t x, coordinate_t y, color_t c)
{
    uint8_t p[2];
    eglib_PackPixel(p, c);
    put(x, y, p);
}
void drawLine(eglib_t *e, coordinate_t x, coordinate_t y, enum display_line_direction_t dir, coordinate_t len, color_t (*)(eglib_t *))
{
    for (int i = 0; i < len; i++) {
        const bool right = dir == DISPLAY_LINE_DIRECTION_RIGHT;
        drawPixel(e, x + (right ? i : 0), y + (right ? 0 : i), e->drawing.color_index[0]);
    }
}
void sendBuffer(eglib_t *, void *buffer, coordinate_t x, coordinate_t y, coordinate_t w, coordinate_t h)
{
    const uint8_t *p = static_cast<uint8_t *>(buffer);
    for (int i = 0; i < w * h; i++) {
        put(x + i % w, y + i / w, p + 2 * i);
    }
}

}

void init()
{
    static hal_t hal = {};
    static display_t display = {};
    hal.init = noInit;
    display.init = noInit;
    display.get_dimension = dimension;
    display.draw_pixel_color = drawPixel;
    display.draw_line = drawLine;
    display.send_buffer = sendBuffer;
    eglib_Init(&lib, &hal, nullptr, &display, nullptr);
    eglib_setFilledMode(&lib, true);
}

bool beginTile(int x, int y, int w, int h)
{
    eglib_setClipRange(&lib, x, y, w, h);
    lib.do_buffer = true;
    lib.drawing.buffer_x = x;
    lib.drawing.buffer_y = y;
    lib.drawing.frame_width = w;
    eglib_FillPixels(lib.frame_buffer, lib.drawing.color_index[1], w * h);
    return true;
}
void endTile()
{
    const drawing_t &d = lib.drawing;
    sendBuffer(&lib, lib.frame_buffer, d.buffer_x, d.buffer_y, d.frame_width, d.clip_ymax - d.clip_ymin);
    lib.do_buffer = false;
    eglib_undoClipRange(&lib);
}
void clip(int x, int y, int w, int h) { eglib_setClipRange(&lib, x, y, w, h); }
void unclip() { eglib_undoClipRange(&lib); }

void color(uint8_t r, uint8_t g, uint8_t b) { eglib_SetIndexColor(&lib, 0, r, g, b); }
void background(uint8_t r, uint8_t g, uint8_t b) { eglib_SetIndexColor(&lib, 1, r, g, b); }

void box(int x, int y, int w, int h) { eglib_DrawBox(&lib, x, y, w, h); }
void frame(int x, int y, int w, int h) { eglib_DrawFrame(&lib, x, y, w - 1, h - 1); }
void roundBox(int x, int y, int w, int h, int r)
{
    if (lib.do_buffer) {
        roundRectAA(x - .5f, y - .5f, x + w - .5f, y + h - .5f, r + .5f, 0.f);
    }
    else {
        eglib_DrawRoundBox(&lib, x, y, w, h - 1, r);
    }
}
void roundFrame(int x, int y, int w, int h, int r)
{
    if (lib.do_buffer) {
        roundRectAA(x - .5f, y - .5f, x + w - .5f, y + h - .5f, r + .5f, 1.f);
    }
    else {
        eglib_DrawRoundFrame(&lib, x, y, w - 1, h - 1, r);
    }
}
void line(int x0, int y0, int x1, int y1) { eglib_DrawLine(&lib, x0, y0, x1, y1); }
void circle(int x, int y, int r, uint8_t quadrants) { eglib_DrawCircle(&lib, x, y, r, quadrants); }
void disc(int x, int y, int r)
{
    if (lib.do_buffer) {
        discAA(x, y, r + .5f);
    }
    else {
        eglib_DrawDisc(&lib, x, y, r, EGLIB_DRAW_ALL);
    }
}
void polygon(const Pt *p, int n)
{
    int i = 1;
    for (; i + 2 < n; i += 2) {
        eglib_DrawTetragon(&lib, p[0].x, p[0].y, p[i].x, p[i].y, p[i + 1].x, p[i + 1].y, p[i + 2].x, p[i + 2].y);
    }
    if (i + 1 < n) {
        if (lib.do_buffer) {
            const float xs[3] = {float(p[0].x), float(p[i].x), float(p[i + 1].x)};
            const float ys[3] = {float(p[0].y), float(p[i].y), float(p[i + 1].y)};
            const float edges[3] = {-.5f, -.5f, -.5f};
            polygonAA(xs, ys, 3, edges);
        }
        else {
            eglib_DrawFilledTriangle(&lib, p[0].x, p[0].y, p[i].x, p[i].y, p[i + 1].x, p[i + 1].y);
        }
    }
}

void polygonAA(const float *xs, const float *ys, int n, const float *inset) { eglib_FillConvexPolygonAA(&lib, xs, ys, n, inset); }
void discAA(float x, float y, float r) { eglib_FillDiscAA(&lib, x, y, r); }
void roundRectAA(float x0, float y0, float x1, float y1, float r, float stroke) { eglib_FillRoundRectAA(&lib, x0, y0, x1, y1, r, stroke); }
void ringAA(float x, float y, float r_in, float r_out, uint8_t quadrants) { eglib_FillRingAA(&lib, x, y, r_in, r_out, quadrants); }

void font(int size)
{
    switch (size) {
    case 17: eglib_SetFont(&lib, &font_Liberation_SansBold_17px_AA2); break;
    case 18: eglib_SetFont(&lib, &font_FreeFont_FreeSansBold_18px_AA2); break;
    case 20: eglib_SetFont(&lib, &font_FreeFont_FreeSansBold_20px_AA2); break;
    case 28: eglib_SetFont(&lib, &font_FreeFont_FreeSansBold_28px_AA2); break;
    case 32: eglib_SetFont(&lib, &font_FreeFont_FreeSansBold_32px_AA2); break;
    case 48: eglib_SetFont(&lib, &font_FreeFont_FreeSansBold_48px_AA2); break;
    }
}
void align(Align a) { eglib_setFontOrigin(&lib, a == Align::Center ? FONT_MIDDLE : FONT_BOTTOM); }
int textWidth(const char *s) { return eglib_GetTextWidth(&lib, s); }
int text(int x, int y, const char *s) { return eglib_DrawText(&lib, x, y, s); }

}
