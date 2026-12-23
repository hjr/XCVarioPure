#include "Painter.h"

#include "ipslib/IpsCanvas.h"

namespace {

IpsCanvas canvas;

}

// the display in memory
void Ili9341::begin(const Config &) {}
void Ili9341::write(int16_t x, int16_t y, int16_t w, int16_t h, const uint16_t *pixels)
{
    painter::transfers++;
    if (w <= 0 || h <= 0 || x < 0 || y < 0 || x + w > painter::W || y + h > painter::H) {
        painter::off_screen++;
        return;
    }
    for (int i = 0; i < w * h; i++) {
        painter::screen[y + i / w][x + i % w] = Color::swapped(pixels[i]);
    }
}

namespace painter {

uint16_t screen[H][W];
int transfers = 0;
int off_screen = 0;

void init() { canvas.begin({}); }
bool beginTile(int x, int y, int w, int h) { return canvas.beginTile(BoundingBox(x, y, w, h)); }
void endTile() { canvas.endTile(); }
void clip(int x, int y, int w, int h) { canvas.setClip(BoundingBox(x, y, w, h)); }
void unclip() { canvas.undoClip(); }

void color(uint8_t r, uint8_t g, uint8_t b) { canvas.setColor(Color(r, g, b)); }
void background(uint8_t r, uint8_t g, uint8_t b) { canvas.setBackground(Color(r, g, b)); }

void box(int x, int y, int w, int h) { canvas.fillRect(x, y, w, h); }
void frame(int x, int y, int w, int h) { canvas.drawFrame(x, y, w, h); }
void roundBox(int x, int y, int w, int h, int r) { canvas.fillRoundRect(x, y, w, h, r); }
void roundFrame(int x, int y, int w, int h, int r) { canvas.drawRoundFrame(x, y, w, h, r); }
void line(int x0, int y0, int x1, int y1) { canvas.drawLine(x0, y0, x1, y1); }
void circle(int x, int y, int r, uint8_t quadrants) { canvas.drawCircle(x, y, r, quadrants); }
void disc(int x, int y, int r) { canvas.fillDisc(x, y, r); }
void polygon(const Pt *p, int n)
{
    Polygon poly;
    for (int i = 0; i < n; i++) {
        poly.add(Point(p[i].x, p[i].y));
    }
    canvas.fillPolygon(poly);
}

void polygonAA(const float *xs, const float *ys, int n, const float *inset) { canvas.fillPolygonAA(xs, ys, n, inset); }
void discAA(float x, float y, float r) { canvas.fillDiscAA(x, y, r); }
void roundRectAA(float x0, float y0, float x1, float y1, float r, float stroke) { canvas.fillRoundRectAA(x0, y0, x1, y1, r, stroke); }
void ringAA(float x, float y, float r_in, float r_out, uint8_t quadrants) { canvas.fillRingAA(x, y, r_in, r_out, quadrants); }

void font(int size)
{
    for (const Font *f : {&Font::Sans17, &Font::Sans18, &Font::Sans20, &Font::Sans28, &Font::Sans32, &Font::Sans48}) {
        if (f->size == size) {
            canvas.setFont(*f);
        }
    }
}
void align(Align a) { canvas.setTextAlign(a == Align::Center ? TextAlign::Center : TextAlign::Bottom); }
int textWidth(const char *s) { return canvas.font().width(s); }
int text(int x, int y, const char *s) { return canvas.drawText(x, y, s); }

}
