#pragma once
// What the scenes draw with, on a screen in memory.
#include <cstdint>

namespace painter {

constexpr int W = 240;
constexpr int H = 320;
constexpr int TILE_PIXELS = 7000;

enum Quadrant : uint8_t { UPPER_RIGHT = 1, UPPER_LEFT = 2, LOWER_LEFT = 4, LOWER_RIGHT = 8, ALL = 15 };
enum class Align { Bottom, Center };
struct Pt { int16_t x, y; };

extern uint16_t screen[H][W]; // RGB565
extern int transfers;            // to the display
extern int off_screen;           // of them, the ones reaching out of it

void init();
bool beginTile(int x, int y, int w, int h);
void endTile();
void clip(int x, int y, int w, int h);
void unclip();

void color(uint8_t r, uint8_t g, uint8_t b);
void background(uint8_t r, uint8_t g, uint8_t b);

// boxes and frames cover w x h pixels, lines and polygons their end points
void box(int x, int y, int w, int h);
void frame(int x, int y, int w, int h);
void roundBox(int x, int y, int w, int h, int r);
void roundFrame(int x, int y, int w, int h, int r);
void line(int x0, int y0, int x1, int y1);
void circle(int x, int y, int r, uint8_t quadrants);
void disc(int x, int y, int r);
void polygon(const Pt *p, int n);

// at sub-pixel positions, in tiles only
void polygonAA(const float *xs, const float *ys, int n, const float *inset);
void discAA(float x, float y, float r);
void roundRectAA(float x0, float y0, float x1, float y1, float r, float stroke);
void ringAA(float x, float y, float r_in, float r_out, uint8_t quadrants);

void font(int size); // 17, 18, 20, 28, 32 or 48
void align(Align a);
int textWidth(const char *s);
int text(int x, int y, const char *s); // returns the advance

}
