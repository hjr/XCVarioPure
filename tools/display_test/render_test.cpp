// Renders every shape and glyph the firmware uses, directly to the display and in tiles through the buffer.
// compare_images.py checks the results against the stored images.
#include "Painter.h"
#include "test_util.h"
#include "ipslib/Geometry.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <thread>

using namespace painter;

namespace {

void lines(bool)
{
    color(255, 255, 255);
    for (int a = 0; a < 360; a += 15) {
        const float r = a * float(M_PI) / 180.f;
        line(120, 100, 120 + int(90 * std::cos(r)), 100 + int(90 * std::sin(r)));
    }
    color(255, 160, 0);
    line(10, 220, 60, 220);
    line(60, 230, 10, 230);
    line(10, 240, 10, 300);
    line(20, 300, 20, 240);
    line(-20, 250, 260, 290); // over the edges of the screen
    line(100, 310, 100, 310);
}

void boxes(bool)
{
    color(0, 200, 80);
    box(5, 5, 60, 40);
    box(-10, 60, 40, 20);
    box(220, 60, 40, 20);
    box(100, 10, 1, 1);
    color(255, 255, 255);
    frame(80, 20, 60, 40);
    frame(82, 22, 56, 36);
    color(80, 160, 255);
    roundBox(10, 100, 60, 31, 8);
    roundBox(90, 100, 30, 11, 5);
    roundFrame(10, 150, 61, 31, 4);
    roundFrame(90, 150, 41, 41, 12);
    color(200, 0, 0);
    clip(150, 100, 50, 50);
    box(140, 90, 40, 40);
    clip(170, 110, 100, 100); // intersects the clip range around it
    color(255, 255, 0);
    box(100, 100, 100, 100);
    unclip();
    line(140, 145, 220, 145);
    unclip();
    line(140, 160, 220, 160);
}

void circles(bool)
{
    color(255, 255, 255);
    for (int r = 2; r <= 50; r += 8) {
        circle(60, 60, r, ALL);
    }
    circle(170, 60, 16, UPPER_RIGHT);
    circle(170, 60, 17, UPPER_RIGHT);
    circle(170, 60, 24, LOWER_LEFT | UPPER_LEFT);
    color(255, 60, 60);
    for (int r = 1; r <= 9; r++) {
        disc(20 + r * 21, 140, r);
    }
    disc(60, 210, 45);
    disc(235, 210, 30); // over the edge
    color(0, 0, 0);
    disc(60, 210, 20);
}

void polygons(bool)
{
    const Pt tri[] = {{10, 10}, {60, 30}, {20, 80}};
    const Pt flat[] = {{80, 20}, {140, 20}, {110, 60}};
    const Pt quad[] = {{160, 10}, {220, 40}, {210, 60}, {150, 30}};
    const Pt rect[] = {{150, 80}, {180, 80}, {180, 100}, {150, 100}};
    const Pt penta[] = {{60, 100}, {100, 130}, {85, 170}, {35, 170}, {20, 130}};
    const Pt hexa[] = {{160, 120}, {200, 120}, {220, 150}, {200, 180}, {160, 180}, {140, 150}};
    color(80, 180, 255);
    polygon(tri, 3);
    polygon(flat, 3);
    polygon(quad, 4);
    polygon(rect, 4);
    polygon(penta, 5);
    polygon(hexa, 6);
    // sky and earth
    const Pt sky[] = {{0, 200}, {240, 200}, {240, 240}, {0, 280}};
    const Pt earth[] = {{0, 280}, {240, 240}, {240, 320}, {0, 320}};
    polygon(sky, 4);
    color(150, 90, 30);
    polygon(earth, 4);
}

void smooth(bool tiled)
{
    if (!tiled) {
        return;
    }
    static const float outline[5] = {0.f, 1.5f, 1.5f, 1.5f, 1.5f};
    for (int k = 0; k < 6; k++) {
        const float a = k * 1.1f + .2f, c = std::cos(a), s = std::sin(a);
        const float px[5] = {-6, 40, 50, 40, -6}, py[5] = {-5, -4, 0, 4, 5};
        float x[5], y[5];
        for (int i = 0; i < 5; i++) {
            x[i] = 120.3f + (px[i] + 15) * c - py[i] * s;
            y[i] = 80.6f + (px[i] + 15) * s + py[i] * c;
        }
        color(90, 90, 90);
        polygonAA(x, y, 5, nullptr);
        color(255, 160, 0);
        polygonAA(x, y, 5, outline);
    }
    color(255, 255, 255);
    discAA(40.3f, 190.7f, 25.5f);
    discAA(90.5f, 190.f, .8f);
    roundRectAA(110.5f, 170.5f, 170.5f, 200.5f, 6.f, 0.f);
    roundRectAA(180.5f, 170.5f, 230.5f, 210.5f, 9.f, 1.5f);
    ringAA(60, 270, 20.5f, 23.5f, ALL);
    ringAA(150, 270, 20.5f, 26.5f, UPPER_RIGHT | LOWER_RIGHT | LOWER_LEFT);
}

void texts(bool)
{
    color(255, 255, 255);
    int y = 20;
    for (int size : {17, 18, 20, 28, 32}) {
        font(size);
        align(Align::Bottom);
        text(4, y + size, "Vario 123 jgW");
        y += size + 6;
    }
    font(20);
    text(4, 190, "12° 0.5 m/s²");
    font(48);
    text(60, 250, "-3.5");
    font(20);
    align(Align::Center);
    line(150, 200, 235, 200);
    text(160, 200, "Mid");
    align(Align::Bottom);
    text(210, 300, "clipped"); // over the edge
    background(0, 60, 120);
    text(10, 300, "on blue");
    background(0, 0, 0);
}

template <int SIZE, int FIRST>
void glyphs(bool)
{
    color(255, 255, 255);
    font(SIZE);
    align(Align::Bottom);
    int x = 2, y = SIZE + 6;
    for (int c = FIRST; c < 127; c++) {
        const char s[2] = {char(c), 0};
        if (x + textWidth(s) > W - 2) {
            x = 2;
            y += SIZE + 6;
        }
        x += text(x, y, s);
    }
}

void figures(bool)
{
    color(255, 255, 255);
    font(48);
    text(5, 60, "-0123");
    text(5, 120, "4567");
    text(5, 180, "89. o");
}

struct Scene {
    const char *name;
    void (*draw)(bool tiled);
};

const Scene SCENES[] = {
    {"lines", lines}, {"boxes", boxes}, {"circles", circles}, {"polygons", polygons}, {"smooth", smooth}, {"texts", texts},
    {"font17", glyphs<17, 32>}, {"font18", glyphs<18, 32>}, {"font20", glyphs<20, 32>},
    {"font28", glyphs<28, 32>}, {"font32", glyphs<32, 32>}, {"font32b", glyphs<32, 78>}, {"figures", figures},
};

void write(const std::string &path)
{
    FILE *f = std::fopen(path.c_str(), "wb");
    if (!f) {
        check(false, path.c_str());
        return;
    }
    std::fprintf(f, "P6\n%d %d\n255\n", W, H);
    for (auto &row : screen) {
        for (uint16_t p : row) {
            const uint8_t rgb[3] = {uint8_t((p >> 11) << 3), uint8_t(((p >> 5) & 63) << 2), uint8_t((p & 31) << 3)};
            std::fwrite(rgb, 1, 3, f);
        }
    }
    std::fclose(f);
}

}

// the horizon page clips its box by the horizon, and that by the horizon drawn before
void checkClipping()
{
    const Point square[4] = {{0, 100}, {100, 100}, {100, 0}, {0, 0}};
    Polygon above, below, band, rest;
    clipPolygonByLine(square, 4, Line(1.f, 1.f, 50.f), above, below);
    check(above.n == 5 && below.n == 3, "a corner cut off leaves five and three points");
    clipPolygonByLine(above.pts, above.n, Line(1.f, 1.f, 150.f), rest, band);
    check(band.n == 6 && rest.n == 3, "a band across the square has six points");
    clipPolygonByLine(square, 4, Line(0.f, 1.f, 500.f), above, below);
    check(above.n == 0 && below.n == 4, "a line beside the square does not cut it");
    clipPolygonByLine(square, 4, Line(1.f, -1.f, 0.f), above, below);
    check(above.n >= 3 && above.n <= Polygon::MAX_POINTS && below.n >= 3, "a cut through two corners makes two triangles");
}

// the data monitor prints from the communication tasks while the display task paints
void checkTasks()
{
    std::memset(screen, 0, sizeof(screen));
    background(0, 0, 0);
    color(255, 255, 255);
    font(20);
    align(Align::Bottom);
    std::thread other([] {
        for (int i = 0; i < 300; i++) {
            text(0, 300, "from another task");
            box(0, 310, W, 5);
        }
    });
    for (int i = 0; i < 300; i++) {
        beginTile(20, 20, 100, 60);
        box(30, 30, 80, 40);
        endTile();
    }
    other.join();
    int inked = 0;
    for (int y = 0; y < 100; y++) {
        for (int x = 0; x < W; x++) {
            inked += screen[y][x] != 0;
        }
    }
    check(inked == 80 * 40 && off_screen == 0, "a tile is not disturbed by another task");
}

int main(int argc, char **argv)
{
    const std::string dir = argc > 1 ? argv[1] : ".";
    init();
    background(0, 0, 0);
    for (const Scene &s : SCENES) {
        for (bool tiled : {false, true}) {
            std::memset(screen, 0, sizeof(screen));
            if (tiled) {
                const int rows = TILE_PIXELS / W;
                for (int y = 0; y < H; y += rows) {
                    if (beginTile(0, y, W, std::min(rows, H - y))) {
                        s.draw(true);
                        endTile();
                    }
                }
            }
            else {
                s.draw(false);
            }
            if (tiled || s.draw != smooth) {
                write(dir + "/" + s.name + (tiled ? "_tiled" : "_direct") + ".ppm");
            }
        }
    }

    check(off_screen == 0, "no transfer reaches out of the screen");
    checkClipping();
    checkTasks();
    transfers = 0;
    font(20);
    align(Align::Bottom);
    text(0, 100, "A line of a menu");
    check(transfers == 1, "a short text is a single transfer");
    check(text(100, 100, "a\x01" "b") == textWidth("a\x01" "b"), "text advances by its width, also with a missing glyph");
    return failures;
}
