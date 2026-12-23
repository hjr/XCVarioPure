
/*
 * IpsDisplay.h
 *
 *  Created on: Jan 25, 2018
 *      Author: iltis
 */

#pragma once

#include "math/vector_3d_fwd.h"
#include "math/Units.h"

#include <string>
#include <cstdint>
#include <algorithm>

typedef enum e_sreens { INIT_DISPLAY_NULL, INIT_DISPLAY_RETRO=1, INIT_DISPLAY_FLARM=2, INIT_DISPLAY_GLOAD=4, INIT_DISPLAY_HORIZON=8 } e_screens_t;
extern int screens_init;

class AdaptUGC;
class PolarGauge;
class WindIndicator;
class WindIcon;
class McCready;
class S2FBar;
class Battery;
class Temperature;
class Altimeter;
class MultiGauge;
class CruiseStatus;
class FlapsBox;
class Quaternion;
class Connection;
class LoadPeaks;
class Compositor;

// Some geometry helper
struct Point;
using Vector2d = Point;

struct Point {
    Point() = default;
    constexpr Point(int16_t x, int16_t y) : x(x), y(y) {}
    int16_t x=0, y=0;
    Point operator+(const Point &p) const;
    Point& operator+=(const Point &p) { x += p.x; y += p.y; return *this; }
    Point& operator+=(int16_t val) { x += val; y += val; return *this; }
    Point operator-(const Point &p) const;
    Point& operator-=(const Point &p) { x -= p.x; y -= p.y; return *this; }
    Point& operator-=(int16_t val) { x -= val; y -= val; return *this; }
    // Point operator*(const Point &p) const;
    // Point& operator*=(const Point &p) { x *= p.x; y *= p.y; return *this; }
    Point rotate(rad_t alpha) const;
    static void scaleNshift(const Point *pts, int n, Point shift, float scale, Point *ret);
    static void rotate(const Point *pts, int n, int16_t ad2, Point *ret);
    static Point centralProjection(const vector_f &p, float focus); // todo should go into vector class, but needs Point for return value
    int dot(const Vector2d &v) const { return x * v.x + y * v.y; }
};

struct BoundingBox {
    Point origin;
    Point size;
    constexpr BoundingBox() : origin(Point(0, 0)), size(Point(0, 0)) {}
    constexpr BoundingBox(Point org, Point siz) : origin(org), size(siz) {}
    constexpr BoundingBox(int16_t x, int16_t y, int16_t w, int16_t h) : origin(Point(x, y)), size(Point(w, h)) {}
    static constexpr BoundingBox around(Point c, int16_t r) { return BoundingBox(c.x - r, c.y - r, 2 * r + 1, 2 * r + 1); }
    // text printed with the bottom font position at y, in a font of the given box height
    static constexpr BoundingBox ofText(int16_t x, int16_t y, int16_t w, int16_t font_height) { return BoundingBox(x, y - font_height, w, font_height + 1); }
    constexpr void initialize(Point p) { origin = p; size =  Point(); }
    void add(Point p);
    void add(const Point *pts, int n);
    void enlarge(int16_t val);
    void move(Point delta) { origin += delta; }
    bool isIn(Point p) const;
    constexpr int16_t right() const { return origin.x + size.x; }
    constexpr int16_t bottom() const { return origin.y + size.y; }
    constexpr bool isEmpty() const { return size.x <= 0 || size.y <= 0; }
    constexpr int area() const { return isEmpty() ? 0 : size.x * size.y; }
    constexpr bool intersects(const BoundingBox &b) const {
        return !isEmpty() && !b.isEmpty() && origin.x < b.right() && b.origin.x < right()
            && origin.y < b.bottom() && b.origin.y < bottom();
    }
    constexpr BoundingBox intersection(const BoundingBox &b) const {
        const int16_t x = std::max(origin.x, b.origin.x);
        const int16_t y = std::max(origin.y, b.origin.y);
        return BoundingBox(x, y, std::max<int16_t>(std::min(right(), b.right()) - x, 0),
            std::max<int16_t>(std::min(bottom(), b.bottom()) - y, 0));
    }
    constexpr BoundingBox unite(const BoundingBox &b) const {
        if (isEmpty()) { return b; }
        if (b.isEmpty()) { return *this; }
        const int16_t x = std::min(origin.x, b.origin.x);
        const int16_t y = std::min(origin.y, b.origin.y);
        return BoundingBox(x, y, std::max(right(), b.right()) - x, std::max(bottom(), b.bottom()) - y);
    }
    constexpr bool operator==(const BoundingBox &b) const {
        return origin.x == b.origin.x && origin.y == b.origin.y && size.x == b.size.x && size.y == b.size.y;
    }
};

// Hesse form of a 2d straight line: Normal x Pxy + d = 0
struct Line {
    Line() = default;
    Line(const Quaternion &q, bool respect_mbox = false);
    float _nx = 0;
    float _ny = 0;
    float _d = 0;
    float fct(Point p) const; // the Hesse function evaluated at point p
    Point intersect(Point p1, Point p2) const;
    bool operator==(const Line &r) const;
    bool similar(const Line &r) const;
    bool isDefined() const { return _nx != 0 || _ny != 0; }
    inline float getD() const { return _d; }
    Point mapToHorizon(Point p) const;
    Point limitToScreen(Point p, bool respect_mbox) const;
    float getDistance(Point p) const { return fct(p); }
};

//
// Routines that manipulate the display contents must always be called from the DrawDisplay context!
// Functions that are safe to be called from any context are marked.
//
class IpsDisplay {
public:
	IpsDisplay( AdaptUGC *aucg );
	~IpsDisplay();
	static void setupDisplay();
	static void setGlobalColors();
	static void writeText( int line, const char *text );
	static void writeText( int line, std::string &text );
	static void drawDisplay();

    // the screen clipped by two lines: 4 corners, and up to 2 more points for each line
    static constexpr int MAX_POLYGON_POINTS = 8;
    static void clipPolygonByLine(const Point *poly, int n, const Line &l, Point *above, int *na, Point *below, int *nb);
    static void drawPolygon(Point *pts, int n);
    static void drawPolyFrame(Point *pts, int n);

	static void drawLoadDisplay( float loadFactor );
	static void initDisplay();
    static void showProgressive() { if ( tick > PROGRESSIVE_TO ) tick = 0; } // show progressive elements for some time, then clear them
	static void clear();   // erase whole display
	static void releaseScreen();
	static void redrawValues();
    // the following may be called from any context (!)
	static void setCruiseChanged();
    static void setQnhChanged();

	static inline AdaptUGC *getDisplay() { return ucg; };
	static AdaptUGC *ucg;

  private:
    static PolarGauge *MAINgauge;
    static PolarGauge *WNDgauge;
    static WindIcon *WNDicon;
    static McCready *MCgauge;
    static S2FBar *S2FBARgauge;
    static Battery *BATgauge;
    static Altimeter *ALTgauge;
    static MultiGauge *TOPgauge;
    static CruiseStatus *VCSTATgauge;
    static FlapsBox *FLAPSgauge;
    static Temperature* OATgauge;
    static Connection* CONNgauge;
    static LoadPeaks* LOADpeaks;
    static Compositor *compositor;

    static constexpr int PROGRESSIVE_TO = 1000;
    static int tick;

    // local variabls for dynamic display
    static Point screen_edge[4];

    static void drawBT();
    static void drawCable(int16_t x, int16_t y);
    static void drawWifi(int x, int y);
    static void drawConnection(int16_t x, int16_t y);
    static void initLoadDisplay();
};

extern IpsDisplay *Display;
