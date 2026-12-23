/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "ipslib/Geometry.h"

#include "math/Floats.h"
#include "math/Trigonometry.h"

#include <cmath>

// alpha [rad]
Point Point::rotate(rad_t alpha) const {
    float cos_a = fast_cos_rad(alpha);
    float sin_a = fast_sin_rad(alpha);
    return Point( x * cos_a - y * sin_a, x * sin_a + y * cos_a );
}
void Point::scaleNshift(const Point *pts, int n, Point shift, float scale, Point *ret)
{
    for ( int i = 0; i < n; i++ ) {
        ret[i].x = fast_iroundf(pts[i].x * scale) + shift.x;
        ret[i].y = fast_iroundf(pts[i].y * scale) + shift.y;
    }
}
void Point::rotate(const Point *pts, int n, int16_t ad2, Point *ret)
{
    float cos_a = fast_cos_idx(ad2);
    float sin_a = fast_sin_idx(ad2);
    for ( int i = 0; i < n; i++ ) {
        int16_t x = pts[i].x;
        int16_t y = pts[i].y;
        ret[i].x = fast_iroundf(x * cos_a - y * sin_a);
        ret[i].y = fast_iroundf(x * sin_a + y * cos_a);
    }
}

void BoundingBox::add(Point p) {
    Point end = origin + size;
    if (p.x < origin.x) origin.x = p.x;
    if (p.y < origin.y) origin.y = p.y;
    if (p.x > end.x) end.x = p.x;
    if (p.y > end.y) end.y = p.y;
    size = end - origin;
}
void BoundingBox::add(const Point *pts, int n) {
    for (int i=0; i<n; i++) {
        add(pts[i]);
    }
}
void BoundingBox::enlarge(int16_t val) {
    origin -= val;
    size += 2 * val;
}
bool BoundingBox::isIn(Point p) const {
    return p.x >= origin.x && p.x < right() && p.y >= origin.y && p.y < bottom();
}

Line::Line(float nx, float ny, float d) {
    const float norm = std::sqrt(nx * nx + ny * ny);
    _nx = nx / norm;
    _ny = ny / norm;
    _d = d / norm;
}
// compute intersection point of line with segment p1-p2
Point Line::intersect(Point p1, Point p2) const {
    int dx = p2.x - p1.x;
    int dy = p2.y - p1.y;
    float num = _d - (_nx * p1.x + _ny * p1.y);
    float den = _nx * dx + _ny * dy;
    float t = std::clamp(num / den, 0.f, 1.f); // prevents extrusion due to rounding
    return Point(fast_iroundf(dx * t + p1.x), fast_iroundf(dy * t + p1.y));
}
bool Line::operator==(const Line &r) const
{
    return floatEqualFast(_nx, r._nx) && floatEqualFast(_ny, r._ny) && floatEqualFast(_d, r._d);
}
bool Line::similar(const Line &r) const
{
    return (floatEqualFastAbs(_nx, r._nx, 1e-2f)) && (floatEqualFastAbs(_ny, r._ny, 1e-2f)) && (floatEqualFastAbs(_d, r._d, 2.f));
}

void clipPolygonByLine(const Point *poly, int n, const Line &l, Polygon &above, Polygon &below)
{
    constexpr float ON_LINE = 0.25f; // pixels
    above.n = 0;
    below.n = 0;
    for (int i = 0; i < n; i++) {
        const Point p1 = poly[i];
        const Point p2 = poly[(i + 1) % n];
        const float f1 = l.fct(p1);
        const bool in1 = f1 > ON_LINE;
        const bool in2 = l.fct(p2) > ON_LINE;
        if (in1 || f1 >= -ON_LINE) {
            above.add(p1);
        }
        if (!in1) {
            below.add(p1);
        }
        if (in1 != in2) {
            const Point cut = l.intersect(p1, p2);
            above.add(cut);
            below.add(cut);
        }
    }
}
