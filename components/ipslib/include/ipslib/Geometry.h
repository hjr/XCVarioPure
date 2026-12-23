/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "math/Units.h"

#include <algorithm>
#include <cstdint>

struct Point;
using Vector2d = Point;

struct Point {
    Point() = default;
    constexpr Point(int16_t x, int16_t y) : x(x), y(y) {}
    int16_t x=0, y=0;
    constexpr Point operator+(const Point &p) const { return Point(x + p.x, y + p.y); }
    constexpr Point& operator+=(const Point &p) { x += p.x; y += p.y; return *this; }
    constexpr Point& operator+=(int16_t val) { x += val; y += val; return *this; }
    constexpr Point operator-(const Point &p) const { return Point(x - p.x, y - p.y); }
    constexpr Point& operator-=(const Point &p) { x -= p.x; y -= p.y; return *this; }
    constexpr Point& operator-=(int16_t val) { x -= val; y -= val; return *this; }
    Point rotate(rad_t alpha) const;
    static void scaleNshift(const Point *pts, int n, Point shift, float scale, Point *ret);
    static void rotate(const Point *pts, int n, int16_t ad2, Point *ret);
    constexpr int dot(const Vector2d &v) const { return x * v.x + y * v.y; }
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

// Hesse form of a 2d straight line: Normal x Pxy - d = 0
struct Line {
    Line() = default;
    Line(float nx, float ny, float d); // of any length, gets normalized
    float _nx = 0;
    float _ny = 0;
    float _d = 0;
    float fct(Point p) const { return _nx * p.x + _ny * p.y - _d; } // the signed distance of p
    Point intersect(Point p1, Point p2) const;
    bool operator==(const Line &r) const;
    bool similar(const Line &r) const;
    bool isDefined() const { return _nx != 0 || _ny != 0; }
};

// A convex polygon of a few points. Points beyond the capacity are dropped.
struct Polygon {
    static constexpr int MAX_POINTS = 8; // the screen clipped by two lines: 4 corners, and up to 2 more points for each line
    Point pts[MAX_POINTS];
    int n = 0;
    void add(Point p) { if (n < MAX_POINTS) { pts[n++] = p; } }
};

// split a convex polygon by a line into the parts above (fct > 0) and below it
void clipPolygonByLine(const Point *poly, int n, const Line &l, Polygon &above, Polygon &below);
