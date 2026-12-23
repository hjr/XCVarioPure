/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "PolarGauge.h"

#include "ArrowIndicator.h"
#include "WindIndicator.h"
#include "LargeFigure.h"
#include "screen/Compositor.h"
#include "math/Trigonometry.h"
#include "math/Floats.h"
#include "math/Units.h"
#include "Atmosphere.h"
#include "Colors.h"
#include "AdaptUGC.h"
#include "setup/SetupNG.h"
#include "logdefnone.h"

#include <cmath>
#include <algorithm>

extern AdaptUGC *MYUCG;

// These helpers replace compile-time static arrays: COLOR_* macros now resolve
// through the runtime g_skin pointer and cannot be used in static initializers.
static void setBowColor(int cidx) {
    switch (std::clamp(cidx, 0, 3)) {
        case 0:  MYUCG->setColor(COLOR_DGREEN); break;  // optimal / S2F
        case 1:  MYUCG->setColor(COLOR_BLUE);   break;  // info / neutral
        case 2:  MYUCG->setColor(COLOR_G_WARN);  break;  // G-meter warning
        default: MYUCG->setColor(COLOR_G_LIMIT); break;  // G-meter limit
    }
}
static void setLneColor(int cidx) {
    switch (std::clamp(cidx, 0, 2)) {
        case 0:  MYUCG->setColor(COLOR_LGREY); break;
        case 1:  MYUCG->setColor(COLOR_MGREY); break;
        default: MYUCG->setColor(COLOR_WHITE); break;
    }
}


////////////////////////////
// Function mapping the gauges value range to rad, or diced 0,5° steps

class LinGaugeFunc : public GaugeFunc
{
public:
    LinGaugeFunc(float scale, float zero) : GaugeFunc(scale, zero) {}
    float operator()(float a) const override { return (a - _mid_at) * _scale_k; }
    float invers(float rad) const override { return (rad / _scale_k) + _mid_at; }
};
class LogGaugeFunc : public GaugeFunc
{
public:
    LogGaugeFunc(float scale, float zero) : GaugeFunc(scale, zero) {_log=true;}
    float operator()(float a) const override { return fast_log2f(std::abs((a-_mid_at)) + 1.f) * _scale_k * (std::signbit((a-_mid_at)) ? -1. : 1.); }
    float invers(float rad) const override { return ((pow(2., std::abs(rad)) - 1.f) / _scale_k * (std::signbit(rad) ? -1.f : 1.f)) + _mid_at; }
};
// class RoseGaugeFunc : public GaugeFunc
// {
// public:
//     RoseGaugeFunc() : GaugeFunc(My_PIf/180.f, 90.f) {}
//     float operator()(float a) const override { return (a + _zero_at) * _scale_k; }
//     float invers(float rad) const override { return (rad / _scale_k) - _zero_at; }
// };

////////////////////////////
// GaugeBow

GaugeBow::GaugeBow(const PolarGauge &g, int16_t width, int16_t offset, int16_t cidx) :
    ScreenElement(g._ref.x, g._ref.y),
    _gauge(g),
    _width(width),
    _offset(offset),
    _cidx(cidx)
{
    _bbox = arcBox(0, 0);
}

// the area covers the bow and what it covered before, so only the change is damaged
void GaugeBow::set(int16_t idx)
{
    if (idx == _idx) {
        return;
    }
    const BoundingBox changed = arcBox(_idx, idx);
    _idx = idx;
    _bbox = arcBox(0, idx).unite(changed);
    damage(changed);
}

BoundingBox GaugeBow::arcBox(int16_t from, int16_t to) const
{
    if (from > to) {
        std::swap(from, to);
    }
    // the radii drawBow() paints between: a positive width grows inwards from the offset, a negative one outwards
    const int16_t w = std::abs(_width);
    const int16_t l2 = _gauge._radius + _offset + (_width < 0 ? w : 0);
    const int16_t l1 = l2 - w;
    BoundingBox box(Point(_gauge.CosCenteredDeg2(from, l1), _gauge.SinCenteredDeg2(from, l1)), Point());
    for (int16_t i = from;; i = std::min<int16_t>(i + 10, to)) {
        box.add(Point(_gauge.CosCenteredDeg2(i, l1), _gauge.SinCenteredDeg2(i, l1)));
        box.add(Point(_gauge.CosCenteredDeg2(i, l2), _gauge.SinCenteredDeg2(i, l2)));
        if (i == to) {
            break;
        }
    }
    box.enlarge(2);
    return box;
}

void GaugeBow::paint(const BoundingBox &area) const
{
    _gauge.drawBow(_idx, 0, _width, _offset, _cidx, area);
}


////////////////////////////
// GaugeMark

GaugeMark::GaugeMark(const PolarGauge &g) :
    ScreenElement(g._ref.x, g._ref.y),
    _gauge(g)
{
}

void GaugeMark::set(float val, ucg_color_t color)
{
    _value = val;
    _color = color;
    _center = _gauge.discCenter(val);
    redrawAt(BoundingBox::around(_center, 5));
}

void GaugeMark::paint(const BoundingBox &area) const
{
    MYUCG->setColor(_color.color[0], _color.color[1], _color.color[2]);
    MYUCG->drawDisc(_center.x, _center.y, 4, UCG_DRAW_ALL);
}


////////////////////////////
// PolarGauge

// pixel, pixel, degree, pixel
PolarGauge::PolarGauge(int16_t refx, int16_t refy, int16_t scale_end, int16_t radius, GaugeFlavor flavor) :
    ScreenElement(refx, refy),
    _flavor(flavor),
    _scale_max(deg2rad((float)scale_end)),
    _radius(radius),
    _scale_line_len(15 + (_flavor == PURE ? 7 : 0))
{
    func = new GaugeFunc(1.,0.);
    if ( flavor != COMPASS ) {
        if ( _flavor == XCVPRO ) {
            _arrow = new ArrowIndicator(*this, _radius-4, 22, 10);
        }
        else {
            int16_t arrow_len = display_orientation.get() == DISPLAY_NINETY ? 40 : 57;
            _arrow = new ArrowIndicator(*this, _radius+10, arrow_len, 6, 8);
        }
        _polar_sink = new GaugeBow(*this, 5, 1, BLUE);
        _climb_mark = new GaugeMark(*this);
        _climb_mark->setVisible(false);
    }
    else {
        _unit_fac = 1.;
        _range = 360.;
        _mrange = 0.;
    }
    const int16_t r = _radius + _scale_line_len + 3;
    _bbox = BoundingBox::around(_ref, r);
}
PolarGauge::~PolarGauge()
{
    delete _arrow;
    delete _wind_avg;
    delete _wind_live;
    delete _polar_sink;
    delete _climb_mark;
    delete _figure;
    delete func;
}

void PolarGauge::enableWindIndicator(bool avg, bool live) {
    if (avg && !_wind_avg) {
        _wind_avg = new WindIndicator(*this, false);
    }
    else if (!avg && _wind_avg) {
        delete _wind_avg;
        _wind_avg = nullptr;
    }
    if (live && !_wind_live) {
        _wind_live = new WindIndicator(*this, true);
    }
    else if (!live && _wind_live) {
        delete _wind_live;
        _wind_live = nullptr;
    }
}

// the gauge with what lies on its scale, in the order they cover each other
void PolarGauge::registerScale(Compositor &c)
{
    c.add(this);
    if ( _flavor != GLOAD && _polar_sink ) {
        c.add(_polar_sink);
        c.add(_climb_mark);
    }
    if ( _figure ) {
        c.add(_figure);
    }
}

void PolarGauge::registerIndicators(Compositor &c)
{
    if ( _wind_avg ) {
        c.add(_wind_avg);
    }
    if ( _wind_live ) {
        c.add(_wind_live);
    }
    if ( _arrow ) {
        c.add(_arrow);
    }
}

void PolarGauge::setRange(float pos_range, float center_at, bool log)
{
    _range = pos_range * _unit_fac;
    _mrange = 2 * center_at - _range;
    if ( func ) delete func;
    if ( log ) {
        func = new LogGaugeFunc(_scale_max / fast_log2f((_range - center_at) + 1.), center_at);
    }
    else {
        func = new LinGaugeFunc(_scale_max / (_range - center_at), center_at);
    }
    // pre-calc pixel dist for interval 0.5-1 on scale bow
    _dist05 = fast_iroundf(((*func)(1.) - (*func)(0.5)) * _radius); // in pixel
    buildScale();
    invalidate();
    if ( _climb_mark ) {
        _climb_mark->rescale();
    }
}

void PolarGauge::setFigOffset(int16_t ox, int16_t oy)
{
    if ( ! _figure ) {
        _figure = new LargeFigure(_ref.x+ox, _ref.y+oy);
    }
    else {
        _figure->setRef(_ref.x+ox, _ref.y+oy);
    }
}

void PolarGauge::setFigExtras(bool show)
{
    if ( _figure ) {
        _figure->showExtras(show);
    }
}

// > in [m/s]
void PolarGauge::draw(float a)
{
    drawIndicator(a * _unit_fac);
}

void PolarGauge::drawIndicator(float a)
{
    _arrow->set(dice_up(clipValue(a)));
}

// sink speed in [m/s]
void PolarGauge::drawPolarSink(mps_t a)
{
    _polar_sink->set(dice_up(clipValue(a * _unit_fac)));
}

void PolarGauge::showPolarSink(bool show)
{
    if ( _polar_sink ) {
        _polar_sink->setVisible(show);
    }
}

// The mean climb mark on the vario scale
void PolarGauge::drawAvgClimb() {
    constexpr mps_t AVG_CLIMB_MIN = 0.1f;    // below: no mark
    constexpr mps_t AVG_CLIMB_NOISE = 0.05f; // ignore smaller changes

    mps_t avclimb = average_climb.get(); // [m/sec]
    bool has = avclimb >= AVG_CLIMB_MIN;
    bool had = _prev_climb > .0f;
    if ( !has && !had ) {
        return;
    }
    // compare against the drawn value, so slow drifts add up and get drawn eventually
    mps_t delta = avclimb - _prev_climb;
    if ( has && had && std::fabs(delta) < AVG_CLIMB_NOISE ) {
        return;
    }
    _prev_climb = has ? avclimb : -1.f;
    if ( !has ) {
        _climb_mark->setVisible(false);
        return;
    }

    float T = mean_climb_major_change.get();
    ucg_color_t color = {COLOR_FIGURE};
    if ( had && delta >= T ) {
        color = {COLOR_GREEN};
    } else if ( had && delta <= -T ) {
        color = {COLOR_RED};
    }
    _climb_mark->set(avclimb * _unit_fac, color);
    _climb_mark->setVisible(true);
}

void PolarGauge::drawFigure(float a)
{
    if ( _figure ) {
        _figure->set(a * _unit_fac);
    }
}

void PolarGauge::updateFigureLabel()
{
    if ( _figure ) {
        _figure->updateLabel();
    }
}

void PolarGauge::drawWind(WindData s, WindData i)
{
    if ( wind_reference.get() == static_cast<int>(WindReference::WR_HEADING) && heading_tru.getValid() ) {
        rad_t heading = heading_tru.get();
        ESP_LOGI(FNAME, "heading %.1f", Units::rad_to_deg(heading));
        s.inclHeading(heading);
        i.inclHeading(heading);
    }

    if ( _wind_avg ) {
        _wind_avg->set(s);
    }
    if ( _wind_live ) {
        _wind_live->set(i);
    }
}

void PolarGauge::paint(const BoundingBox &area) const
{
    if ( _flavor == COMPASS ) {
        drawRose();
    }
    else {
        drawScale(area);
    }
}

Point PolarGauge::discCenter(float a) const
{
    int16_t val = dice_up(clipValue(a));
    int16_t pos = _radius + 15;
    return Point(CosCenteredDeg2(val, pos), SinCenteredDeg2(val, pos));
}

// a : in [rad]
// l1_off : line start offset from radius in [pixel]
// w : line width in [pixel]
// cidx : color index
PolarGauge::ScaleLine PolarGauge::scaleLine(float a, int16_t l1_off, int16_t w, int16_t cidx) const
{
    const float si = fast_sin_rad(a);
    const float co = fast_cos_rad(a);
    // half a pixel around, as wide and long as the former fill that included its edge pixels
    const float l1 = _radius + l1_off - 0.5f;
    const float l2 = _radius + _scale_line_len + 0.5f;
    const float half = w / 2.0f + 0.5f;
    const float along[4] = {l1, l1, l2, l2};
    const float across[4] = {half, -half, -half, half};

    ScaleLine line;
    line.cidx = std::clamp(cidx, (int16_t)0, (int16_t)2);
    line.box = placeCorners(si, co, along, across, 4, line.x, line.y);
    return line;
}

// corners along the radius at angle (si, co) and across it, their box with room for the anti-aliased edges
BoundingBox PolarGauge::placeCorners(float si, float co, const float *along, const float *across, int n, float *xs, float *ys) const
{
    BoundingBox box;
    for (int i = 0; i < n; i++) {
        xs[i] = _ref.x - co * along[i] + si * across[i];
        ys[i] = _ref.y - si * along[i] - co * across[i];
        const Point p(fast_iroundf(xs[i]), fast_iroundf(ys[i]));
        if (i == 0) {
            box = BoundingBox(p, Point());
        }
        box.add(p);
    }
    box.size += 1;
    box.enlarge(2);
    return box;
}

// draw a bow from old up to the indicator given in diced 0.5° steps, pos, the segments outside area skipped
void PolarGauge::drawBow(int16_t idx, int16_t old, int16_t w, int16_t off, int16_t cidx, const BoundingBox &area) const
{
    if (idx == old) {
        return;
    }
    setBowColor(cidx);
    int16_t l1 = _radius + off;
    if (  w < 0 ) {
        w = -w;
        l1 += w;
    }
    const int16_t across = w - 1; // the segments include their edge pixels
    int inc = (idx - old > 0) ? 1 : -1;
    if ( std::abs(w) > 5 && std::abs(old - idx) > 8)
    {
        inc *= 6;
    }
    int16_t step = std::abs(inc) * ((old<0||idx<0)?-1:1);
    for (int i = old; i != idx; i += inc)
    {
        int16_t x0 = CosCenteredDeg2(i, l1);
        int16_t y0 = SinCenteredDeg2(i, l1);
        int16_t x1 = CosCenteredDeg2(i + step, l1);
        int16_t y1 = SinCenteredDeg2(i + step, l1);
        int16_t xe = CosDeg2(i, across);
        int16_t ye = SinDeg2(i, across);

        const Point quad[4] = {Point(x0, y0), Point(x1, y1), Point(x1 + xe, y1 + ye), Point(x0 + xe, y0 + ye)};
        BoundingBox box(quad[0], Point());
        box.add(quad + 1, 3);
        box.enlarge(1);
        if (box.intersects(area)) {
            MYUCG->drawTetragon(x0, y0, x1, y1, x1 + xe, y1 + ye, x0 + xe, y0 + ye);
        }
        if (std::abs(inc) > 1 && std::abs(i - idx) < 8)
        {
            inc /= std::abs(inc);;
            step /= std::abs(step);
        }
    }
}

// scale label numbers for -_range .. _range w/o sign
// val: in [rad]
// labl: label value
PolarGauge::ScaleLabel PolarGauge::scaleLabel(float val, int16_t labl) const
{
    ScaleLabel l{Point(), BoundingBox(), ""};
    std::snprintf(l.text, sizeof(l.text), "%d", std::abs(labl));
    if ( _flavor == XCVPRO) {
        float to_side = 0.05;
        float incr = (_scale_max - std::abs(val)) * 2; // increase pos towards 0
        int16_t pos = _radius + 12 + (int)incr - 3;
        if (val > 0)
        {
            to_side += incr / ((My_PIf / 2.f) * 80);
        }
        else
        {
            to_side = -to_side;
            to_side -= incr / ((My_PIf / 2.f) * 80);
        }
        l.pos = Point(CosCentered(val + to_side, pos + (2 * incr)), SinCentered(val + to_side, pos + (2 * incr)));
        l.box = _bbox;
        return l;
    }
    MYUCG->setFont(ucg_font_fub20_hn, false);
    const int16_t w = MYUCG->getStrWidth(l.text);
    l.pos = Point(CosCenteredDeg2(dice_rad(val), _radius - 16) - w/2, SinCenteredDeg2(dice_rad(val), _radius - 16));
    l.box = BoundingBox(l.pos.x - 1, l.pos.y - 14, w + 2, 28);
    return l;
}

// only for the g-load display
void PolarGauge::colorRange(float from, float to, const BoundingBox &area) const
{
    int16_t ol = dice_up(from);

    // parse range from high to low
    float part_to = gload_pos_limit.get();
    if ( from > part_to ) {
        drawBow(ol, dice_up(part_to), -10, 0, PolarGauge::RED, area);
        ol = dice_up(part_to);
        from = part_to;
    }
    if ( from < to ) return;
    part_to = gload_pos_limit_low.get();
    if ( from > part_to ) {
        drawBow(ol, dice_up(part_to), -10, 0, PolarGauge::ORANGE, area);
    }
    from = gload_neg_limit_low.get();
    if ( from < to ) return;
    part_to = gload_neg_limit.get();
    ol = dice_up(part_to);
    drawBow(ol, dice_up(from), -10, 0, PolarGauge::ORANGE, area);
    from = part_to;
    if ( from < to ) return;
    drawBow(dice_up(to), ol, -10, 0, PolarGauge::RED, area);
}

// the scale lines and labels from _range down to _mrange
// with radius _radius
// to _ref center [pixel]
// and zero label offset according to (_mrange + _range) / 2
void PolarGauge::buildScale()
{
    _scale_lines.clear();
    _scale_labels.clear();
    if ( _flavor == COMPASS ) {
        return;
    }
    bool logscale = func->isLog();
    // line width in pixel
    int16_t w1 = 1, w2 = 2, w3 = 3;
    if ( _flavor != XCVPRO ) {
        w1 = (logscale) ? 2 : 0;
        w2 = 4;
        w3 = 6;
    }
    // line density on outer scale area
    int16_t modulo = (_range > 10) ? 20 : (_range < 5) ? 5 : 10; // typically start in "no details" area

    // increment in 1/10 scale steps
    int16_t start = fast_iroundf(_range)*10, stop = fast_iroundf(_mrange)*10;
    int16_t middleat = 10 * func->getZero();

    bool draw_label;
    for (int16_t a = start; a >= stop; a--)
    {
        draw_label = false;

        if (a == middleat + 10 || a == middleat - 10)
        {
            draw_label = true;
            if (a > 0)
            {
                modulo = (logscale && _dist05 > 47) ? 1 : (logscale && _dist05 > 28) ? 2 : (_dist05 > 29) ? 5 : 10; // go into the details around zero
            }
            else
            {
                modulo = (_range > 10) ? 20 : (_range < 5) ? 5 : 10; // leave the details around zero
            }
        }

        if (!(a % modulo))
        {
            float val = (*func)(static_cast<float>(a) / 10.);
            // a line to draw
            int16_t width = w1; // .1 little/short lines
            int16_t r_off = _scale_line_len / 2;

            if (logscale && !(a % 5))
            {
                // .5 small line
                width = w2;
                r_off = _scale_line_len / 3;
            }

            if (!(a % 10))
            {
                width = w3;
                r_off = 0;
                draw_label = true;
            }
            // ESP_LOGI(FNAME, "lines a:%d end:%d label: %d  width: %d", a, end, draw_label, width );

            if (width) {
                _scale_lines.push_back(scaleLine(val, r_off, width, width-1));
                if (draw_label)
                {
                    _scale_labels.push_back(scaleLabel(val, a / 10));
                }
            }
            draw_label = false;
        }
    }
    _scale_lines.shrink_to_fit();
    _scale_labels.shrink_to_fit();
}

// lines and labels outside of area are skipped
void PolarGauge::drawScale(const BoundingBox &area) const
{
    if ( _flavor == GLOAD ) {
        // draw orange and red areas into the background
        colorRange(fast_iroundf(_range), fast_iroundf(_mrange), area);
    }

    for (const ScaleLine &l : _scale_lines) {
        if ( l.box.intersects(area) ) {
            setLneColor(l.cidx);
            MYUCG->fillPolygonAA(l.x, l.y, 4);
        }
    }

    MYUCG->setFontPosCenter();
    if ( _flavor == XCVPRO ) {
        MYUCG->setColor(COLOR_LBBLUE);
    }
    else {
        MYUCG->setFont(ucg_font_fub20_hn, false);
        MYUCG->setColor(COLOR_SCALE_NUM);
    }
    for (const ScaleLabel &l : _scale_labels) {
        if ( l.box.intersects(area) ) {
            MYUCG->setPrintPos(l.pos.x, l.pos.y);
            MYUCG->print(l.text);
        }
    }
    MYUCG->setFontPosBottom();
}

// a [deg]; 0° ref on top
void PolarGauge::drawOneDot(int16_t a, int16_t size, int16_t cidx) const
{
    // ESP_LOGI(FNAME, "dot a:%ddeg", a);
    const float bx = fast_sin_idx(a*2) * _radius;
    const float by = fast_cos_idx(a*2) * _radius;
    setLneColor(cidx);
    MYUCG->fillDiscAA(_ref.x + bx, _ref.y - by, size + 0.5f);
}

void PolarGauge::drawRose() const
{
    for (int16_t a = _range - 10.f; a >= 0; a-=10)
    {
        if ( a == 0 ) {
            MYUCG->setColor(COLOR_LBBLUE);
            // Draw a blue triangle for heading-up, or N for north-up
            if ( wind_reference.get() == static_cast<int>(WindReference::WR_NORTH)) {
                MYUCG->setFont(ucg_font_fub11_hr);
                char c = 'N';
                int16_t w2 = MYUCG->getCharWidth(c)/2;
                MYUCG->setPrintPos(_ref.x-w2+1, _ref.y-_radius+9);
                MYUCG->print(c);
            }
            else {
                MYUCG->drawTriangle(_ref.x,_ref.y-_radius-6, _ref.x-4, _ref.y-_radius+2, _ref.x+4, _ref.y-_radius+2);
            }
        }
        else if (!(a % 30)) {
            drawOneDot( a, 2, 1);
        }
    }
}

////////////////////////////
// trigonometric helpers for gauge painters

// get sin/cos position from gauge index in radian with gauge centered mapping
int16_t PolarGauge::SinCentered(float val, int16_t len) const {
    return _ref.y - static_cast<int16_t>(fast_iroundf(fast_sin_rad(val) * len));
}
int16_t PolarGauge::CosCentered(float val, int16_t len) const { return _ref.x - static_cast<int16_t>(fast_iroundf(fast_cos_rad(val) * len)); }
// based on discrete integral values with 0.5deg resolution
int16_t PolarGauge::SinCenteredDeg2(int16_t val, int16_t len) const { return _ref.y - fast_iroundf(fast_sin_idx(val) * len); }
int16_t PolarGauge::CosCenteredDeg2(int16_t val, int16_t len) const { return _ref.x - fast_iroundf(fast_cos_idx(val) * len); }
int16_t PolarGauge::Sin(float val, int16_t len) const { return static_cast<int16_t>(fast_iroundf(fast_sin_rad(val) * len)); }
int16_t PolarGauge::Cos(float val, int16_t len) const { return static_cast<int16_t>(fast_iroundf(fast_cos_rad(val) * len)); }
int16_t PolarGauge::SinDeg2(int16_t val, int16_t len) const { return fast_iroundf(fast_sin_idx(val) * len); }
int16_t PolarGauge::CosDeg2(int16_t val, int16_t len) const { return fast_iroundf(fast_cos_idx(val) * len); }
