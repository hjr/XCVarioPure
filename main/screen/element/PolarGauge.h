/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "ScreenElement.h"
#include "LargeFigure.h"
#include "driver/display/Lcd.h"
#include "core/Wind.h"
#include "math/Trigonometry.h"
#include "math/Units.h"

#include <algorithm>
#include <vector>

class ArrowIndicator;
class WindIndicator;
class ThermalAssist;
class Compositor;
class PolarGauge;


// a colored bow along the scale, from zero up to a value
class GaugeBow : public ScreenElement
{
public:
    GaugeBow(const PolarGauge &g, int16_t width, int16_t offset, int16_t cidx);
    void set(int16_t idx);
    void paint(const BoundingBox &area) const override;

private:
    BoundingBox arcBox(int16_t from, int16_t to) const;

    const PolarGauge &_gauge;
    const int16_t _width;
    const int16_t _offset;
    const int16_t _cidx;
    int16_t _idx = 0;
};

// a disc on the outer side of the scale, marking a value
class GaugeMark : public ScreenElement
{
public:
    explicit GaugeMark(const PolarGauge &g);
    void set(float val, Color color);
    void rescale() { set(_value, _color); }
    void paint(const BoundingBox &area) const override;

private:
    const PolarGauge &_gauge;
    float _value = 0.f;
    Point _center;
    Color _color;
};

// map gauge values to gauge scale angles
class GaugeFunc
{
public:
    GaugeFunc(float scale, float zero) : _scale_k(scale), _mid_at(zero) {}
    virtual ~GaugeFunc() = default;
    // calculate a gauge indicator position in rad (-_scale_max .. _scale_max) for an gauge indicated value
    virtual float operator()(float a) const { return 0.; }
    // inverse to operator. Get the value for an indicator position in radian
    virtual float invers(float rad) const { return 0.; }
    float getZero() const { return _mid_at; }
    bool isLog() const { return _log; }

protected:
    float _scale_k; // scale factor
    float _mid_at; // value at the middle of the scale
    bool _log = false; // is the function logarithmic
};

// a polar gauge, painting its scale or compass rose, and owning the indicators that go with it
class PolarGauge : public ScreenElement
{
    friend class ArrowIndicator;
    friend class WindIndicator;
    friend class LargeFigure;
    friend class ThermalAssist;
    friend class GaugeBow;
    friend class GaugeMark;

public:
    using GaugeFlavor = enum : uint8_t { PURE, XCVPRO, GLOAD, COMPASS};

    PolarGauge(int16_t refx, int16_t refy, int16_t scale_end, int16_t radius, GaugeFlavor flavor);
    ~PolarGauge();
    void enableWindIndicator(bool avg, bool live);
    void registerScale(Compositor &c);
    void registerIndicators(Compositor &c);
    void setRange(float pos_range, float center_at, bool log);
    float getMRange() const { return _mrange; }
    void setUnit(float uf) { _unit_fac = uf; }
    void setFigOffset(int16_t ox, int16_t oy);
    void setFigExtras(bool show);
    void setFlavor(GaugeFlavor flavor) { _flavor = flavor; }

    using ScreenElement::draw;
    void draw(float a);
    void drawIndicator(float a);
    void drawPolarSink(mps_t a);
    void showPolarSink(bool show);
    void drawAvgClimb();
    void drawFigure(float a);
    void updateFigureLabel();
    void setFigureTexts(const char *label, const char *unit);
    void drawWind(WindData s, WindData i);
    using BowColorIdx = enum { GREEN, BLUE, ORANGE, RED };
    void paint(const BoundingBox &area) const override;

  private:
    struct ScaleLine {
        float x[4];
        float y[4];
        BoundingBox box;
        int16_t cidx;
    };
    struct ScaleLabel {
        Point pos;
        BoundingBox box;
        char text[6];
    };
    void buildScale();
    void drawScale(const BoundingBox &area) const;
    void drawRose() const;
    void colorRange(float from, float to, const BoundingBox &area) const;

  private:
    // indicator and attributes
    ArrowIndicator *_arrow = nullptr;
    WindIndicator *_wind_avg = nullptr;
    WindIndicator *_wind_live = nullptr;
    GaugeBow *_polar_sink = nullptr;
    GaugeMark *_climb_mark = nullptr;
    GaugeFlavor _flavor = PURE;
    float _scale_max = 1.57f; // half scale extend in rad
    int16_t _radius = 50; // pixel
    int16_t _scale_line_len = 50 + 20; // pixel, end of scale
    float _range = 5.; // max positive value of the scale
    float _mrange = -5.; // resulting from range and zero_at, assuming an always symetric scale
    int16_t _dist05;
    std::vector<ScaleLine> _scale_lines;
    std::vector<ScaleLabel> _scale_labels;
    static constexpr const float IDX_SCALE = 360.f/My_PIf; // cut the scale range into discrete 0.5deg steps [rad]
    float _unit_fac = 1.f; // scale  from SI units to the gauge units
    mps_t _prev_climb = -1.f;

    // gauge value as average or figures
    LargeFigure *_figure = nullptr;

    // gauge function
    GaugeFunc *func = nullptr; // map value range to scale range [rad]
    // dice up into (arbitrary) discrete steps, map scale range into a 0,5° step counter
    int16_t dice_up(float a) const { return (int16_t)(IDX_SCALE*(*func)(a)); } // output in 0.5° steps
    int16_t dice_rad(float rad) const { return (int16_t)(rad*IDX_SCALE); } // input in [rad], output in 0.5° steps

    // trigonometric macros
    int16_t SinCentered(float val, int16_t len) const; // output in pixel
    int16_t CosCentered(float val, int16_t len) const;
    int16_t SinCenteredDeg2(int16_t val, int16_t len) const;
    int16_t CosCenteredDeg2(int16_t val, int16_t len) const;
    int16_t Sin(float val, int16_t len) const;
    int16_t Cos(float val, int16_t len) const;
    int16_t SinDeg2(int16_t val, int16_t len) const;
    int16_t CosDeg2(int16_t val, int16_t len) const;

    // gauge helpers
    inline float clipValue(float a) const { return std::clamp(a, _mrange, _range); };
    Point discCenter(float val) const;
    BoundingBox placeCorners(float si, float co, const float *along, const float *across, int n, float *xs, float *ys) const;
    ScaleLine scaleLine(float a, int16_t l1_off, int16_t w, int16_t cidx) const;
    void drawBow(int16_t idx, int16_t old, int16_t w, int16_t off, int16_t cidx, const BoundingBox &area) const;
    ScaleLabel scaleLabel(float val, int16_t labl) const;
    void drawOneDot(int16_t a, int16_t size, int16_t cidx) const;
};
