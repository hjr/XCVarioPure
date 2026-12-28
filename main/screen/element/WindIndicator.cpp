/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "WindIndicator.h"

#include "math/Floats.h"
#include "PolarGauge.h"
#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "setup/SetupNG.h"
#include "logdefnone.h"

#include <cstdio>


int16_t WindIndicator::_cheight = 0;
int16_t WindIndicator::_cwidth = 0;


WindIndicator::WindIndicator(PolarGauge &g, bool live) :
    ScreenElement(g._ref.x, g._ref.y),
    _gauge(g),
    _live(live)
{
    Lcd.setFont(Font::Sans20);
    _cheight = Lcd.font().height();
    _cwidth = Lcd.textWidth("0");

    if ( _live ) {
        _color = COLOR_ORANGE;
    }
    else {
        _color = COLOR_LBBLUE;
    }
}

// a new wind, the direction relative to the gauge, northwind as 0°
void WindIndicator::set(WindData w)
{
    if (w == _wind) {
        return;
    }
    ESP_LOGI(FNAME, "Wind (%d,%.2f)", w.getDeg(), w.getVal());
    if (_wind.isValid()) {
        damageShown(geometry());
    }
    _wind = w;
    if (!_wind.isValid()) {
        _bbox = BoundingBox();
        return;
    }
    const Geometry g = geometry();
    _bbox = textBox(g).unite(tipBox(g));
    damageShown(g);
}

// the number and the tip lie on opposite sides of the gauge, the area between them is left alone
void WindIndicator::damageShown(const Geometry &g) const
{
    damage(textBox(g));
    damage(tipBox(g));
}

// 0° reference on top of the compass rose
WindIndicator::Geometry WindIndicator::geometry() const
{
    const float si = -fast_sin_idx(_wind.getDeg2());
    const float co = fast_cos_idx(_wind.getDeg2());
    // every point rounded once from its exact position, so the tip stays symmetric at any angle
    auto x_at = [&](float along, float across) { return _gauge._ref.x + si * along + co * across; };
    auto y_at = [&](float along, float across) { return _gauge._ref.y + co * along - si * across; };
    auto at = [&](float along, float across) { return Point(fast_iroundf(x_at(along, across)), fast_iroundf(y_at(along, across))); };

    Geometry g;
    const float r = _gauge._radius - 6;
    g.value = fast_iroundf(_wind.getVal() * _gauge._unit_fac);
    g.text_width = _cwidth * count_digits(g.value);
    g.text = at(-r * 1.125f, 0);
    g.text.x -= g.text_width / 2;
    const float end = r * 1.25f;
    if (_live) {
        const float tip_end = _gauge._radius + 16;
        const float len = r * 0.55f - 2.f;
        const float base = tip_end - len;
        const float half = 10.f;
        const float along[3] = {base, base, tip_end};
        const float across[3] = {half, -half, 0};
        for (int i = 0; i < 3; i++) {
            g.live_x[i] = x_at(along[i], across[i]);
            g.live_y[i] = y_at(along[i], across[i]);
            g.tip[i] = at(along[i], across[i]);
        }
    }
    else {
        g.tip[0] = at(r, 1.f);
        g.tip[1] = at(end, 1.f);
        g.tip[2] = at(end, -1.f);
        g.tip[3] = at(r, -1.f);
    }
    return g;
}

BoundingBox WindIndicator::textBox(const Geometry &g) const
{
    return BoundingBox(Point(g.text.x - 1, g.text.y - _cheight / 2 - 1), Point(g.text_width + 2, _cheight + 2));
}

BoundingBox WindIndicator::tipBox(const Geometry &g) const
{
    BoundingBox tip(g.tip[0], Point());
    tip.add(g.tip + 1, _live ? 2 : 3);
    tip.enlarge(2);
    tip.size += 1;
    return tip;
}

void WindIndicator::paint(const BoundingBox &area) const
{
    if (!_wind.isValid()) {
        return;
    }
    const Geometry g = geometry();

    // a number at where the wind is coming from, on a dark plate to stay readable over the thermal assist
    const BoundingBox text = textBox(g);
    if (text.intersects(area)) {
        Lcd.setColor(COLOR_BLACK);
        Lcd.fillRoundRectAA(text.origin.x - .5f, text.origin.y - .5f, text.right() - .5f, text.bottom() - .5f, 3.5f);
    }
    setWindColor();
    if (text.intersects(area)) {
        char buf[8];
        sprintf(buf, "%d", g.value);
        Lcd.setFont(Font::Sans20);
        Lcd.setTextAlign(TextAlign::Center);
        Lcd.drawText(g.text.x, g.text.y, buf);
        Lcd.setTextAlign(TextAlign::Bottom);
    }
    if (!tipBox(g).intersects(area)) {
        return;
    }

    // a tip in direction the wind is blowing (180° other direction)
    if (_live) {
        // black along the slanted sides only, the base edge stays bare
        static constexpr float outline[3] = {0.f, OUTLINE, OUTLINE};
        Lcd.setColor(COLOR_BLACK);
        Lcd.fillPolygonAA(g.live_x, g.live_y, 3);
        setWindColor();
        Lcd.fillPolygonAA(g.live_x, g.live_y, 3, outline);
    } else {
        const Point *t = g.tip;
        Lcd.fillPolygon({t[0], t[1], t[2], t[3]});
    }
}

void WindIndicator::setWindColor() const
{
    if (_wind.isDegraded()) {
        Lcd.setColor(COLOR_LGREY);
    } else {
        Lcd.setColor(_color);
    }
}
