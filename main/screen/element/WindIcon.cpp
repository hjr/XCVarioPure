/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "WindIcon.h"

#include "Colors.h"
#include "Atmosphere.h"
#include "AdaptUGC.h"
#include "sensor/gps/GpsVSensor.h"
#include "setup/SetupNG.h"
#include "logdefnone.h"

#include <cstdio>

extern AdaptUGC *MYUCG;

WindIcon::WindIcon(int16_t cx, int16_t cy, int16_t radius) :
    ScreenElement(cx, cy),
    _radius(radius)
{
    // template scale geometry to the radius
    float scale = (float)radius / 50.f;
    // The north wind arrow
    _arrow[0] = Point(0, 45 * scale); // Tipp
    _arrow[1] = Point(0, -10 * scale); // Fin center
    _arrow[2] = Point(-30 * scale, -35 * scale); // Fin left
    _arrow[3] = Point(+30 * scale, -35 * scale); // Fin right
    _bbox = iconBox().unite(textBox()).unite(headBox());
}

BoundingBox WindIcon::iconBox() const
{
    const Point c = iconCenter();
    return BoundingBox::around(c, _radius + 1);
}

BoundingBox WindIcon::headBox() const
{
    return BoundingBox(_ref.x - _radius - 35, _ref.y - 2 * _radius - 17, 66, 18);
}

// direction [°], northwind as 0°; strength [any]
void WindIcon::draw(WindData w)
{
    bool headref = wind_reference.get() == static_cast<int>(WindReference::WR_HEADING);
    int wdir_deg2 = w.getDeg2(); // new wind direction in 0..719°
    if ( headref && heading_tru.getValid() ) {
        rad_t heading = heading_tru.get();
        ESP_LOGI(FNAME, "heading %.1f", Units::rad_to_deg(heading));
        wdir_deg2 = w.relToHeading(heading);
    }
    if ( ! w.isValid() ) {
        wdir_deg2 = 360; // if invalid, point north
    }
    bool dir_changed = wdir_deg2 != _wdir_deg2 || headref != _headref;
    bool changed = w != _wind;

    if ( !changed && !dir_changed ) {
        return;
    }
    if ( dir_changed ) {
        damage(iconBox());
        damage(headBox());
    }
    if ( changed ) {
        damage(textBox());
        damage(headBox());
    }
    _wind = w;
    _wdir_deg2 = wdir_deg2;
    _headref = headref;
}

void WindIcon::paint(const BoundingBox &area) const
{
    if ( iconBox().intersects(area) ) {
        drawIcon(_wdir_deg2);
    }
    if ( headBox().intersects(area) ) {
        if ( _headref ) {
            drawDirection();
        }
        else {
            drawStatic();
        }
    }
    if ( !textBox().intersects(area) ) {
        return;
    }

    // put the wind strength behind
    int wstrength = fast_iroundf(SpeedUnit->apply(_wind.getVal()));
    MYUCG->setColor(COLOR_WGREY);
    MYUCG->setFont(ucg_font_fub20_hn, true);
    char s[16] = {"--"};
    if (_wind.isValid()) {
        snprintf(s, sizeof(s), "%2d", wstrength);
    }
    MYUCG->setPrintPos(_ref.x, _ref.y + 3);
    MYUCG->print(s);
    int16_t str_width = MYUCG->getStrWidth(s);
    MYUCG->setPrintPos(_ref.x + str_width, _ref.y);
    MYUCG->setFont(ucg_font_fub11_hr);
    MYUCG->setColor( COLOR_HEADER );
    MYUCG->print(SpeedUnit->getName());
}

// 0° reference on top of the icon
void WindIcon::drawIcon(int16_t deg2) const
{
    Point center = iconCenter();
    MYUCG->setColor(COLOR_MARINE);
    MYUCG->drawDisc(center.x, center.y, _radius, UCG_DRAW_ALL);

    // an arrow tip in direction the wind is blowing (180° other direction)
    Point tmp[4];
    Point::rotate(_arrow, 4, deg2, tmp);
    // shift to gauge center
    for (int i = 0; i < 4; i++) {
        tmp[i] += center;
    }
    MYUCG->setColor(COLOR_WHITE);
    // the halves overlap at their common edge 0-1, so it shows no seam
    static constexpr float first[3] = {-.5f, 0.f, 0.f};
    static constexpr float second[3] = {0.f, 0.f, -.5f};
    MYUCG->fillTriangleAA(tmp[0].x, tmp[0].y, tmp[1].x, tmp[1].y, tmp[2].x, tmp[2].y, first);
    MYUCG->fillTriangleAA(tmp[0].x, tmp[0].y, tmp[3].x, tmp[3].y, tmp[1].x, tmp[1].y, second);
}

void WindIcon::drawStatic() const
{
    if ( wind_reference.get() == static_cast<int>(WindReference::WR_NORTH)) {
        MYUCG->setFont(ucg_font_fub11_hr);
        MYUCG->setColor( COLOR_HEADER );
        MYUCG->setPrintPos(_ref.x - _radius - MYUCG->getCharWidth('N')/2 - 2, _ref.y - 2 * _radius - 1);
        MYUCG->print("N");
    }
}

void WindIcon::drawDirection() const
{
    MYUCG->setFont(ucg_font_fub11_hr, true);
    MYUCG->setColor(COLOR_WGREY);
    char s[16] = {"---"};
    if ( _wind.isValid() ) {
       sprintf(s, "%03d'", _wind.getDeg());
    }
    MYUCG->setPrintPos(_ref.x - _radius - MYUCG->getStrWidth(s)/2 - 2, _ref.y - 2 * _radius - 1);
    MYUCG->print(s);
}
