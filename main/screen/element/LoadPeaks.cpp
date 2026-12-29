#include "LoadPeaks.h"

#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "math/Floats.h"
#include "math/Units.h"
#include "setup/SetupNG.h"

#include <cstdio>


LoadPeaks::LoadPeaks(int16_t right, int16_t g_y, int16_t ias_y) :
    ScreenElement(right, 0),
    _g_y(g_y),
    _ias_y(ias_y)
{
    _bbox = titleBox().unite(lineBox(g_y)).unite(lineBox(ias_y + 24));
}

void LoadPeaks::set(float gmax, float gmin, float ias_max)
{
    if ( gmax != _gmax || gmin != _gmin ) {
        damage(lineBox(_g_y + 24));
    }
    if ( ias_max != _ias_max ) {
        damage(lineBox(_ias_y + 24));
    }
    _gmax = gmax;
    _gmin = gmin;
    _ias_max = ias_max;
}

void LoadPeaks::printRight(const char *text, int16_t y) const
{
    Lcd.drawText(_ref.x - Lcd.textWidth(text), y, text);
}

void LoadPeaks::paint(const BoundingBox &area) const
{
    Lcd.setFont(Font::Sans17);
    if ( titleBox().intersects(area) ) {
        Lcd.setColor(COLOR_HEADER);
        Lcd.drawText(20, 20, "G-Force");
    }
    Lcd.setColor(COLOR_HEADER_LIGHT);
    if ( lineBox(_g_y).intersects(area) ) {
        printRight("Peak G-Loads", _g_y);
    }
    if ( lineBox(_ias_y).intersects(area) ) {
        printRight("Peak IAS", _ias_y);
    }

    char buf[60];
    Lcd.setFont(Font::Sans20);
    if ( lineBox(_g_y + 24).intersects(area) ) {
        if ( _gmax < gload_pos_limit.get() && _gmin > gload_neg_limit.get() ) {
            Lcd.setColor(COLOR_LGREY);
        }
        else {
            Lcd.setColor(COLOR_RED);
        }
        snprintf( buf, sizeof(buf), "%+1.1f / %+1.1f g", _gmax, _gmin );
        printRight(buf, _g_y + 24);
    }
    if ( lineBox(_ias_y + 24).intersects(area) ) {
        if ( _ias_max < Units::kmh_to_mps(v_max.get()) ) {
            Lcd.setColor(COLOR_LGREY);
        }
        else {
            Lcd.setColor(COLOR_RED);
        }
        snprintf( buf, sizeof(buf), "%3d %s", fast_iroundf_positive(SpeedUnit->apply(_ias_max)), SpeedUnit->getName() );
        printRight(buf, _ias_y + 24);
    }
}

void LoadPeaks::update(uint32_t tick)
{
    set(gload_pos_max.get(), gload_neg_max.get(), airspeed_max.get());
}
