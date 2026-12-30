#include "LoadPeaks.h"

#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "math/Floats.h"
#include "math/Units.h"
#include "setup/SetupNG.h"
#include "core/GLoadTracker.h"

#include <cstdio>


LoadPeaks::LoadPeaks(int16_t right, int16_t g_y, int16_t ias_y) :
    ScreenElement(right, 0),
    _g_y(g_y),
    _ias_y(ias_y)
{
    _bbox = titleBox().unite(lineBox(g_y)).unite(lineBox(ias_y + 24));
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
        printRight("Flight Peaks", _g_y);
    }
    if ( lineBox(_ias_y).intersects(area) ) {
        printRight("TAS at Peaks", _ias_y);
    }

    char buf[60];
    Lcd.setFont(Font::Sans20);
    Lcd.setColor(COLOR_BLUE);
    if ( lineBox(_g_y + 24).intersects(area) ) {
        snprintf( buf, sizeof(buf), "%+1.1f / %+1.1f g", _gmax, _gmin );
        printRight(buf, _g_y + 24);
    }
    if ( lineBox(_ias_y + 24).intersects(area) ) {
        snprintf( buf, sizeof(buf), "%3d / %3d %s", fast_iroundf_positive(SpeedUnit->apply(_tas_max)),
            fast_iroundf_positive(SpeedUnit->apply(_tas_min)), SpeedUnit->getName() );
        printRight(buf, _ias_y + 24);
    }
}

void LoadPeaks::update(uint32_t tick)
{
    const GLoadTracker::Peak hi = gLoad.flightMax(), lo = gLoad.flightMin();
    if ( hi.g != _gmax || lo.g != _gmin ) {
        damage(lineBox(_g_y + 24));
    }
    if ( hi.tas != _tas_max || lo.tas != _tas_min ) {
        damage(lineBox(_ias_y + 24));
    }
    _gmax = hi.g;
    _gmin = lo.g;
    _tas_max = hi.tas;
    _tas_min = lo.tas;
}
