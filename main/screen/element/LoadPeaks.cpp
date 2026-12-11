#include "LoadPeaks.h"

#include "Colors.h"
#include "AdaptUGC.h"
#include "Atmosphere.h"
#include "math/Floats.h"
#include "setup/SetupNG.h"

#include <cstdio>

extern AdaptUGC *MYUCG;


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
    MYUCG->setPrintPos(_ref.x - MYUCG->getStrWidth(text), y);
    MYUCG->print(text);
}

void LoadPeaks::paint(const BoundingBox &area) const
{
    MYUCG->setFont(ucg_font_fub11_hr);
    if ( titleBox().intersects(area) ) {
        MYUCG->setColor( COLOR_HEADER );
        MYUCG->setPrintPos(20,20);
        MYUCG->print("G-Force");
    }
    MYUCG->setColor( COLOR_HEADER_LIGHT );
    if ( lineBox(_g_y).intersects(area) ) {
        printRight("Peak G-Loads", _g_y);
    }
    if ( lineBox(_ias_y).intersects(area) ) {
        printRight("Peak IAS", _ias_y);
    }

    char buf[60];
    MYUCG->setFont(ucg_font_fub14_hr, true);
    if ( lineBox(_g_y + 24).intersects(area) ) {
        if ( _gmax < gload_pos_limit.get() && _gmin > gload_neg_limit.get() ) {
            MYUCG->setColor( COLOR_LGREY );
        }
        else {
            MYUCG->setColor( COLOR_RED );
        }
        snprintf( buf, sizeof(buf), "%+1.1f / %+1.1f g", _gmax, _gmin );
        printRight(buf, _g_y + 24);
    }
    if ( lineBox(_ias_y + 24).intersects(area) ) {
        if ( _ias_max < v_max.get() ) {
            MYUCG->setColor( COLOR_LGREY );
        }
        else {
            MYUCG->setColor( COLOR_RED );
        }
        snprintf( buf, sizeof(buf), "%3d %s", fast_iroundf_positive(SpeedUnit->apply(_ias_max)), SpeedUnit->getName() );
        printRight(buf, _ias_y + 24);
    }
}
