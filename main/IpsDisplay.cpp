/*
 * IpsDisplay.cpp
 *
 *  Created on: Oct 7, 2019
 *      Author: iltis
 *
 */

#include "IpsDisplay.h"

#include "screen/element/MultiGauge.h"
#include "screen/element/PolarGauge.h"
#include "screen/element/WindIndicator.h"
#include "screen/element/WindIcon.h"
#include "screen/element/McCready.h"
#include "screen/element/Temperature.h"
#include "screen/element/S2FBar.h"
#include "screen/element/Battery.h"
#include "screen/element/Altimeter.h"
#include "screen/element/CruiseStatus.h"
#include "screen/element/FlapsBox.h"
#include "screen/element/Connection.h"
#include "screen/element/ThermalAssist.h"
#include "screen/element/LoadPeaks.h"
#include "screen/MessageBox.h"
#include "screen/Compositor.h"

#include "sensor/imu/Accelerometer.h"
#include "sensor/VarioFilter.h"
#include "math/Trigonometry.h"
#include "math/Floats.h"
#include "math/Quaternion.h"
#include "math/vector_3d_fwd.h"
#include "math/Units.h"
#include "Atmosphere.h"
#include "Flap.h"
#include "S2F.h"
#include "Flarm.h"
#include "setup/CruiseMode.h"
#include "wind/Wind.h"
#include "driver/time/AliveMonitor.h"
#include "setup/SetupNG.h"
#include "AdaptUGC.h"
#include "Colors.h"
#include "Skins.h"
#include "sensor.h"
#include "logdefnone.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <algorithm>

////////////////////////////
// types


// local variables
int screens_init = INIT_DISPLAY_NULL;

int   IpsDisplay::tick = 0;


// Vario gauges
PolarGauge* IpsDisplay::MAINgauge = nullptr;
PolarGauge* IpsDisplay::WNDgauge = nullptr;
WindIcon*  IpsDisplay::WNDicon = nullptr;
McCready*   IpsDisplay::MCgauge = nullptr;
S2FBar*     IpsDisplay::S2FBARgauge = nullptr;
Battery*    IpsDisplay::BATgauge = nullptr;
Altimeter*	IpsDisplay::ALTgauge = nullptr;
MultiGauge*	IpsDisplay::TOPgauge = nullptr;
CruiseStatus* IpsDisplay::VCSTATgauge = nullptr;
FlapsBox*   IpsDisplay::FLAPSgauge = nullptr;
Temperature* IpsDisplay::OATgauge = nullptr;
Connection* IpsDisplay::CONNgauge = nullptr;
LoadPeaks*  IpsDisplay::LOADpeaks = nullptr;
Compositor* IpsDisplay::compositor = nullptr;

int16_t DISPLAY_H;
int16_t DISPLAY_W;

IpsDisplay *Display = nullptr;

static int16_t AMIDY;
static int16_t AMIDX;
static int16_t AVGOFFX;
static int16_t UPPERXPOS;
static int16_t UPPERYPOS;
static int16_t LOWERYPOS;
constexpr const float OPT_Y_IN = 0.217f;

static int16_t INNER_RIGHT_ALIGN;
static int16_t LOAD_MPG_POS;
static int16_t LOAD_MIAS_POS;

AdaptUGC *IpsDisplay::ucg = 0;

static union {
    struct {
        uint8_t qnh_dirty          : 1;
        uint8_t mode_dirty         : 1;
        uint8_t flp_speed_msg_shown : 1;
    };
    uint8_t packed;
} flags = {};


////////////////////////////
// Geometry helpers

// NED to NAV frame with Z axes up
Point centralProjection(const vector_f &obj, float focus) {
    // camera model: pinhole camera at origin, looking along X axis, display plane at focus distance
    focus *= fast_signf(obj.x); // mirror objects behind the plane
    // project to display plane
    if ( std::abs(obj.x) < 1e-4f ) {
        // avoid division by zero
        return Point( -10000, -10000 );
    }
    focus /= obj.x;
    return Point(fast_iroundf(focus * obj.y), fast_iroundf(focus * -obj.z));
}

// Hesse horizon line parameters in the gliders Y/Z plane
// quaternion q is attitude in NED frame,
// bool respect_mbox limits the line to the area above the message box if true
// Setup line through the center of the display frame in pixel coordinates
// The line result is directly in display coordinates with x to the right and y down,
// and d is the signed distance of the line to the center of the display
Horizon::Horizon(const Quaternion &q, bool respect_mbox) { //, int16_t cx, int16_t cy) {
    const int16_t display_h = (respect_mbox ? (DISPLAY_H - MBOX->getBoxHeight()) : DISPLAY_H);
            // normal vector of the plane
    vector_f up = q.rotate(vector_f(0, 0, -1)); // Earth-Up into body frame
    float d = std::clamp(-up.x, -0.7f, 0.7f) * 100; // projection scale to visible range
    d += up.y * DISPLAY_W/2 + up.z * display_h/2; // offset to the middle of the screen
    static_cast<Line&>(*this) = Line(up.y, up.z, d);
}
Point Horizon::mapToHorizon(Point obj) const
{
    Point ret(DISPLAY_W/2, DISPLAY_H/2);
    float dist = _nx * ret.x + _ny * ret.y - _d; // Project screen reference
    // mapped to horizon line coordinates (P = Horizon_Mid + u·t + v·n)
    ret.x = ret.x - dist * _nx + obj.x * -_ny + obj.y * _nx;
    ret.y = ret.y - dist * _ny + obj.x * _nx + obj.y * _ny;
    return ret;
}

// limit target mapping to screen area, 
// returns a point on the screen border if the target is outside
Point Horizon::limitToScreen(Point p, bool respect_mbox) const
{
    // check p against boundaries
    // pull in some extra pixles from the screen border
    constexpr int16_t BORDER = 7;
    const int16_t display_h = (respect_mbox ? (DISPLAY_H - MBOX->getBoxHeight()) : DISPLAY_H);
    if (p.x >= BORDER && p.x < DISPLAY_W-BORDER && p.y >= BORDER && p.y < display_h-BORDER) {
        return p;
    }

    // project screen reference
    float dist = _nx * DISPLAY_W/2 + _ny * display_h/2 - _d;
    const int16_t cx = std::clamp(DISPLAY_W/2 - fast_iroundf(dist * _nx), 0, DISPLAY_W-1);
    const int16_t cy = std::clamp(display_h/2 - fast_iroundf(dist * _ny), 0, display_h-1);

    // direction vector from center to point
    int16_t dx = p.x - cx;
    int16_t dy = p.y - cy;


    // find intersection with screen border and chop scale
    float t_min = 1.f;
    if ( p.x < BORDER ) {
        float t = (float)(BORDER-cx) / dx;
        if (t < t_min) t_min = t;
    }
    else if ( p.x >= (DISPLAY_W-BORDER) ) {
        float t = (float)(DISPLAY_W-BORDER-1 - cx) / dx;
        if (t < t_min) t_min = t;
    }
    else if ( p.y < BORDER ) {
        float t = (float)(BORDER-cy) / dy;
        if (t < t_min) t_min = t;
    }
    else if ( p.y >= (display_h-BORDER) ) {
        float t = (float)(display_h-BORDER-1 - cy) / dy;
        if (t < t_min) t_min = t;
    }

    // Compute intersection
    return Point(cx + t_min * dx, cy + t_min * dy);
}

static void initRefs()
{
	AVGOFFX = gflags.isPro ? -5-38 : -8;
    UPPERYPOS = OPT_Y_IN * DISPLAY_H + 16;
    LOWERYPOS = (1. - OPT_Y_IN) * DISPLAY_H + 16;
	INNER_RIGHT_ALIGN = DISPLAY_W - 40;
    UPPERXPOS = INNER_RIGHT_ALIGN;
	LOAD_MPG_POS = DISPLAY_H*0.33;
	LOAD_MIAS_POS = DISPLAY_H*0.63;

	// grab screen layout
	AMIDX = gflags.isPro ? (DISPLAY_W/2 + 30) : (DISPLAY_W/2 + 20);
	AMIDY = (DISPLAY_H)/2 - (gflags.isPro ? 0 : 2);
	if ( display_orientation.get() == DISPLAY_NINETY ) {
		AMIDX = DISPLAY_W/2 - 46;
		AVGOFFX = -2;
	}
    else if ( !gflags.isPro ) {
        INNER_RIGHT_ALIGN = 78;
        UPPERXPOS = 60;
        UPPERYPOS = 32;
        LOWERYPOS = DISPLAY_H - 1;
    }
}

// the wind gauge shows a live (instant) wind, only the external one
static bool instantWindShown()
{
    return wind_enable.get() == WA_EXTERNAL;
}

class UgcCanvas : public Canvas
{
public:
    bool begin(const BoundingBox &tile) override {
        IpsDisplay::ucg->setColor(1, COLOR_BLACK);
        return IpsDisplay::ucg->startBuffering(tile.origin.x, tile.origin.y, tile.size.x, tile.size.y);
    }
    void end() override {
        IpsDisplay::ucg->finishBuffering();
    }
};
static UgcCanvas ugc_canvas;

////////////////////////////
// IpsDisplay implementation
IpsDisplay::IpsDisplay( AdaptUGC *aucg ) {
	ucg = aucg;
	tick = 0;
    DISPLAY_W = ucg->getDisplayWidth();
    DISPLAY_H = ucg->getDisplayHeight();
    compositor = new Compositor(ugc_canvas, BoundingBox(0, 0, DISPLAY_W, DISPLAY_H), IpsCanvas::TILE_PIXELS);

    setGlobalColors();
    initRefs();
}

IpsDisplay::~IpsDisplay() {
    // never gets deleted, save the flash memory
    // if (MAINgauge) {
    //     delete MAINgauge;
    //     MAINgauge = nullptr;
    // }
    // if (WNDgauge) {
    //     delete WNDgauge;
    //     WNDgauge = nullptr;
    // }
    // if (MCgauge) {
    //     delete MCgauge;
    //     MCgauge = nullptr;
    // }
    // if (OATgauge) {
    //     delete OATgauge;
    //     OATgauge = nullptr;
    // }
    // if (CONNgauge) {
    //     delete CONNgauge;
    //     CONNgauge = nullptr;
    // }
    // if (S2FBARgauge) {
    //     delete S2FBARgauge;
    //     S2FBARgauge = nullptr;
    // }
    // if (BATgauge) {
    //     delete BATgauge;
    //     BATgauge = nullptr;
    // }
    // if (ALTgauge) {
    //     delete ALTgauge;
    //     ALTgauge = nullptr;
    // }
    // if (TOPgauge) {
    //     delete TOPgauge;
    //     TOPgauge = nullptr;
    // }
    // if (VCSTATgauge) {
    //     delete VCSTATgauge;
    //     VCSTATgauge = nullptr;
    // }
    // if (FLAPSgauge) {
    //     delete FLAPSgauge;
    //     FLAPSgauge = nullptr;
    // }
}

void IpsDisplay::writeText( int line, const char *text )
{
	ucg->setFont(ucg_font_fub14_hr, true );
	ucg->setPrintPos( 1, 26*line );
	ucg->setColor(COLOR_WHITE);
	ucg->print(text);
}

void IpsDisplay::writeText( int line, std::string &text ){
	ucg->setFont(ucg_font_fub14_hr, true );
	ucg->setPrintPos( 1, 26*line );
	ucg->setColor(COLOR_WHITE);
	ucg->print(text.c_str());
}


void IpsDisplay::clear(){
	// ESP_LOGI(FNAME,"display clear()");
	compositor->clear();
	ucg->setColor( COLOR_BLACK );
	ucg->drawBox( 0,0,DISPLAY_W,DISPLAY_H );
	screens_init = INIT_DISPLAY_NULL;
}

// another screen takes over the display
void IpsDisplay::releaseScreen()
{
    if ( ! compositor->isEmpty() ) {
        compositor->clear();
        screens_init &= ~(INIT_DISPLAY_RETRO | INIT_DISPLAY_GLOAD);
    }
}

void IpsDisplay::setupDisplay() {
    ucg->begin();
    setGlobalColors();
	ucg->setColor(1, COLOR_BLACK );
	ucg->setColor(0, COLOR_WHITE );
	clear();
	ucg->setFont(ucg_font_fub11_tr);
}

void IpsDisplay::setGlobalColors() {
    skin_apply(color_scheme.get());
}

void IpsDisplay::initDisplay() {
    // ESP_LOGI(FNAME,"IpsDisplay::initDisplay()");
    clear();

    if (!MAINgauge) {
        int16_t scale_geometry = gflags.isPro ? 90 : 128;
        MAINgauge = new PolarGauge(AMIDX, AMIDY, scale_geometry, 
                        DISPLAY_H/2 - ((display_orientation.get() == DISPLAY_NINETY) ? 20 : 35), 
                        gflags.isPro ? PolarGauge::XCVPRO : PolarGauge::PURE);
    }
    MAINgauge->setFlavor( PolarGauge::PURE );
    MAINgauge->setFigOffset(AVGOFFX, 0);
    MAINgauge->setFigExtras(true);
    MAINgauge->setUnit(VarioUnit->scale);
    MAINgauge->setRange(scale_range.get(), 0.f, log_scale.get());
    if (vario_mc_gauge.get() ) {
        if (!S2FBARgauge) {
            S2FBARgauge = new S2FBar(DISPLAY_W - 15, AMIDY - 54, 28, 8);
        }
    }
    else {
        if ( S2FBARgauge) {
            delete S2FBARgauge;
            S2FBARgauge = nullptr;
        }
    }
    if (vario_mc_gauge.get() && gflags.isPro) {
        if (!MCgauge) {
            MCgauge = new McCready(40, DISPLAY_H + 2);
        }
    }
    else {
        if ( MCgauge ) {
            delete MCgauge;
            MCgauge = nullptr;
        }
    }
    if ( !OATgauge ) {
        // OATgauge = new Temperature(58, 32);
    }
    if ( !CONNgauge ) {
        // CONNgauge = new Connection(DISPLAY_W-25, 24, display_orientation.get() == DISPLAY_NINETY);
    }
    if (battery_display.get() ) {
        if (!BATgauge) {
            BATgauge = new Battery(DISPLAY_W - ((display_orientation.get() == DISPLAY_NINETY) ? 70 : 24), DISPLAY_H);
        }
    }
    else {
        if ( BATgauge ) {
            delete BATgauge;
            BATgauge = nullptr;
        }
    }
    if ( !VCSTATgauge && gflags.isPro ) {
        // VCSTATgauge = new CruiseStatus(INNER_RIGHT_ALIGN - 6, 22);
    }
    if ( FLAP && flapbox_enable.get() ) {
        if (!FLAPSgauge) {
            FLAPSgauge = new FlapsBox(FLAP, DISPLAY_W - 29, AMIDY + ((display_orientation.get() == DISPLAY_NINETY) ? 0 : S2FBARgauge ? 20 : 0), true);
        }
    }
    else {
        if ( FLAPSgauge ) {
            delete FLAPSgauge;
            FLAPSgauge = nullptr;
        }
    }

    ucg->setFontPosBottom();

    if (!WNDgauge) {
        // create it always, because also the center aid is using it
        WNDgauge = new PolarGauge(AMIDX + AVGOFFX, AMIDY, 360, 
            (display_orientation.get() == DISPLAY_NINETY) ? 56 : 58, PolarGauge::COMPASS);
    }
    WNDgauge->enableWindIndicator(false /*wind_enable.get() > WA_OFF*/, wind_enable.get() == WA_EXTERNAL);
    WNDgauge->setUnit(SpeedUnit->scale);

    if (thermal_assist.get()) {
        ThermalAssist::create(*WNDgauge);
    } else {
        ThermalAssist::remove();
    }

    if (VCSTATgauge) {
        VCSTATgauge->useSymbol(true);
    }
    if (MCgauge) {
        MCgauge->setLarge(display_orientation.get() != DISPLAY_NINETY);
    }
    if ( OATgauge ) {
        OATgauge->setLarge(display_orientation.get() != DISPLAY_NINETY);
    }


    if (vario_lower_gauge.get() == MultiGauge::GAUGE_ALTIMETER) {
        if (!ALTgauge) {
            ALTgauge = new Altimeter(INNER_RIGHT_ALIGN, LOWERYPOS, gflags.isPro || display_orientation.get() == DISPLAY_NINETY);
        }
    } else {
        if (ALTgauge) {
            delete ALTgauge;
            ALTgauge = nullptr;
        }
    }
    if (vario_lower_gauge.get() == MultiGauge::GAUGE_WIND) {
        if (!WNDicon) {
            WNDicon = new WindIcon(INNER_RIGHT_ALIGN - 39, LOWERYPOS, 18);
        }
    } else {
        if (WNDicon) {
            delete WNDicon;
            WNDicon = nullptr;
        }
    }
    if (vario_upper_gauge.get()) {
        if (!TOPgauge) {  // except wind and altimeter, we need less space for max 3 digit numbers here
            TOPgauge = new MultiGauge(UPPERXPOS, UPPERYPOS, (MultiGauge::MultiDisplay)vario_upper_gauge.get(), 
            gflags.isPro || display_orientation.get() == DISPLAY_NINETY);
        }
        TOPgauge->setDisplay((MultiGauge::MultiDisplay)(vario_upper_gauge.get()));
    } else {
        if (TOPgauge) {
            delete TOPgauge;
            TOPgauge = nullptr;
        }
    }
    if (S2FBARgauge) {
        if (display_orientation.get() == DISPLAY_NINETY) {
            S2FBARgauge->setRef(DISPLAY_W - 74, AMIDY);
            S2FBARgauge->setWidth(36);
        } else {
            if (FLAPSgauge) {
                S2FBARgauge->setRef(DISPLAY_W - 15, AMIDY - 54);
                S2FBARgauge->setWidth(28);
            } else {
                S2FBARgauge->setRef(DISPLAY_W - 17, AMIDY);
                S2FBARgauge->setWidth(28);
            }
        }
    }
    if (VCSTATgauge) {
        if (display_orientation.get() == DISPLAY_NINETY) {
            VCSTATgauge->setRef(INNER_RIGHT_ALIGN + 6, AMIDY - 12);
        } else {
            VCSTATgauge->setRef(INNER_RIGHT_ALIGN - 6, 22);
        }
    }
    if (FLAPSgauge) {
        if (display_orientation.get() == DISPLAY_NINETY) {
        } else {
            FLAPSgauge->setRef(DISPLAY_W - 29, AMIDY + (S2FBARgauge ? 20 : 0));
        }
    }

    MAINgauge->updateFigureLabel();
    redrawValues();

    MAINgauge->registerScale(*compositor);
    WNDgauge->registerScale(*compositor);
    if (thrmAssist) {
        compositor->add(thrmAssist);
    }
    WNDgauge->registerIndicators(*compositor);
    ScreenElement *flat[] = { S2FBARgauge, FLAPSgauge, MCgauge, BATgauge, ALTgauge, WNDicon, TOPgauge };
    for (ScreenElement *e : flat) {
        if (e) {
            compositor->add(e);
        }
    }
    MAINgauge->registerIndicators(*compositor);
    compositor->add(MBOX);
    compositor->invalidateAll();
}

void IpsDisplay::redrawValues()
{
    // ESP_LOGI(FNAME,"IpsDisplay::redrawValues()");
    if (MCgauge) {
        MCgauge->forceRedraw();
    }
    if ( OATgauge ) {
        OATgauge->forceRedraw();
    }
    if ( CONNgauge ) {
        CONNgauge->forceRedraw();
    }
    if ( BATgauge ) {
        BATgauge->forceRedraw();
    }
    if (ALTgauge) {
        ALTgauge->forceRedraw();
    }
    if (TOPgauge) {
        TOPgauge->forceRedraw();
    }
    if (S2FBARgauge) {
        S2FBARgauge->forceRedraw();
        flags.mode_dirty = true;
    }

    if ( FLAPSgauge ) {
        FLAPSgauge->forceRedraw();
    }
    if (WNDicon) {
        WNDicon->forceRedraw();
    }
    tick = 0; // enforce progressive elements
}

void IpsDisplay::setCruiseChanged()
{
    flags.mode_dirty = true;
}
void IpsDisplay::setQnhChanged() {
    flags.qnh_dirty = true;
}


//////////////////////////////////////////////
// The load display

void IpsDisplay::initLoadDisplay(){
	clear();
	ESP_LOGI(FNAME,"initLoadDisplay()");
	int max_gscale = gload_pos_limit.get() + 2;
	if ( ! MAINgauge ) { // shared with
        int16_t scale_geometry = gflags.isPro ? 90 : 128;
		MAINgauge = new PolarGauge(AMIDX, AMIDY, scale_geometry, 
            DISPLAY_H/2 - ((display_orientation.get() == DISPLAY_NINETY) ? 20 : 35), 
            PolarGauge::GLOAD);
	}
    MAINgauge->setFlavor( PolarGauge::GLOAD );
	MAINgauge->setFigOffset(AVGOFFX, 0);
    MAINgauge->setFigExtras(false);
	MAINgauge->setUnit(1.);
	MAINgauge->setRange(max_gscale, 1.f, false);
    if ( ! LOADpeaks ) {
        LOADpeaks = new LoadPeaks(DISPLAY_W-10, LOAD_MPG_POS, LOAD_MIAS_POS);
    }

    MAINgauge->registerScale(*compositor);
    compositor->add(LOADpeaks);
    MAINgauge->registerIndicators(*compositor);
    compositor->add(MBOX);
    compositor->invalidateAll();
	ESP_LOGI(FNAME,"initLoadDisplay end");
}


void IpsDisplay::drawLoadDisplay( float loadFactor ){
	// ESP_LOGI(FNAME,"drawLoadDisplay %1.1f tick: %d", loadFactor, tick );
	tick++;

	if( !(screens_init & INIT_DISPLAY_GLOAD) ){
		initLoadDisplay();
		screens_init |= INIT_DISPLAY_GLOAD;
	}
	// draw G pointer
	MAINgauge->drawIndicator( loadFactor );

	// G load digital
	if( !(tick%3) ) {
		MAINgauge->drawFigure(loadFactor);
	}

	// Min/Max values
	LOADpeaks->set(gload_pos_max.get(), gload_neg_max.get(), airspeed_max.get());

	compositor->flush();
}


// max. 10 Hz update rate for the display
void IpsDisplay::drawDisplay(){
	if( !(screens_init & INIT_DISPLAY_RETRO) ){
		initDisplay();
		screens_init |= INIT_DISPLAY_RETRO;
	}

    if ( flags.qnh_dirty ) {
        flags.qnh_dirty = false;
        if ( ALTgauge ) {
            ALTgauge->forceRedraw();
        }
    }
    const bool mode_changed = flags.mode_dirty;
    if ( mode_changed ) {
        flags.mode_dirty = false;
        MAINgauge->updateFigureLabel();
        if ( S2FBARgauge ) {
            S2FBARgauge->forceRedraw();
        }
        if (VCSTATgauge) {
            VCSTATgauge->draw();
        }
    }

    if ( tick == 0 && TOPgauge ) {
        // show progressive elements
        TOPgauge->showMode(true);
    }
	tick++;

    // average Climb
    if (!(tick % 2)) {
        MAINgauge->drawFigure(varioSensor->getAvgVario());
    }

    // S2F bar
    if ( (!(tick % 11) || mode_changed) && S2FBARgauge ) {
        // static float s=0; // check the bar code
        // s2fd = sin(s) * 42.;
        // s+=0.04;
        S2FBARgauge->draw(Speed2Fly.getDelta(), CRMOD.getCMode());
    }

    // MC val
    if (MCgauge && !(tick % 5)) {
        MCgauge->draw(MC.get());
    }

    // Bluetooth etc
    if (!(tick % 12)) {
        if ( CONNgauge ) {
            CONNgauge->draw();
        }
    }

    // Upper gauge
    if (vario_upper_gauge.get() && !(tick % 3)) {
        TOPgauge->draw();
    }

    // Altitude
    if (ALTgauge) {
        ALTgauge->draw(altitude.get());
    }

    // Wind & center aid, the center aid replaces the compass rose while circling
    const bool assist = thrmAssist && !CRMOD.getCMode();
    if (thrmAssist) {
        thrmAssist->setVisible(assist);
    }
    WNDgauge->setVisible(instantWindShown() && !assist);
    if (!(tick % 5)) {
        if (assist) {
            thrmAssist->update();
        }

        WindData swind, iwind;
        if (wind_enable.get() & WA_BOTH) {
            if (synoptic_wind.getValid()) {
                swind = static_cast<WindData>(synoptic_wind.get());
            }
            if (inst_wind.getValid()) {
                iwind = static_cast<WindData>(inst_wind.get());
            }
        } else {
            iwind.raw = ext_inst_wind.get();
            swind.raw = ext_syn_wind.get();
        }
        if (instantWindShown()) {
            // static int idir=0;
            // static int ival=5;
            // the wind simulator to check the wind indicator
            // idir = (idir + (rand()%5))%360; //  a"-" triggers the disc bug"
            // idir++;
            // ival = (ival+(rand()%5))%360;

            // WindData swind(Units::deg_to_rad(idir), (mps_t)(fast_sin_idx(idir*1.5)+1)/2*60.f/3.6f - 1);
            // iwind = WindData(Units::deg_to_rad(idir), (mps_t)ival/3.6);

            ESP_LOGI(FNAME, "draw wind swind: %d@%.1f cwind: %d@%.1f", swind.getDeg(), Units::mps_to_kmh(swind.getVal()), 
                iwind.getDeg(), Units::mps_to_kmh(iwind.getVal()));
            WNDgauge->drawWind(swind, iwind);
        }
        if (wind_enable.get() > WA_OFF && WNDicon) {
            WNDicon->draw(swind);
        }
    }

    // Vario indicator
    MAINgauge->draw(te_vario.get());
    const bool polar_sink = gflags.isPro && CRMOD.isGross();
    MAINgauge->showPolarSink(polar_sink);
    if (polar_sink) {
        MAINgauge->drawPolarSink(varioSensor->getPolarSink());
    }

    // Battery
    if (!(tick % 15)) {
        if ( BATgauge ) {
            BATgauge->draw(battery_voltage.get());
        }
    }

    // Temperature Value
    if( !(tick%12) ) {
        if ( OATgauge ) {
            OATgauge->draw((accSensor) ? accSensor->getTempStatus() : temp_status_t::MPU_T_UNKNOWN);
        }
    }

    // WK-Indicator
    if (FLAPSgauge && !(tick % 3)) {
        // static float ias_sim = Units::kmh_to_mps(50); // check the flap code
        // static float ias_inc = 1;
        // if ( ias_sim > Units::kmh_to_mps(200) ) ias_inc = -.25;
        // if ( ias_sim < Units::kmh_to_mps(50) ) ias_inc = .25;
        // ias_sim += ias_inc;
        // ias.set(ias_sim);
        FLAPSgauge->draw(ias.get());
        // Check on flap speeds defined
        if ( FLAP->getNrPositions() == 0 && ! flags.flp_speed_msg_shown) {
            MBOX->pushMessage(2, "Pls. set flap speeds" );
            flags.flp_speed_msg_shown = true;
        }
    }

    // Medium Climb Indicator
    if (!(tick % 4)) {
        // static float s = 0; // check the diamond
        // average_climb.set(sin(s) * 2.);
        // s += 0.1;
        MAINgauge->drawAvgClimb();
    }

    if ( tick == PROGRESSIVE_TO ) {
        // remove progressive elements
        ESP_LOGI(FNAME, "clear progressive elements");
        if ( TOPgauge ) {
            TOPgauge->clearProgressive();
        }
    }

    compositor->flush();
}


