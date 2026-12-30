/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "VarioScreen.h"

#include "element/PolarGauge.h"
#include "element/WindIcon.h"
#include "element/McCready.h"
#include "element/S2FBar.h"
#include "element/Battery.h"
#include "element/Altimeter.h"
#include "element/MultiGauge.h"
#include "element/FlapsBox.h"
#include "element/ThermalAssist.h"
#include "element/LoadPeaks.h"
#include "screen/MessageBox.h"
#include "ipslib/Compositor.h"
#include "sensor/imu/Accelerometer.h"
#include "core/VarioFilter.h"
#include "core/Wind.h"
#include "setup/CruiseMode.h"
#include "setup/SetupNG.h"
#include "driver/display/Lcd.h"
#include "driver/display/Colors.h"
#include "Flap.h"
#include "core/AutoMC.h"
#include "core/GLoadTracker.h"
#include "driver/time/Clock.h"
#include "sensor.h"
#include "logdefnone.h"

#include <algorithm>
#include <cmath>

volatile bool VarioScreen::_mode_dirty = false;
volatile bool VarioScreen::_qnh_dirty = false;
volatile bool VarioScreen::_prompt_on = false;
volatile uint32_t VarioScreen::_prompt_end_ms = 0;

namespace
{

constexpr float GMETER_SCALE_MAX = 7.f; // g, with the scale centered at 1 g: -5 g at the other end

// the screen layout, from the display size, the orientation and the hardware
struct Layout {
    int16_t amidx, amidy, avgoffx, upperx, uppery, lowery, inner_right, load_mpg, load_mias;
};

Layout layout()
{
    constexpr float OPT_Y_IN = 0.217f;
    Layout l;
    l.avgoffx = gflags.isPro ? -5-38 : -8;
    l.uppery = OPT_Y_IN * DISPLAY_H + 16;
    l.lowery = (1. - OPT_Y_IN) * DISPLAY_H + 16;
    l.inner_right = DISPLAY_W - 40;
    l.upperx = l.inner_right;
    l.load_mpg = DISPLAY_H*0.33;
    l.load_mias = DISPLAY_H*0.63;
    l.amidx = gflags.isPro ? (DISPLAY_W/2 + 30) : (DISPLAY_W/2 + 20);
    l.amidy = (DISPLAY_H)/2 - (gflags.isPro ? 0 : 2);
    if ( display_orientation.get() == DISPLAY_NINETY ) {
        l.amidx = DISPLAY_W/2 - 46;
        l.avgoffx = -2;
    }
    else if ( !gflags.isPro ) {
        l.inner_right = 78;
        l.upperx = 60;
        l.uppery = 32;
        l.lowery = DISPLAY_H - 1;
    }
    return l;
}

int16_t mainRadius()
{
    return DISPLAY_H/2 - ((display_orientation.get() == DISPLAY_NINETY) ? 20 : 35);
}

// the wind gauge shows a live (instant) wind: the external one, or the internal one while it is valid
bool instantWindShown()
{
    return wind_enable.get() == WA_EXTERNAL || ((wind_enable.get() & WA_XCV) && inst_wind.getValid());
}

// the vario needle, the average climb figure (or the MC to confirm) and mark, and the polar sink
class VarioGauge final : public PolarGauge
{
public:
    using PolarGauge::PolarGauge;
    bool _mc_figure = false;
    void update(uint32_t tick) override
    {
        if ( !(tick % 2) || _mc_figure ) {
            drawFigure(_mc_figure ? MC.get() : varioSensor->getAvgVario());
        }
        draw(te_vario.get());
        const bool polar_sink = gflags.isPro && CRMOD.isGross();
        showPolarSink(polar_sink);
        if ( polar_sink ) {
            drawPolarSink(varioSensor->getPolarSink());
        }
        if ( !(tick % 4) ) {
            drawAvgClimb();
        }
    }
};

// the G load needle and figure
class LoadGauge final : public PolarGauge
{
public:
    using PolarGauge::PolarGauge;
    // the drag pointers: the flight's extremes in blue, those of the last 20 s in green over them
    void setMarks(GaugeMark *fmax, GaugeMark *fmin, GaugeMark *rmax, GaugeMark *rmin)
    {
        _mark[0] = fmax; _mark[1] = fmin; _mark[2] = rmax; _mark[3] = rmin;
    }
    void update(uint32_t tick) override
    {
        const float g = accSensor ? accSensor->getGload() : 1.f;
        drawIndicator(g);
        if ( !(tick % 3) ) {
            drawFigure(g);
        }
        if ( _mark[0] && !(tick % 5) ) {
            const float v[4] = { gLoad.flightMax().g, gLoad.flightMin().g, gLoad.recentMax().g, gLoad.recentMin().g };
            for ( int i = 0; i < 4; i++ ) {
                if ( v[i] != _shown[i] ) {
                    _shown[i] = v[i];
                    _mark[i]->set(v[i], i < 2 ? COLOR_BLUE : COLOR_GREEN);
                    _mark[i]->setVisible(true);
                }
            }
        }
    }

private:
    GaugeMark *_mark[4] = {};
    float _shown[4] = { NAN, NAN, NAN, NAN };
};

} // namespace

void VarioScreen::init()
{
    const Layout l = layout();
    const bool ninety = display_orientation.get() == DISPLAY_NINETY;

    _main = own(new VarioGauge(l.amidx, l.amidy, gflags.isPro ? 90 : 128, mainRadius(),
        gflags.isPro ? PolarGauge::XCVPRO : PolarGauge::PURE));
    _main->setFlavor( PolarGauge::PURE );
    _main->setFigOffset(l.avgoffx, 0);
    _main->setFigExtras(true);
    _main->setUnit(VarioUnit->scale);
    _main->setRange(scale_range.get(), 0.f, log_scale.get());

    S2FBar *s2f = nullptr;
    if ( vario_mc_gauge.get() ) {
        s2f = own(new S2FBar(DISPLAY_W - 15, l.amidy - 54, 28, 8));
        _s2f_bar = s2f;
    }
    McCready *mc = nullptr;
    if ( vario_mc_gauge.get() && gflags.isPro ) {
        mc = own(new McCready(40, DISPLAY_H + 2));
        mc->setLarge(!ninety);
    }
    Battery *bat = nullptr;
    if ( battery_display.get() ) {
        bat = own(new Battery(DISPLAY_W - (ninety ? 70 : 24), DISPLAY_H));
    }
    FlapsBox *flaps = nullptr;
    if ( FLAP && flapbox_enable.get() ) {
        flaps = own(new FlapsBox(FLAP, DISPLAY_W - 29, l.amidy + (ninety ? 0 : s2f ? 20 : 0), true));
    }

    Lcd.setTextAlign(TextAlign::Bottom);

    _wind = own(new PolarGauge(l.amidx + l.avgoffx, l.amidy, 360, ninety ? 56 : 58, PolarGauge::COMPASS));
    _wind->enableWindIndicator(false, wind_enable.get() == WA_EXTERNAL || (wind_enable.get() & WA_XCV));
    _wind->setUnit(SpeedUnit->scale);

    if ( thermal_assist.get() ) {
        ThermalAssist::create(*_wind); // lives on, the sensor side feeds it
    } else {
        ThermalAssist::remove();
    }

    Altimeter *alt = nullptr;
    if ( vario_lower_gauge.get() == MultiGauge::GAUGE_ALTIMETER ) {
        alt = own(new Altimeter(l.inner_right, l.lowery, gflags.isPro || ninety));
        _altimeter = alt;
    }
    if ( vario_lower_gauge.get() == MultiGauge::GAUGE_WIND ) {
        _wind_icon = own(new WindIcon(l.inner_right - 39, l.lowery, 18));
    }
    MultiGauge *top = nullptr;
    if ( vario_upper_gauge.get() ) { // except wind and altimeter, we need less space for max 3 digit numbers here
        top = own(new MultiGauge(l.upperx, l.uppery, (MultiGauge::MultiDisplay)vario_upper_gauge.get(), gflags.isPro || ninety));
        top->setDisplay((MultiGauge::MultiDisplay)(vario_upper_gauge.get()));
    }
    if ( s2f ) {
        if ( ninety ) {
            s2f->setRef(DISPLAY_W - 74, l.amidy);
            s2f->setWidth(36);
        } else if ( flaps ) {
            s2f->setRef(DISPLAY_W - 15, l.amidy - 54);
            s2f->setWidth(28);
        } else {
            s2f->setRef(DISPLAY_W - 17, l.amidy);
            s2f->setWidth(28);
        }
    }
    if ( flaps && ! ninety ) {
        flaps->setRef(DISPLAY_W - 29, l.amidy + (s2f ? 20 : 0));
    }

    _main->updateFigureLabel();
    if ( s2f ) {
        _mode_dirty = true;
    }

    // the paint order, bottom up
    _main->registerScale(_comp);
    _wind->registerScale(_comp);
    if ( thrmAssist ) {
        _comp.add(thrmAssist);
    }
    _wind->registerIndicators(_comp);
    ScreenElement *flat[] = { s2f, flaps, mc, bat, alt, _wind_icon, top };
    for ( ScreenElement *e : flat ) {
        if ( e ) {
            _comp.add(e);
        }
    }
    _main->registerIndicators(_comp);
    _comp.add(MBOX);
    _comp.invalidateAll();
}

void VarioScreen::update(uint32_t tick)
{
    if ( _qnh_dirty ) {
        _qnh_dirty = false;
        if ( _altimeter ) {
            _altimeter->forceRedraw();
        }
    }
    const bool prompt = mcPrompt();
    if ( prompt != _prompt_shown ) {
        _prompt_shown = prompt;
        static_cast<VarioGauge*>(_main)->_mc_figure = prompt;
        if ( prompt ) {
            _main->setFigureTexts("confirm", "MC");
        } else {
            _mode_dirty = true; // back to the vario mode's label
        }
    }
    if ( _mode_dirty ) {
        _mode_dirty = false;
        if ( ! prompt ) {
            _main->updateFigureLabel();
        }
        if ( _s2f_bar ) {
            _s2f_bar->forceRedraw();
        }
    }

    // wind & center aid, the center aid replaces the compass rose while circling
    const bool assist = thrmAssist && !CRMOD.getCMode();
    if ( thrmAssist ) {
        thrmAssist->setVisible(assist);
    }
    _wind->setVisible(instantWindShown() && !assist);
    if ( tick % 5 ) {
        return;
    }
    if ( assist ) {
        thrmAssist->update(tick);
    }
    WindData swind, iwind;
    if ( wind_enable.get() & WA_XCV ) {
        if ( synoptic_wind.getValid() ) {
            swind = static_cast<WindData>(synoptic_wind.get());
        }
        if ( inst_wind.getValid() ) {
            iwind = static_cast<WindData>(inst_wind.get());
        }
    } else {
        iwind.raw = ext_inst_wind.get();
        swind.raw = ext_syn_wind.get();
    }
    if ( instantWindShown() ) {
        ESP_LOGI(FNAME, "draw wind swind: %d@%.1f cwind: %d@%.1f", swind.getDeg(), Units::mps_to_kmh(swind.getVal()),
            iwind.getDeg(), Units::mps_to_kmh(iwind.getVal()));
        _wind->drawWind(swind, iwind);
    }
    if ( wind_enable.get() > WA_OFF && _wind_icon ) {
        _wind_icon->draw(swind);
    }
}

void VarioScreen::promptMc()
{
    _prompt_end_ms = Clock::getMillis() + PROMPT_MS;
    _prompt_on = true;
}

bool VarioScreen::mcPrompt()
{
    if ( _prompt_on && (int32_t)(Clock::getMillis() - _prompt_end_ms) > 0 ) {
        _prompt_on = false;
    }
    return _prompt_on;
}

void VarioScreen::mcPromptRot(int count)
{
    const mps_t mc = std::clamp(std::round((MC.get() + 0.1f * count) * 10.f) / 10.f, 0.f, AutoMC::MC_MAX);
    MC.setUnstored(mc); // keeps the auto MC's way: no flash commit in flight
    _prompt_end_ms = Clock::getMillis() + PROMPT_KNOB_MS; // the pilot is at it
}

bool VarioScreen::mcPromptConfirm()
{
    if ( ! mcPrompt() ) {
        return false;
    }
    _prompt_on = false;
    return true;
}

void LoadScreen::init()
{
    const Layout l = layout();
    LoadGauge *g = own(new LoadGauge(l.amidx, l.amidy, gflags.isPro ? 90 : 128, mainRadius(), PolarGauge::GLOAD));
    g->setFlavor( PolarGauge::GLOAD );
    g->setFigOffset(l.avgoffx, 0);
    g->setFigExtras(false);
    g->setUnit(1.);
    // +7/-5 g, or 1 g beyond the limits; centered at 1 g the sweep of the scale stays the same
    const float pos = std::max(gload_pos_limit.get(), gload_pos_limit_low.get());
    const float neg = std::min(gload_neg_limit.get(), gload_neg_limit_low.get());
    g->setRange(std::max({ GMETER_SCALE_MAX, std::ceil(pos + 1.f), std::ceil(3.f - neg) }), 1.f, false);
    LoadPeaks *peaks = own(new LoadPeaks(DISPLAY_W-10, l.load_mpg, l.load_mias));

    g->registerScale(_comp);
    GaugeMark *m[4];
    for ( GaugeMark *&e : m ) {
        e = own(new GaugeMark(*g));
        e->setVisible(false);
        _comp.add(e);
    }
    g->setMarks(m[0], m[1], m[2], m[3]);
    _comp.add(peaks);
    g->registerIndicators(_comp);
    _comp.add(MBOX);
    _comp.invalidateAll();
}
