/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "AutoMC.h"

#include "FlightPhase.h"
#include "screen/MessageBox.h"
#include "screen/VarioScreen.h"
#include "setup/SetupNG.h"
#include "setup/SetupCommon.h"
#include "logdefnone.h"

#include <cstdio>

namespace AutoMC
{

const char* name(int mode)
{
    static const char *const N[MC_NUM_MODES] = { "manual", "defensive", "roll", "speed" };
    return mode >= 0 && mode < MC_NUM_MODES ? N[mode] : "?";
}

static WorkingBand band;    // sensor task
static meter_t e_now = 0.f;

// sets the MC, a message with the thermal's climb when one ended
static void set(const FlightPhase::Thermal *th)
{
    const int mode = mc_mode.get();
    if ( mode == MC_MANUAL || SetupCommon::isClient() ) {
        return;
    }
    const mps_t mc = value(mode, average_climb.get(), band.fraction(e_now));
    if ( std::fabs(mc - MC.get()) > 0.01f ) {
        MC.setUnstored(mc); // a flash commit in flight stalls the sensor loop
    }
    char buf[48];
    if ( th ) {
        std::snprintf(buf, sizeof(buf), "Climb %.1f  MC %.1f %s", VarioUnit->apply(th->climb), VarioUnit->apply(mc),
            name(mode));
    }
    else {
        std::snprintf(buf, sizeof(buf), "MC %.1f %s", VarioUnit->apply(mc), name(mode));
    }
    if ( MBOX ) {
        MBOX->pushMessage(1, buf, th ? 15 : 5); // a thermal's climb is worth a longer look
    }
    ESP_LOGI(FNAME, "%s", buf);
    // defensive follows the height in cruise, a fine tuned MC would not last
    if ( th && th->gain >= PROMPT_GAIN && (mode == MC_ROLL || mode == MC_SPEED) ) {
        VarioScreen::promptMc();
    }
}

// sensor task: the release, and the end of a thermal
static void onPhase(const FlightPhase::Change &c, const FlightPhase &fp)
{
    if ( c.to == Phase::LAUNCH ) {
        band.reset();
    }
    if ( c.from == Phase::THERMAL ) {
        const FlightPhase::Thermal &th = fp.lastThermal();
        band.addThermal(th.base, th.base + th.gain);
    }
    if ( c.from == Phase::LAUNCH && c.to == Phase::CRUISE ) {
        set(nullptr);
    }
    else if ( c.from == Phase::THERMAL && c.to == Phase::CRUISE ) {
        set(&fp.lastThermal());
    }
}

void second(meter_t e)
{
    e_now = e;
    if ( flightPhase.phase() != Phase::CRUISE && flightPhase.phase() != Phase::SEARCH
        && flightPhase.phase() != Phase::THERMAL ) {
        return;
    }
    band.fly(e);
    if ( flightPhase.phase() != Phase::CRUISE || mc_mode.get() != MC_DEFENSIVE || SetupCommon::isClient() ) {
        return;
    }
    // quietly, in its 0.1 steps
    const mps_t mc = value(MC_DEFENSIVE, average_climb.get(), band.fraction(e));
    if ( std::fabs(mc - MC.get()) > 0.05f ) {
        MC.setUnstored(mc);
    }
}

void external(mps_t mc)
{
    if ( mc_mode.get() != MC_MANUAL ) {
        mc_mode.setUnstored(MC_MANUAL); // the next boot starts with the user's mode again
        if ( MBOX ) {
            MBOX->pushMessage(1, "MC from nav: manual", 5);
        }
        ESP_LOGI(FNAME, "MC %.2f from nav, auto MC off", mc);
    }
    MC.setCheckRange(mc);
}

void setup()
{
    flightPhase.addListener(onPhase);
}

void apply()
{
    set(nullptr);
}

} // namespace AutoMC
