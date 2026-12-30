/*
 * SetupMenu.cpp
 *
 *  Created on: Feb 4, 2018
 *      Author: iltis
 */

#include "MainMenu.h"

#include "setup/primitive/SetupMenuSelect.h"
#include "setup/primitive/SetupMenuValFloat.h"
#include "setup/primitive/SetupMenuChar.h"
#include "setup/primitive/SetupMenuDisplay.h"
#include "setup/primitive/SetupAction.h"
#include "SetupCommon.h"
#include "SubMenuAudio.h"
#include "SubMenuDevices.h"
#include "SubMenuCompassWind.h"
#include "SubMenuGlider.h"
#include "SubMenuFlap.h"
#include "core/AutoMC.h"
#include "SubMenuImu.h"
#include "SubMenuOTA.h"
#include "setup/specific/ShowBootMsg.h"
#include "setup/specific/ShowFlightInfo.h"
#include "setup/specific/SensorTest.h"
#include "screen/ScreenRoot.h"
#include "setup/specific/WiperControl.h"
#include "screen/element/MultiGauge.h"
#include "screen/element/ThermalAssist.h"
#include "core/VarioFilter.h"
#include "driver/nvs/ESP32NVS.h"
#include "S2F.h"
#include "Flarm.h"
#include "version.h"
#include "glider/Polars.h"
#include "math/Floats.h"
#include "math/Units.h"
#include "driver/gpio/S2fSwitch.h"
#include "Flap.h"
#include "SetupNG.h"
#include "driver/nvs/FlightBook.h"
#include "core/OverloadMonitor.h"
#include "Capability.h"
#include "sensor/imu/Accelerometer.h"
#include "sensor/pressure/PressureSensor.h"
#include "sensor/press_diff/AirspeedSensor.h"
#include "sensor/adc/BatteryVoltage.h"
#include "setup/LeakTest.h"
#include "sensor/SensorMgr.h"
#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "sensor.h"
#include "Skins.h"
#include "screen/DrawDisplay.h"
#include "screen/UiEvents.h"
#include "logdef.h"

#include <ft_log.h>
#include <cstdio>
#include <cstring>
#include <ctime>
#include "driver/audio/ESPAudio.h"

#include "comm/DeviceMgr.h"
#include "protocol/FlarmSim.h"

#include <algorithm>
#include <array>
#include <string_view>


static int caid_reference(SetupMenuSelect* p) {
    if ( thrmAssist ) {
        thrmAssist->setGliderOnTop(p->getSelect() != 2);
    }
    return 0;
}

static int skin_action(SetupMenuSelect* p) {
    skin_apply(color_scheme.get());
    return 0;
}


static int user_nvs_action(SetupMenuSelect* p) {
    if (p->getSelect() == 1) {
        SetupCommon::factoryReset(USER_RST);
    }
    else if (p->getSelect() == 2) {
        normal_setup.set(0);
    }
    return 0;
}

static int expert_menu_action(SetupMenuChar *p) {
    ESP_LOGI(FNAME,"Code %s", p->value());
    const char *code = p->value();
    if ( strcmp(code, "0007") == 0 ) {
        gflags.expert = 1;
        p->reset(); // hide the once entered code
        p->setHelp("Expert menus are unlocked now");
    }
    p->showHelp();
    vTaskDelay(pdMS_TO_TICKS(1000));
    p->setTerminateSetup();
    return 0;
}

int compass_ena(SetupMenuSelect *p) {
	return 0;
}

static int vario_setup(SetupMenuValFloat* p) {
    varioSensor->setup();
    return 0;
}
inline int vario_setupS(SetupMenuSelect *p) {
    return vario_setup(nullptr);
}

static int s2f_change_action(SetupMenuValFloat *p) {
    Speed2Fly.changeDamping();
    return 0;
}

static int set_rotary_increment(SetupMenuSelect *p) {
	Rotary->updateIncrement(p->getSelect());
	return 0;
}

static int speedcal_change(SetupMenuValFloat* p) {
    if (asSensor) {
        asSensor->changeConfig();
    }
    return 0;
}

static int airspeed_zero(SetupMenuSelect *p) {
    if (asSensor) {
        as_offset.set(-1); // invalidate offset to force recalibration with new speedcal
        asSensor->setup();
    }
    return 0;
}

static int tube_swap(SetupMenuSelect* p) {
    speedcal_change(nullptr);
    airspeed_zero(nullptr);
    return 0;
}

int do_display_test(SetupAction* p) {
    Lcd.setColor(Color(0, 0, 0));
    Lcd.fillRect(0, 0, DISPLAY_W, DISPLAY_H);
    while (!Rotary->readSwitch(300)) {
        ESP_LOGI(FNAME, "Wait for key press");
    }
    Lcd.setColor(Color(255, 255, 255));
    Lcd.fillRect(0, 0, DISPLAY_W, DISPLAY_H);
    while (!Rotary->readSwitch(300)) {
        ESP_LOGI(FNAME, "Wait for key press");
    }
    return 0;
}

// operator verdict for visual checks: short press = OK, long press = defect
static bool operator_verdict() {
    UiEvent event;
    while (true) {
        if (xQueueReceive(uiEventQueue, &event, portMAX_DELAY) == pdTRUE && event.isButtonEvent()) {
            if (event.getUDetail() == ButtonEvent::SHORT_PRESS) return true;
            if (event.getUDetail() == ButtonEvent::LONG_PRESS) return false;
        }
    }
}

// factory test log: results that live in setup variables of the factory procedure
void ft_record_factory_settings() {
    if (!ft::active()) {
        return;
    }
    ft::set(ft::VOLT_ADJ, factory_volt_adjust.get() != factory_volt_adjust.getDefault(),
           fast_iroundf(factory_volt_adjust.get() * 100.f));
    if (asSensor) {
        if (leak_test_loss.get() != 0.f) {
            ft::check(ft::LEAK, fast_iroundf(leak_test_loss.get() * 1000.f));
        }
    } else {
        ft::skip(ft::LEAK); // slave unit without airspeed sensor: no pneumatic ports
    }
    // accelerometer calibration is recorded by the calibration procedure (SubMenuImu),
    // slave units (without airspeed sensor) do not need it
    if (!asSensor) {
        ft::skip(ft::ACC_RES);
        ft::skip(ft::ACC_BIAS);
        ft::skip(ft::ACC_REF);
    }
    if (batSensor) {
        // record again, with the adjustment made in this session
        ft::check(ft::BAT_METER, fast_iroundf(batSensor->selfTest() * 100.f));
    }
    ft::commit();
}

int do_factory_test(SetupMenuSelect* p) {
    switch ( p->getValue() ) {
        case 0:
            do_display_test(nullptr);
            // ask the operator, the prompt goes onto the white screen
            Lcd.setFont(Font::Sans20);
            Lcd.setColor(Color(0, 0, 0));
            Lcd.drawText(10, 140, "Display all OK?");
            Lcd.drawText(10, 175, "Short press: OK");
            Lcd.drawText(10, 205, "Long press: defect");
            ft::set(ft::DISPLAY, operator_verdict());
            ft::commit();
            break;
        case 6: { // listening check of amplifier and speaker
            p->clear();
            Lcd.setFont(Font::Sans20);
            Lcd.setColor(COLOR_WHITE);
            if (audio_mute_gen.get() == AUDIO_OFF || !AUDIO->isUp()) {
                Lcd.drawText(10, 60, AUDIO->isUp() ? "Speaker is off," : "Audio not working");
                Lcd.drawText(10, 90, AUDIO->isUp() ? "enable it first" : "see boot log");
                if (!AUDIO->isUp()) {
                    ft::set(ft::AUDIO_OUT, false);
                    ft::commit();
                }
                operator_verdict(); // any press continues
                break;
            }
            Lcd.drawText(10, 60, "Check tone audible?");
            Lcd.drawText(10, 95, "Short press: OK");
            Lcd.drawText(10, 125, "Long press: defect");
            // same sequence as the speaker on/off menu: bring the audio into its normal running state first,
            // then the check sound at full volume (the speaker volume is restored when the sound ends)
            AUDIO->applySetup();
            AUDIO->startSound(AUDIO_CHECK_SOUND, false, 100);
            ft::set(ft::AUDIO_OUT, operator_verdict());
            ft::commit();
            break;
        }
        case 1:
            MenuRoot->pushTop(SensorTest::create());
            return 1; // signal the hijack
            break;
        case 2:
            airspeed_sensor.set(AirspeedSensor::ABPMRR);
            tube_swap(nullptr);
            break;
        case 3:
            airspeed_sensor.set(AirspeedSensor::TE4525);
            tube_swap(nullptr);
            break;
        case 4:
            SetupCommon::factoryReset(FACTORY_RST);
            p->reBoot();
            break;
        case 5:
            flightBook.logFactoryReset();
            NVS.eraseAll();
            p->reBoot();
            break;
    }
    return 0;
}

int select_battery_type(SetupMenuSelect *p) {
	ESP_LOGI(FNAME, "select_battery_type %d", p->getSelect());
	switch ( p->getSelect() ){
		case BATTERY_CANCEL:
			break;
		case BATTERY_LEADACID:
			bat_low_volt.set(11.5);  // its about 20% but LeadAcid already deep discharged -> 0%
			bat_red_volt.set(11.75); // 30% of charge  -> 20%
			bat_yellow_volt.set(12.0); // 50% of charge -> 40%
			bat_full_volt.set(12.8);   // 100% 
			break;
		case BATTERY_LIFEPO4:
			bat_low_volt.set(12.8);  // is about 20% of charge, recommended minimum for LiFePo4  -> display 0%
			bat_red_volt.set(12.9);    // 20% charge 
			bat_yellow_volt.set(13.0); // 25% charge
			bat_full_volt.set(13.6); // 100% charge
		break;
	}
	set_parent_dirty(p);
	return 0;
}

const std::array<std::string_view, 2> alti_mode = {"QNH", "QFE"};
static int update_alti_buzz(SetupMenuSelect *p) {
	p->getParent()->setBuzzword(alti_mode[alt_display_mode.get()].data());
	return 0;
}

int qnh_adj(SetupMenuValFloat* p) {
    ESP_LOGI(FNAME, "qnh_adj %f", p->get());
    float alt = 0;
    // catch the 10 samples from the pressure sensor self test
    alt = (baroSensor) ? Units::calcAltitude(p->get(), baroSensor->getAVG(5000)) : altitude.get();
    ESP_LOGI(FNAME, "Setup BA alt=%f QNH=%f Pa", alt, p->get());
    Lcd.setFont(Font::Sans32);
    alt = AltUnit->apply(alt);

    Lcd.setColor(COLOR_WHITE);
    Lcd.printText(1, 120, "% 5d   %s ", fast_iroundf(alt), AltUnit->getName());

    Lcd.setFont(Font::Sans20);
    return 0;
}

// battery voltage meter calibration
// only reachable, when batSensor exists
int factv_adj(SetupMenuValFloat *p) {
	ESP_LOGI(FNAME,"factv_adj");
	batSensor->setAdjust(factory_volt_adjust.get());
	float bat = batSensor->adjusted(); // damped reading, new adjustment applied right away
	Lcd.setFont(Font::Sans20);
	Lcd.setColor(COLOR_WHITE);
	Lcd.printText(1, 100, "%0.2f Volt", bat);
	return 0;
}

static int water_adj(SetupMenuValFloat* p) {
    p->set(std::clamp(p->get(), 0.0f, polar_max_ballast.get()));
    start_weight_adj(p);
    return 0;
}

static int startFlarmSimulation(SetupMenuSelect* p) {
    if (p->getSelect() > 0) {
        FlarmSim::StartSim(p->getSelect() - 1);
    }
    return 0;
}

static int student_mode_action(SetupMenuSelect* p) {
    if (p->getSelect() == 1) {
        p->setTerminateSetup();
    }
    return 0;
}


int deviceDumpAction(SetupAction *p)
{
	// dump devices
	DEVMAN->dumpMap();
	return 0;
}

static int s2fModeChange(SetupMenuSelect* p) {
    if (S2FSWITCH) {
        S2FSWITCH->updateSwitchSetup();
    }
    return 0;
}

int unitChangeS(SetupMenuSelect* p) {
    Units::setAll();
    return 0;
}

static int exitFactoryMenu(SetupMenuSelect* p){
    if (p->getSelect() == 1) {
        ft_record_factory_settings();
#ifndef DEBUG_AND_TEST
        // check if factory tasks are done
        // Airspeed Sensor is here a prerequisite, if not present it is assumed removed from PCB
        axes_i16_abi accbias = accl_bias.get();
        if ( asSensor && factory_volt_adjust.get() == factory_volt_adjust.getDefault() ) {
            // not done, show warning
            p->menuPrintLn("Bat. volt. adjust not done.", 9, 5);
            p->setSelect(0);
        }
        else if ( imuSensor && asSensor && (accbias == axes_i16_abi()) ) {
            // not done, show warning
            p->menuPrintLn("Accel. bias not done.", 9, 5);
            p->setSelect(0);
        }
        else if ( asSensor && 
            (leak_test_loss.get() > LeakTest::LEAK_TEST_MAX_LOSS || leak_test_loss.get() == 0.f)) {
            // not done, show warning
            p->menuPrintLn("Leak test not passed.", 9, 5);
            p->setSelect(0);
        }
        if ( p->getSelect() == 0 ) {
            p->menuPrintLn("Pls. confirm", 10, 5);
            while (!Rotary->readSwitch(100)) ;
        }
        else
#endif
        {
            normal_setup.set(1); // dont show it any more
            ft::finalize(); // factory test log is complete and read-only from now on
            p->setTerminateMenu();
        }
    }
    return 0;
}

void vario_menu_create_damping(SetupMenu *top) {
	SetupMenuValFloat *vda = new SetupMenuValFloat("Damping", "sec", vario_setup, &vario_delay, RST_NONE, false);
	vda->setHelp("Response time, time constant of Vario low pass filter");
	vda->setPrecision(1);
	top->addEntry(vda);

	SetupMenuValFloat *vdav = new SetupMenuValFloat("Averager", "sec", vario_setup, &vario_av_delay, RST_NONE, false);
	vdav->setHelp("Response time, time constant of digital Average Vario Display");
	top->addEntry(vdav);
}

static void vario_menu_create_meanclimb(SetupMenu* top) {
    SetupMenuValFloat* vccm = new SetupMenuValFloat("Minimum climb", "", nullptr, &core_climb_min, RST_NONE, false);
    vccm->setHelp("Minimum gross climb rate that counts as thermalling and goes into the statistics");
    top->addEntry(vccm);

    SetupMenuValFloat* vcch = new SetupMenuValFloat("Avg. Period", "min", nullptr, &core_climb_history, RST_NONE, false);
    vcch->setHelp("Time window in minutes over which the mean climb rate is computed. Default: 45 min, about the last 3 thermals");
    top->addEntry(vcch);

#ifdef DEBUG_AND_TEST
    SetupMenuValFloat* vcp = new SetupMenuValFloat("Duty Cycle", "sec", nullptr, &core_climb_period, RST_NONE, false);
    vcp->setHelp("Mean climb bin length in seconds (default 60). A change restarts the statistics");
    top->addEntry(vcp);
#endif

    SetupMenuValFloat* vcmc = new SetupMenuValFloat("Major Change", "m/s", nullptr, &mean_climb_major_change, RST_NONE, false);
    vcmc->setHelp("Change of the mean climb from one update to the next, that results in a green/red indication color");
    top->addEntry(vcmc);
}

static const char *const MC_MODE_NAME[MC_NUM_MODES] = { "Manual", "Defensive", "Roll", "Speed" };

// the MC, and its auto mode when one is on
class SetupMenuMC : public SetupMenuValFloat {
public:
    using SetupMenuValFloat::SetupMenuValFloat;
    const char *value() const override {
        const char *v = SetupMenuValFloat::value();
        const int mode = mc_mode.get();
        if ( mode <= MC_MANUAL || mode >= MC_NUM_MODES ) {
            return v;
        }
        int n = std::strlen(v);
        while ( n > 0 && v[n - 1] == ' ' ) {
            n--;
        }
        std::snprintf(_buf, sizeof(_buf), "%.*s auto %s", n, v, MC_MODE_NAME[mode]);
        return _buf;
    }
private:
    mutable char _buf[24]; // "12.5 auto Defensive", freed with the menu
};

static void vario_menu_create_s2f(SetupMenu *top) {
    SetupMenuSelect* mcm = new SetupMenuSelect("MC Mode", RST_NONE, nullptr, &mc_mode);
    mcm->setHelp("Manual: the MC as set. Or choose an auto MC speed.");
    for (int m = MC_MANUAL; m < MC_NUM_MODES; m++) {
        mcm->addEntry(MC_MODE_NAME[m], m);
    }
    top->addEntry(mcm);

	SetupMenuValFloat *vds2 = new SetupMenuValFloat("Damping", "sec", s2f_change_action, &s2f_delay, RST_NONE, false);
	vds2->setHelp("Time constant of S2F low pass filter");
	top->addEntry(vds2);

	SetupMenuSelect *blck = new SetupMenuSelect("Blockspeed", RST_NONE, nullptr, &s2f_blockspeed);
	blck->setHelp(
			"With Blockspeed enabled, airmass vertical movement and G-load are ignored for speed to fly");
	blck->mkEnable();
	top->addEntry(blck);

	SetupMenuSelect *s2fmod = new SetupMenuSelect("S2F Mode", RST_NONE, s2fModeChange, &s2f_switch_mode);
	s2fmod->setHelp("Select data source for switching between S2F and Vario modes. Auto: S2F in straight flight after the "
		"release, Vario when circling, in ridge and wave (climbing in a wind over 30 km/h) and when slowing down for a "
		"lift, sooner in rough air. Auto early goes to Vario "
		"sooner and back later, Auto late the other way round");
	s2fmod->addEntry("Manual", AM_MANUALLY);
    if ( XcvCaps::haveCap(XcvCaps::AHRS_CAP) ) {
        s2fmod->addEntry("Auto early", AM_AUTO_EARLY);
        s2fmod->addEntry("Auto", AM_AUTO);
        s2fmod->addEntry("Auto late", AM_AUTO_LATE);
    }
	s2fmod->addEntry("Vario fix", AM_VARIO);
	s2fmod->addEntry("Cruise fix", AM_S2F);
	top->addEntry(s2fmod);

	SetupMenuSelect *s2fsw = new SetupMenuSelect("S2F Switch", RST_NONE, s2fModeChange, &s2f_switch_type);
	top->addEntry(s2fsw);
	s2fsw->setHelp("Select S2F switch type: normal switch, push button (toggling S2F mode on each press), or disabled");
	s2fsw->addEntry("Disable", S2F_SWITCH_DISABLE );
	s2fsw->addEntry("Switch", S2F_HW_SWITCH);
	s2fsw->addEntry("Switch Invert", S2F_HW_SWITCH_INVERTED);
	s2fsw->addEntry("Push Button", S2F_HW_PUSH_BUTTON);

}

static int ecomp_learn_restart(SetupAction *p) {
    te_comp_learn.set(0);
    p->setHelp("Restarted");
    return 0;
}

// dynamic: the learner's restart only once it has learned something
static void vario_menu_create_tek(SetupMenu *top) {
    if ( top->getNrChilds() == 0 ) {
        top->setDynContent();
        SetupMenuSelect* enac = new SetupMenuSelect("Method", RST_NONE, vario_setupS, &te_comp_enable);
        enac->setHelp("Probe or electronic TE compensation");
        enac->addEntry("Probe");
        enac->addEntry("eComp");
        top->addEntry(enac);

        SetupMenuValFloat* elca = new SetupMenuValFloat("eAdjustment", "%", vario_setup, &te_comp_adjust, RST_NONE, false);
        elca->setHelp(varioSensor && varioSensor->haveLearner()
            ? "Electronic correction factor deviating from lossless \"100%\". Learned in flight from pull ups and push overs; a value set here stops the learning"
            : "Electronic correction factor deviating from lossless \"100%\"");
        elca->setPrecision(1);
        top->addEntry(elca);
    }
    constexpr int NR_BASE = 2;
    const int l = te_comp_learn.get();
    if ( l == 0 || !varioSensor || !varioSensor->haveLearner() ) {
        while ( top->getNrChilds() > NR_BASE ) {
            top->delEntry(top->getEntry(top->getNrChilds() - 1));
        }
        return;
    }
    if ( top->getNrChilds() == NR_BASE ) {
        top->addEntry(new SetupAction("Restart Learner", ecomp_learn_restart, 0));
    }
    static char help[128];
    snprintf(help, sizeof(help), "Learn the eAdjustment again from the next flights (confidence %d%s)",
        l & ECOMP_LRN_LEVEL, (l & ECOMP_LRN_FROZEN) ? ", stopped by a manual eAdjustment" : "");
    top->getEntry(NR_BASE)->setHelp(help);
}

static void bugs_item_create(SetupMenu *top) {
	SetupMenuValFloat *bgs = new SetupMenuValFloat("Bugs", "%", nullptr, &bugs, RST_NONE, false);
	bgs->setHelp("Percent degradation of gliding performance due to bugs contamination");
	bgs->setTerminateSetup();
	top->addEntry(bgs);
}

static void wiper_menu_create(SetupMenu* top) {
    ESP_LOGI(FNAME, "Create bugs menu");

    WiperControl* wiperctl = new WiperControl();
    top->addEntry(wiperctl);

    bugs_item_create(top);
}

static void vario_menu_create(SetupMenu *vae) {
	ESP_LOGI(FNAME,"SetupMenu::vario_menu_create( %p )", vae );

	SetupMenuValFloat *vga = new SetupMenuValFloat("Range", "", nullptr, &scale_range, RST_NONE, false);
	vga->setHelp("Upper and lower value for Vario scale range");
	vga->setPrecision(0);
	vae->addEntry(vga);

	SetupMenuSelect *vlogscale = new SetupMenuSelect("Log. Scale", RST_NONE, nullptr, &log_scale);
	vlogscale->mkEnable();
	vae->addEntry(vlogscale);

	SetupMenuSelect *vamod = new SetupMenuSelect("Mode", RST_NONE, nullptr, &vario_mode);
	vamod->setHelp("Vario indicator considers polar sink (=netto), or not (=gross), or net only in Cruise Mode");
	vamod->addEntry("Gross");
	vamod->addEntry("Netto");
	vamod->addEntry("Cruise-Netto");
	vae->addEntry(vamod);

	SetupMenuSelect *nemod = new SetupMenuSelect("Netto Mode", RST_NONE, nullptr, &netto_mode);
	nemod->setHelp("Super-Netto considers circling sink, showing vario rate as if you were circling there");
	nemod->addEntry("Normal");
	nemod->addEntry("Super-Netto");
	vae->addEntry(nemod);

	SetupMenu *vdamp = new SetupMenu("Vario Damping", vario_menu_create_damping);
	vae->addEntry(vdamp);

	SetupMenu *meanclimb = new SetupMenu("Climb Stats", vario_menu_create_meanclimb);
	meanclimb->setHelp("Parameter for Climb Statistics, displayed by green/red dot");
	vae->addEntry(meanclimb);

    SetupMenu *elco = new SetupMenu("TE Compensation", vario_menu_create_tek);
    elco->setHelp("TE compensation method");
    vae->addEntry(elco);
}

static void options_menu_create_units(SetupMenu *top) {
	SetupMenuSelect *alu = new SetupMenuSelect("Altimeter", RST_NONE, unitChangeS, &alt_unit);
	alu->addEntry("Meter (m)");
	alu->addEntry("Feet (ft)");
	alu->addEntry("FL (FL)");
	top->addEntry(alu);
	SetupMenuSelect *iau = new SetupMenuSelect("Airspeed", RST_NONE, unitChangeS, &ias_unit);
	iau->addEntry("Kilom./hour (km/h)");
	iau->addEntry("Miles/hour (mph)");
	iau->addEntry("Knots (kt)");
	top->addEntry(iau);
	SetupMenuSelect *vau = new SetupMenuSelect("Vario", RST_NONE, update_range_entry_s, &vario_unit);
	vau->addEntry("Meters/sec (m/s)");
	vau->addEntry("100Feet/min (hfpm)");
	vau->addEntry("Knots (kt)");
	top->addEntry(vau);
	SetupMenuSelect *teu = new SetupMenuSelect("Temperature", RST_NONE, unitChangeS, &temperature_unit);
	teu->addEntry("Celsius");
	teu->addEntry("Fahrenheit");
#ifdef DEBUG_AND_TEST
	teu->addEntry("Kelvin");
#endif
	top->addEntry(teu);
	SetupMenuSelect *qnhi = new SetupMenuSelect("QNH", RST_NONE, unitChangeS, &qnh_unit);
	qnhi->addEntry("Hectopascal");
	qnhi->addEntry("InchMercury");
	top->addEntry(qnhi);
	SetupMenuSelect *dst = new SetupMenuSelect("Distance", RST_NONE, unitChangeS, &dst_unit);
	dst->addEntry("Meter (m)");
	dst->addEntry("Feet (ft)");
	top->addEntry(dst);
}

static void system_menu_create_airspeed(SetupMenu *top) {
    SetupMenuValFloat* spc = new SetupMenuValFloat("AS Calibration", "%", speedcal_change, &speedcal, RST_NONE, false);
    spc->setHelp("Calibration of airspeed sensor (AS). Normally not needed, unless the pressure probe has a systematic error");
    top->addEntry(spc);

    SetupMenuSelect* asze = new SetupMenuSelect("Set Zero", RST_NONE, airspeed_zero, nullptr);
    top->addEntry(asze);
    asze->setHelp("Recalculate zero point for airspeed sensor");
    asze->addEntry("Cancel");
    asze->addEntry("Now");
    if ( airborne.get() ) {
        asze->setHelp("Disabled while flying");
        asze->lock();
    }
}

static void options_menu_create_altimeter(SetupMenu *top) {
	SetupMenuSelect *altDisplayMode = new SetupMenuSelect("Altitude Mode", RST_NONE, update_alti_buzz, &alt_display_mode);
	top->addEntry(altDisplayMode);
	altDisplayMode->setHelp("Select altitude display mode");
	altDisplayMode->addEntry(alti_mode[0].data());
	altDisplayMode->addEntry(alti_mode[1].data());

	SetupMenuSelect *atrans = new SetupMenuSelect("Auto Transition", RST_NONE, nullptr, &fl_auto_transition);
	top->addEntry(atrans);
	atrans->setHelp("Enable automatic altitude transition to QNH Standard (1013.25) above 'Transition Altitude'");
	atrans->mkEnable();

	SetupMenuValFloat *tral = new SetupMenuValFloat("Transition Altitude", "FL", nullptr, &transition_alt, RST_NONE, false);
	tral->setHelp("Altitude (or height with QFE) above which standard pressure QNE (1013.25 hPa) is set");
	top->addEntry(tral);

	if ( SetupCommon::isMaster() ) {
		// only the master XCV has this choice
		SetupMenuSelect *als = new SetupMenuSelect("Alt. Source", RST_NONE, SetupMenu::switch_alt_source, &alt_select);
		top->addEntry(als);
		als->setHelp("Select source for the altitude, either TE sensor or Baro sensor (default), or the GPS e.g. FLARM");
		als->addEntry("Baro Sensor", ALT_BARO_SENSOR);
		als->addEntry("TE Sensor", ALT_TE_SENSOR);
		als->addEntry("GPS/FLARM", ALT_EXTERNAL);
	}

	SetupMenuSelect *alq = new SetupMenuSelect("Alt. Quantization", RST_NONE, nullptr, &alt_quantization);
	alq->setHelp("Set altimeter mode with discrete steps and rolling last digits");
	alq->addEntry("Disable");
	alq->addEntry("2");
	alq->addEntry("5");
	alq->addEntry("10");
	alq->addEntry("20");
	top->addEntry(alq);
}

static void options_menu_create_alarms(SetupMenu* top) {
    static int NR_BASE = 2; // entries above the traffic section
    if (top->getNrChilds() == 0) {
        top->setDynContent();

        SetupMenuValFloat *flarmv = new SetupMenuValFloat("Alarm Vol. Raise", "%", nullptr, &alarm_volraise);
        flarmv->setHelp("Audio volume raise for alarms and warnings (min. up to 60%)");
        top->addEntry(flarmv);

        SetupMenuSelect* stawaen = new SetupMenuSelect("Stall Warning", RST_NONE, nullptr, &stall_warning);
        stawaen->setHelp("Alarm sound when speed goes below configured stall speed");
        stawaen->mkEnable();
        top->addEntry(stawaen);

        SetupMenu *grec = new SetupMenu("G Recordings", screens_menu_create_extreme_records);
        grec->setHelp("The peak loads and the peak airspeed recorded since the last reset");
        if ( !accSensor ) {
            grec->lock();
        }
        top->addEntry(grec);

        // with a horizontal gust detector only
        if ( SensorRegistry::isRegistered(SensorType::GUST_FILTER) ) {
            SetupMenuSelect *gust = new SetupMenuSelect("Gust Tone", RST_NONE, nullptr, &gust_tone);
            gust->setHelp("Experimental: a horizontal gust, from the front or from behind, modulates the vario tone");
            gust->mkEnable();
            top->addEntry(gust);
        }
        NR_BASE = top->getNrChilds();
    }

    // traffic alarm: only with a FLARM attached
    const bool flarm = DEVMAN->getDevice(FLARM_DEV) != nullptr;
    if ( !flarm ) {
        while ( top->getNrChilds() > NR_BASE ) {
            top->delEntry(top->getEntry(top->getNrChilds() - 1));
        }
        return;
    }
    if ( top->getNrChilds() == NR_BASE ) {
        top->addEntry(new SetupMenuHeader("Traffic:"));

        SetupMenuSelect* flarml = new SetupMenuSelect("Level Thresh.", RST_NONE, set_parent_dirty, &flarm_warning);
        flarml->setHelp("Level of FLARM alarm to enable: 1 is lowest (13-18 sec), 2 medium (9-12 sec), 3 highest (0-8 sec) until impact");
        flarml->addEntry("Disable", 4);
        flarml->addEntry("Level 1", 1);
        flarml->addEntry("Level 2", 2);
        flarml->addEntry("Level 3", 3);
        top->addEntry(flarml);

        SetupMenuValFloat* flarmt = new SetupMenuValFloat("Timeout", "sec", nullptr, &flarm_alarm_time);
        flarmt->setHelp("The FLARM warning stays on the screen after the alarm went off");
        top->addEntry(flarmt);

        SetupMenuSelect* flarms = new SetupMenuSelect("Check", RST_NONE, startFlarmSimulation);
        flarms->setHelp("Check out the traffic alarm with different levels etc. (in 5 seconds)");
        flarms->addEntry("Cancel");
        flarms->addEntry("Cross Deeper");
        flarms->addEntry("Cross Higher");
        flarms->addEntry("Head-on Deeper");
        flarms->addEntry("Overtake Left");
        flarms->addEntry("Cross Level");
        flarms->addEntry("Circling Left");
        top->addEntry(flarms);
    }
    // the check only with the alarm enabled
    MenuEntry *check = top->getEntry(NR_BASE + 3);
    if ( flarm_warning.get() != 4 ) { check->unlock(); }
    else { check->lock(); }
}

static void screens_menu_create_vario(SetupMenu *top) {
    SetupMenuSelect *tgauge = new SetupMenuSelect("On Top", RST_NONE, nullptr, &vario_upper_gauge);
    tgauge->setHelp("Choose the content for this gauge");
    tgauge->addEntry("Disable", MultiGauge::GAUGE_NONE);
    tgauge->addEntry("IAS Speed", MultiGauge::GAUGE_IAS_SPEED);
    tgauge->addEntry("TAS Speed", MultiGauge::GAUGE_TAS_SPEED);
    tgauge->addEntry("GND Speed", MultiGauge::GAUGE_GND_SPEED);
    tgauge->addEntry("Altitude", MultiGauge::GAUGE_ALTIMETER);
    tgauge->addEntry("Speed2Fly", MultiGauge::GAUGE_S2F);
    tgauge->addEntry("McCready", MultiGauge::GAUGE_MC);
    tgauge->addEntry("Net. Vario", MultiGauge::GAUGE_NETTO);
    tgauge->addEntry("OATemp.", MultiGauge::GAUGE_OAT);
    tgauge->addEntry("Heading", MultiGauge::GAUGE_HEADING);

    if (gflags.expert) {
        tgauge->addEntry("Slip Angle", MultiGauge::GAUGE_SLIP);
        tgauge->addEntry("Debug", MultiGauge::GAUGE_DEBUG);
    }
    top->addEntry(tgauge);

    SetupMenuSelect *bgauge = new SetupMenuSelect("Bottom", RST_NONE, nullptr, &vario_lower_gauge);
    bgauge->setHelp("Choose the content for this gauge");
    bgauge->addEntry("Disable", MultiGauge::GAUGE_NONE);
    bgauge->addEntry("Altimeter", MultiGauge::GAUGE_ALTIMETER);
    bgauge->addEntry("Wind", MultiGauge::GAUGE_WIND);
    top->addEntry(bgauge);

    SetupMenuSelect* mc = new SetupMenuSelect("Speed2Fly", RST_NONE, nullptr, &vario_mc_gauge);
    mc->setHelp("Show the McCready setting and the recommended speed to fly");
    mc->mkEnable();
    top->addEntry(mc);

    SetupMenuSelect *scrcaid = new SetupMenuSelect("Thrm-Assist", RST_NONE, caid_reference, &thermal_assist);
    scrcaid->setHelp("The thermal assistant and it's orientation.");
    scrcaid->addEntry(ENABLE_MODE[0].data());
    scrcaid->addEntry("On-Top");
    scrcaid->addEntry("Heading-Up");
    top->addEntry(scrcaid);

    SetupMenuSelect *scrcaau = new SetupMenuSelect("Thrm-Audio", RST_NONE, nullptr, &thermal_assist_audio);
    scrcaau->setHelp("Thermal assistant: while the vario tone sounds harsh, fly straight to center the climb; turn "
        "again when it is back to normal");
    scrcaau->mkEnable();
    top->addEntry(scrcaau);

    SetupMenuSelect *wke = new SetupMenuSelect("Flap-Assist", RST_NONE, nullptr, &flapbox_enable);
    wke->mkEnable();
    wke->addEntry("En.Audio");
    wke->setHelp("An indicator to assist optimum flap setting depending on speed, G-load and ballast");
    top->addEntry(wke);

    SetupMenuSelect *batv = new SetupMenuSelect("Battery", RST_NONE, nullptr, &battery_display);
    batv->setHelp("Display battery charge state either in Percentage e.g. 75% or Voltage e.g. 12.5V");
    batv->addEntry("Disable");
    batv->addEntry("Percentage");
    batv->addEntry("Voltage", 2);
    top->addEntry(batv);
}

static void options_menu_create_screens(SetupMenu *top) { // dynamic!
	if ( top->getNrChilds() == 0 ) {
		top->setDynContent();

		SetupMenu *vario = new SetupMenu("Variometer", screens_menu_create_vario);
		top->addEntry(vario);

		SetupMenuSelect *gload = new SetupMenuSelect("G-Meter", RST_NONE, set_parent_dirty, &screen_gmeter);
		gload->setHelp("Enable G-Force screen, or choose it as 'Primary' screen to start with");
		gload->addEntry(ENABLE_MODE[0].data());
		gload->addEntry(ENABLE_MODE[1].data());
		gload->addEntry(ENABLE_MODE[3].data(), SCREEN_PRIMARY);
        if ( !accSensor ) {
            gload->lock();
        }
		top->addEntry(gload);

        SetupMenuSelect *horizon = new SetupMenuSelect("Horizon", RST_NONE, set_parent_dirty, &screen_horizon);
        horizon->mkEnable();
        if ( !accSensor ) {
            horizon->lock();
        }
        top->addEntry(horizon);

        SetupMenuSelect* skin = new SetupMenuSelect("Skin", RST_NONE, skin_action, &color_scheme);
        top->addEntry(skin);
        skin->setHelp("Choose a display skin that suits you");
        skin->addEntry(SKIN_NAME[0]);
        skin->addEntry(SKIN_NAME[1]);
        skin->addEntry(SKIN_NAME[2]);
        skin->addEntry(SKIN_NAME[3]);
        skin->addEntry(SKIN_NAME[4]);
        skin->addEntry(SKIN_NAME[5]);
        skin->addEntry(SKIN_NAME[6]);
        skin->addEntry(SKIN_NAME[7]);
        skin->addEntry(SKIN_NAME[8]);
	}

	SetupMenu *tmp_menu = static_cast<SetupMenu*>(top->getEntry(0)); // vario
	tmp_menu->setBuzzword(screen_gmeter.get() != SCREEN_PRIMARY ? "Primary" : ENABLE_MODE[1].data());
}

static void options_menu_create(SetupMenu* opt) {
    // Vario
    SetupMenu* va = new SetupMenu("Variometer", vario_menu_create);
    opt->addEntry(va);
    va->setHelp("Vario scale range, mode, damping");

    // S2F
    SetupMenu* s2f = new SetupMenu("Speed to Fly", vario_menu_create_s2f);
    opt->addEntry(s2f);
    s2f->setHelp("Speed to Fly");

    // Vario Sound
    SetupMenu* ad = new SetupMenu("Vario Sound", audio_menu_create);
    opt->addEntry(ad);
    ad->setHelp("Vario tone, deadband");

    SetupMenu* alarms = new SetupMenu("Alarms", options_menu_create_alarms);
    opt->addEntry(alarms);
    alarms->setHelp("Alarm volume, stall warning, gust tone, FLARM traffic alarm");

    // Altimeter
    SetupMenu* alti = new SetupMenu("Altimeter", options_menu_create_altimeter);
    alti->setBuzzword(alti_mode[alt_display_mode.get()].data());
    opt->addEntry(alti);
    alti->setHelp("Altitude reference, display modes");

    SetupMenu* compassWindMenu = new SetupMenu("Wind", options_menu_create_wind);
    opt->addEntry(compassWindMenu);
    compassWindMenu->setHelp("Wind source");

    SetupMenu* screens = new SetupMenu("Screens & Gauges", options_menu_create_screens);
    opt->addEntry(screens);
    screens->setHelp("Screen layout and contents");
}

static void system_menu_create_software(SetupMenu *top) {
    SetupMenuSelect *ahrsid = new SetupMenuSelect("XCVario S/N", RST_NONE);
    ahrsid->addEntry(SetupCommon::getDefaultID());
    ahrsid->lock();
    top->addEntry(ahrsid);

    SetupMenuSelect* ver = new SetupMenuSelect("Rev.", RST_NONE, nullptr);
    ver->addEntry(FW_VERSION);
    ver->lock();
    top->addEntry(ver);

    SetupMenu* upd_soft = new SetupMenu("Update Software", software_menu_create_OTA);
    upd_soft->setHelp("Update via your smart phone's internet connection, or upload a binary to the embedded webserver");
    top->addEntry(upd_soft);
    if ( airborne.get() ) {
        upd_soft->setHelp("Disabled while flying");
        upd_soft->lock();
    }

    if (!logged_tests.empty()) {
        SetupMenuDisplay* dis = new SetupMenuDisplay("Show Boot Messages", show_boot_log);
        top->addEntry(dis);
    }

    SetupMenuSelect* fa = new SetupMenuSelect("Reset", RST_IMMEDIATE, user_nvs_action);
    fa->setHelp("Reset customized setup back to defaults");
    fa->addEntry("Cancel");
    fa->addEntry("User Defaults");
    if (gflags.expert) {
        fa->addEntry("Factory Menu");
    }
    top->addEntry(fa);

    small_buf[0] = ' ';
    small_buf[1] = '\0';
    SetupMenuChar* exp = new SetupMenuChar("Expert Menu",  "0A", 4, RST_NONE, expert_menu_action, small_buf);
    exp->setHelp("Enter code to unlock expert menu settings");
    top->addEntry(exp);
}

static void system_menu_create_battery(SetupMenu *top) {
	SetupMenuSelect *btype = new SetupMenuSelect("Battery Type", RST_NONE, select_battery_type);
	btype->setHelp("Apply template battery threshold voltages for different battery types");
	btype->addEntry("Cancel");
	btype->addEntry("LeadAcid");
	btype->addEntry("LiFePo4");
	top->addEntry(btype);

	SetupMenuValFloat *blow = new SetupMenuValFloat("Empty", "Volt ", nullptr, &bat_low_volt, RST_NONE, false);
	top->addEntry(blow);
	SetupMenuValFloat *bred = new SetupMenuValFloat("Critical", "Volt ", nullptr, &bat_red_volt, RST_NONE, false);
	top->addEntry(bred);
	SetupMenuValFloat *byellow = new SetupMenuValFloat("Moderate", "Volt ", nullptr, &bat_yellow_volt, RST_NONE, false);
	top->addEntry(byellow);
	SetupMenuValFloat *bfull = new SetupMenuValFloat("Full", "Volt ", nullptr, &bat_full_volt, RST_NONE, false);
	top->addEntry(bfull);

    if ( batSensor ) {
        SetupMenuValFloat *met_adj = SetupMenu::createVoltmeterAdjustMenu();
        top->addEntry(met_adj);
    }
}


static void system_menu_create_hardware_type(SetupMenu *top) {
    // Display Orientation
    SetupMenuSelect* diso = new SetupMenuSelect("Orientation", RST_ON_EXIT, nullptr, &display_orientation);
    top->addEntry(diso);
    diso->setHelp("NORMAL means Rotary on left (reboots). A change will reset the IMU reference.");
    diso->addEntry("NORMAL");
    diso->addEntry("TOPDOWN");
    diso->addEntry("NINETY");

    SetupAction* dtest = new SetupAction("Pixel Test", do_display_test, 0);
    dtest->setHelp("Start display test screens, press rotary to cancel");
    top->addEntry(dtest);

#ifdef DEBUG_AND_TEST
    SetupMenuValFloat* dcadj = new SetupMenuValFloat("Bus Clk Adj", "%", nullptr, &display_clock_adj, RST_IMMEDIATE);
    dcadj->setHelp("Modify display clock by given percentage (restarts on exit)");
    top->addEntry(dcadj);
#endif
}

static void system_menu_create_hardware_rotary(SetupMenu *top) {
	SetupMenuSelect *roinc = new SetupMenuSelect("Sensitivity", RST_NONE, set_rotary_increment, &rotary_inc);
	top->addEntry(roinc);
	roinc->setHelp("Rotary sensitivity in ticks per increment, 1 tick is the most sensitive");
	roinc->addEntry("1 indent", 1);
	roinc->addEntry("2 indent", 2);

    // Rotary Default
#ifdef DEBUG_AND_TEST
    SetupMenuSelect* rd = new SetupMenuSelect("Primary Use", RST_NONE, nullptr, &rot_default);
    top->addEntry(rd);
    rd->setHelp("Select value to be altered at rotary movement outside of setup menu (reboots)");
    rd->addEntry("Volume");
    rd->addEntry("MC Value");
#endif

    SetupMenuSelect *sact = new SetupMenuSelect("Enter Setup", RST_NONE, nullptr, &menu_long_press);
	top->addEntry(sact);
	sact->setHelp("Activate setup menu either by short or long button press");
	sact->addEntry("Short Press");
	sact->addEntry("Long Press");

	SetupMenuSelect *roll = new SetupMenuSelect("Menu Roll-over", RST_NONE, nullptr, &menu_rollover);
	top->addEntry(roll);
	roll->setHelp("Wraps around past the first or last setup menu entry");
	roll->addEntry("Disable");
	roll->addEntry("Enable");
}

static void system_menu_create_hardware(SetupMenu *top) { // dynamic!
    if (top->getNrChilds() == 0) {
        top->setDynContent();

        SetupMenu* display = new SetupMenu("Display", system_menu_create_hardware_type);
        top->addEntry(display);

        SetupMenu* rotary = new SetupMenu("Rotary Knob", system_menu_create_hardware_rotary);
        top->addEntry(rotary);

        SetupMenuSelect *ageda = new SetupMenuSelect("Speaker", RST_NONE, audio_setup_enable, &audio_mute_gen);
        ageda->addEntry("Disable", AUDIO_OFF);
        ageda->addEntry("Enable", AUDIO_ON);
        top->addEntry(ageda);

        if ( SetupCommon::isMaster() ) {
            // Airspeed
            SetupMenu* velocity = new SetupMenu("Airspeed", system_menu_create_airspeed);
            top->addEntry(velocity);
        }

        if (imuSensor && gflags.expert) { // not on a client
            SetupMenu* ahrs = new SetupMenu("IMU & AHRS", system_menu_create_hardware_imu);
            top->addEntry(ahrs);
        }

        SetupMenu *bat = new SetupMenu("Battery Meter", system_menu_create_battery);
        bat->setHelp("Volt meter & battery state indication");
        top->addEntry(bat);
    }
}

static void system_menu_create(SetupMenu *sye) {
	SetupMenu *soft = new SetupMenu("Software", system_menu_create_software);
	sye->addEntry(soft);

	// Glider Setup
	SetupMenu *po = new SetupMenu("Glider Type", glider_menu_create);
	po->setBuzzword(Polars::getGliderType(Speed2Fly.getMyGliderIdx()));
	po->setHelp("Polar, weight and all attributes of the glider");
	sye->addEntry(po);

	// Units
	SetupMenu *un = new SetupMenu("Units", options_menu_create_units);
	sye->addEntry(un);
	un->setHelp("Units for altimeter, airspeed and vario: European Metric, American, British or Australian");

	SetupMenu *hardware = new SetupMenu("Hardware & Sensors", system_menu_create_hardware);
	hardware->setHelp("Setup variometer hardware e.g. display, rotary, AS and AHRS sensor, voltmeter, etc");
	sye->addEntry(hardware);

	// XCV role
	SetupMenuSelect *role = new SetupMenuSelect("XCV device role", RST_IMMEDIATE, nullptr, &xcv_role);
    if ( xcv_role.isReadOnly() ) {
        role->setHelp("This is a client only device, it has no sensors");
    }
    else {
        role->setHelp("Set the intended role of this device first (needs a reboot)");
    }
	role->addEntry("Master", MASTER_ROLE);
	role->addEntry("Second", SECOND_ROLE);
	sye->addEntry(role);

	// Devices menu
	SetupMenu *devices = new SetupMenu("Connected Devices", system_menu_connected_devices);
	devices->setHelp("Devices, Interf.s, Protocols");
	sye->addEntry(devices);

    // Student mode
    SetupMenuSelect* stumo = new SetupMenuSelect("Student Mode", RST_NONE, student_mode_action, &student_mode);
    stumo->setHelp("Student mode, disables all sophisticated setup to just basic pre-flight related items like MC, ballast or bugs");
    stumo->mkEnable();
    sye->addEntry(stumo);

    if (gflags.expert) {
        SetupMenuSelect *logg = new SetupMenuSelect("Logging", RST_NONE, nullptr, &logging);
        logg->setHelp("R&D option, do not just enable!\n Collect data with NMEA logger in XCSoar");
        logg->addEntry("Disable");
        logg->addEntry("Wind");
        logg->addEntry("GYRO/MAG");
        logg->addEntry("Both");
        logg->addEntry("All Sensor Data");
        sye->addEntry(logg);

        // SetupAction *devdump = new SetupAction("Device Setup Dump", deviceDumpAction, 0);
        // sye->addEntry(devdump);
        SetupMenuDisplay *info = new ShowFlightInfo("Flight Info");
        sye->addEntry(info);
    }
}

// The latest flights, UTC, until a button press: date, takeoff, duration, the G extremes
static int flight_book_action(SetupMenuDisplay *p, int mode)
{
    p->clear();
    p->printTitle();
    const int last = MenuEntry::maxLines() - 1;
    const int n = flightBook.count();
    int ln = 1;
    if ( n == 0 ) {
        p->menuPrintLn("No flights yet", ln++);
    }
    char buf[40];
    FlightRecord r;
    for ( int i = 0; i < n && ln < last && flightBook.read(i, r); i++ ) {
        const int dur_min = r.duration_s / 60;
        int len;
        if ( r.flags & FlightRecord::TIME_UNKNOWN ) {
            len = snprintf(buf, sizeof(buf), "--.-- --:--");
        }
        else {
            const time_t t = r.takeoff_utc;
            struct tm tm;
            gmtime_r(&t, &tm);
            len = snprintf(buf, sizeof(buf), "%02d.%02d %02d:%02d", tm.tm_mday, tm.tm_mon + 1, tm.tm_hour, tm.tm_min);
        }
        snprintf(buf + len, sizeof(buf) - len, " %d:%02d %+.1f %+.1f%s", dur_min / 60, dur_min % 60,
            r.g_max_cg / 100.f, r.g_min_cg / 100.f, (r.flags & FlightRecord::OVERLOAD) ? " !" : "");
        p->menuPrintLn(buf, ln++);
    }
    while ( ! Rotary->readSwitch(1000) ) {}
    p->exit();
    return 0;
}

// The latest overload events, until a button press, which acknowledges the alarm
static int overload_ack_action(SetupMenuDisplay *p, int mode)
{
    p->clear();
    p->printTitle();
    const int last = MenuEntry::maxLines() - 1;
    const int n = flightBook.eventCount();
    int ln = 1;
    char buf[40];
    OverloadEvent e;
    for ( int i = 0; i < n && ln < last && flightBook.readEvent(i, e); i++ ) {
        int len;
        if ( e.flags & OverloadEvent::TIME_UNKNOWN ) {
            len = snprintf(buf, sizeof(buf), "--:--:--");
        }
        else {
            const time_t t = e.start_utc;
            struct tm tm;
            gmtime_r(&t, &tm);
            len = snprintf(buf, sizeof(buf), "%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
        }
        snprintf(buf + len, sizeof(buf) - len, " %s %+.1fg %.0f %.1fs", (e.flags & OverloadEvent::VNE) ? "VNE" : "G",
            e.g_peak_cg / 100.f, Units::mps_to_kmh(e.ias_peak_dms / 10.f), e.duration_ms / 1000.f);
        p->menuPrintLn(buf, ln++);
    }
    p->menuPrintLn("Press: acknowledge", last);
    while ( ! Rotary->readSwitch(1000) ) {}
    OverloadMonitor::acknowledge();
    p->exit();
    return 0;
}

void setup_create_root(SetupMenu *top) {
    ESP_LOGI(FNAME, "setup_create_root()");
    if (rot_default.get() == 0) {
        SetupMenuValFloat* mc = new SetupMenuMC("MC", "", nullptr, &MC);
        mc->setHelp("Mac Cready value for optimum cruise speed. In an auto MC mode (Speed to Fly, MC Mode) the next "
            "thermal's end sets it anew");
        mc->setPrecision(1);
        mc->setTerminateMenu();
        top->addEntry(mc);
    } else {
        SetupMenuValFloat* vol = new SetupMenuValFloat("Audio Volume", "%", nullptr, &audio_volume, RST_NONE, true);
        vol->setHelp("Audio volume level for variometer tone on internal and external speaker");
        vol->setTerminateMenu();
        top->addEntry(vol);
    }

    Device* jumbo = DEVMAN->getDevice(DeviceId::JUMBO_DEV);
    if (jumbo) {
        SetupMenu* wiper = new SetupMenu("Bugs", wiper_menu_create);
        wiper->setHelp("Wipe the bugs off");
        sprintf(small_buf, "%d%%", int(bugs.get()));
        wiper->setBuzzword(small_buf);
        top->addEntry(wiper);
    } else {
        bugs_item_create(top);
    }

    SetupMenuValFloat *bal = SetupMenu::createBallastMenu();
	top->addEntry(bal);

    SetupMenuValFloat* crewball = new SetupMenuValFloat("Crew Weight", "kg", start_weight_adj, &crew_weight, RST_NONE, true);
    crewball->setPrecision(0);
    crewball->setHelp("Weight of the pilot(s) including parachute (everything on top of the empty weight apart from ballast)");
    crewball->setNeverInline();
    top->addEntry(crewball);

    SetupMenuValFloat *qnh_menu = SetupMenu::createQNHMenu(true);
    qnh_menu->setHelp("QNH pressure value as from next ATC");
	top->addEntry(qnh_menu);

	SetupMenuValFloat *afe = new SetupMenuValFloat("Airfield Elevation", "", nullptr, &airfield_elevation);
	afe->setHelp(
			"Airfield elevation in meters for QNH auto adjust");
	afe->setRotDynamic(3.0);
	top->addEntry(afe);

    if ( overload_alarm.get() ) {
        SetupMenuDisplay *ovl = new SetupMenuDisplay("Overload UTC, km/h", overload_ack_action);
        ovl->setHelp("The latest overload events: start, kind, peak G, peak IAS, duration. Press to acknowledge "
            "the alarm");
        top->addEntry(ovl);
    }

    SetupMenuDisplay *fbook = new SetupMenuDisplay("Flight Book UTC", flight_book_action);
    fbook->setHelp("The latest flights. Download up to 50 flights as a CSV file");
    top->addEntry(fbook);

    // Clear student mode, password correct
    if ((int)(password.get()) == 271) {
        student_mode.set(0);
        password.set(0);
    }
    // Student mode: Query password
    if (student_mode.get()) {
        SetupMenuValFloat* passw = new SetupMenuValFloat("Setup Password", "", nullptr, &password);
        passw->setPrecision(0);
        passw->setHelp("To exit from student mode enter setup password");
        passw->setTerminateMenu();
        top->addEntry(passw);
    } else {
        // Options Setup
        SetupMenu* opt = new SetupMenu("Options", options_menu_create);
        top->addEntry(opt);

        // System Setup
        SetupMenu* sy = new SetupMenu("System", system_menu_create);
        top->addEntry(sy);
    }
}



////////////////////////////////////
// Central menu creation
////////////////////////////////////


int SetupMenu::switch_alt_source(SetupMenuSelect* p) {
    if (alt_select.get() == ALT_BARO_SENSOR) {
        // point baro pressure input to publish pressure
        dynamic_cast<PressureSensor*>(baroSensor)->setNVSVar(&statp);
        dynamic_cast<PressureSensor*>(teSensor)->setNVSVar(nullptr);
    } else if (alt_select.get() == ALT_TE_SENSOR) {
        // suppress baro pressure input
        dynamic_cast<PressureSensor*>(baroSensor)->setNVSVar(nullptr);
        dynamic_cast<PressureSensor*>(teSensor)->setNVSVar(&statp);
    } else {
        // GPS sets the statp directly, suppress pressure input
        dynamic_cast<PressureSensor*>(baroSensor)->setNVSVar(nullptr);
        dynamic_cast<PressureSensor*>(teSensor)->setNVSVar(nullptr);
    }
    return 0;
}


SetupMenu* SetupMenu::createTopSetup() {
	const char *top_menu_name = "Setup";
	if (glider_type.get() != 1000 || ! S2F::isPolarEqualTo(0)) {
		top_menu_name =	Polars::getPolarName(Speed2Fly.getMyGliderIdx());
	}
	SetupMenu *setup = new  SetupMenu(top_menu_name, setup_create_root);
	return setup;
}


SetupMenu* SetupMenu::createFactorySetup() {
    sprintf(small_buf, "%s - %s", SetupCommon::getDefaultID(), FW_VERSION);
    SetupMenu *setup = new SetupMenu(small_buf, nullptr);

    SetupMenuValFloat *met_adj = SetupMenu::createVoltmeterAdjustMenu();
    setup->addEntry(met_adj);

    SetupMenuSelect *test = new SetupMenuSelect("CheckIt", RST_NONE, do_factory_test);
    test->addEntry("Display", 0);
    test->addEntry("Sensors", 1);
    test->addEntry("Audio", 6);
    if ( airspeed_sensor.get() == AirspeedSensor::ABPMRR || airspeed_sensor.get() == AirspeedSensor::TE4525 ) {
        test->addEntry("Select ABPMRR", 2);
        test->addEntry("Select TE4525", 3);
    }
    test->addEntry("Factory Reset", 4);
    test->addEntry("Clear NVS", 5);
    setup->addEntry(test);

    if ( imuSensor ) {
    	SetupMenuSelect* bias_zero = new SetupMenuSelect("IMU Biases", RST_NONE, imu_calib);
    	bias_zero->addEntry("Cancel");
    	if (asSensor) { // not needed on slave units (without airspeed sensor)
    	    bias_zero->addEntry("Acc Calib.", 3);
    	    bias_zero->addEntry("Acc Check", 6);
    	}
    	bias_zero->addEntry("Gyro Reset", 4);
    	bias_zero->addEntry("Acc Reset", 5);
    	setup->addEntry(bias_zero);
    }

    if (asSensor) { // slave units without airspeed sensor have no pneumatic ports
        SetupMenuDisplay *leak = new LeakTest("Leak Test");
        setup->addEntry(leak);
    }

    SetupMenuSelect* fa = new SetupMenuSelect("Exit", RST_NONE, exitFactoryMenu);
    fa->addEntry("Cancel");
    fa->addEntry("Exit");
    setup->addEntry(fa);
    return setup;
}

SetupMenuValFloat* SetupMenu::createQNHMenu(bool inln) {
    SetupMenuValFloat* qnh = new SetupMenuValFloat("QNH", "", inln ? nullptr : qnh_adj, &QNH, RST_NONE, true);
    qnh->setPrecision(qnh_unit.get() + 1);  // 1 decimal for hPa, 2 for inHg
    qnh->setTerminateMenu();
    qnh->setHelp("\n\nAdjust and confirm");
    return qnh;
}

SetupMenuValFloat* SetupMenu::createBallastMenu() {
    SetupMenuValFloat *bal = new SetupMenuValFloat("Ballast", "liter", water_adj, &ballast_kg, RST_NONE, true);
    bal->setHelp("Amount of water ballast added to the over all weight");
    bal->setPrecision(0);
    bal->setNeverInline();
    bal->setMax(polar_max_ballast.get());
    return bal;
}

SetupMenuValFloat* SetupMenu::createVoltmeterAdjustMenu() {
	SetupMenuValFloat *met_adj = new SetupMenuValFloat("Voltmeter Adjust", "%", factv_adj, &factory_volt_adjust, RST_NONE, true);
	met_adj->setHelp("Factory fine adjust voltmeter");
	met_adj->setNeverInline();
	return met_adj;
}

