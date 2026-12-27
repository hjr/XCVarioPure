/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "driver/gpio/S2fSwitch.h"

#include "driver/time/Clock.h"
#include "setup/CruiseMode.h"
#include "setup/SetupNG.h"
#include "screen/UiEvents.h"
#include "screen/DrawDisplay.h"
#include "sensor/imu/FlightAHRS.h"
#include "core/FlightPhaseSensor.h"
#include "core/FlightPhase.h"
#include "setup/SetupCommon.h"
#include "logdefnone.h"

#include <cmath>

// auto switch filters
static bool PhaseS2f();
static int sniff_level = SniffDetector::NORMAL;

S2fSwitch *S2FSWITCH = nullptr;

// clock tick timer (task context)
bool S2fSwitch::tick()
{
    // called every 10msec
    bool buttonRead = gpio_get_level(_sw) == _active_level; // gpio level 1 -- not pressed (open pull-up)

    // if ( _lastButtonRead != buttonRead ) {
    //     ESP_LOGI(FNAME, "crswitch %d", buttonRead);
    // }

    _debounce = (buttonRead == _lastButtonRead) ? (_debounce + 1) : 0;
    _lastButtonRead = buttonRead;

    if (_debounce < _dcount || buttonRead == _state)
    {
        if (_dcount > 3) {
            _dcount--;
        }
        return false;
    }
    _dcount = 15;

    // A valid edge detected
    _state = buttonRead;
    int gotEvent;
    ESP_LOGI(FNAME, "cruise_switch _state: %d", _state);
    if (s2f_switch_type.get() != S2F_HW_PUSH_BUTTON)
    {
        // switch
        if (_state)
        {
            gotEvent = ModeEvent(ModeEvent::MODE_S2F).raw; // Button state active
        }
        else
        {
            gotEvent = ModeEvent(ModeEvent::MODE_VARIO).raw;
        }
        xQueueSend(uiEventQueue, &gotEvent, 0);
    }
    else if (!_state)
    {
        // toggle straight when pressed
        gotEvent = ModeEvent(ModeEvent::MODE_TOGGLE).raw;
        xQueueSend(uiEventQueue, &gotEvent, 0);
    }

    return false;
}

S2fSwitch::S2fSwitch(gpio_num_t sw) :
    Clock_I(1),
    _sw(sw)
{
    // prepare switch gpio
    gpio_set_direction(_sw, GPIO_MODE_INPUT);
    gpio_set_pull_mode(_sw, GPIO_PULLUP_ONLY);

    // init button semantic
    updateSwitchSetup();

    if ( s2f_switch_type.get() == S2F_HW_SWITCH || s2f_switch_type.get() == S2F_HW_SWITCH_INVERTED ) {
        ESP_LOGI(FNAME, "Init CMode _state: %d", _state);
        CRMOD.setCMode(_state);
    }
}

S2fSwitch::~S2fSwitch()
{
    Clock::stop(this);
}

void S2fSwitch::updateSwitchSetup()
{
    // setup the switch
    _active_level = 0; // default for push button is "pushed"
    _state = _lastButtonRead = false; // init state is "Vario" (CMode == false)
    if (s2f_switch_type.get() != S2F_HW_PUSH_BUTTON) {
        // in case of a bistable switch set the initial Vario Mode accordingly
        _active_level = (s2f_switch_type.get() == S2F_HW_SWITCH_INVERTED) ? 1 : 0;
        _state = _lastButtonRead = gpio_get_level(_sw) == _active_level;  // first button state read
    }
    ESP_LOGI(FNAME, "updateSwitchSetup _state: %d", _state);
    if ((s2f_switch_type.get() != S2F_SWITCH_DISABLE)) {
        Clock::start(this);
    }
    else {
        Clock::stop(this);
    }

    // setup auto switches
    _auto_lag = 0;
    _auto_lag_vario = 0;
    _auto_state = CRMOD.getCMode(); // init event signalling state
    CRMOD.unlockCMode();
    switch (s2f_switch_mode.get())
    {
    case AM_AUTOSPEED:
    case AM_FLAP:
    case AM_AHRS:
    case AM_AUTO_EARLY:
    case AM_AUTO:
    case AM_AUTO_LATE:
        // a client has no flight phase: it follows the master's cruise mode
        sniff_level = s2f_switch_mode.get() >= AM_AUTO_EARLY ? s2f_switch_mode.get() - AM_AUTO_EARLY
            : (int)SniffDetector::NORMAL;
        _auto_lag = SniffDetector::LEVEL[sniff_level].lag_s2f;
        _auto_lag_vario = SniffDetector::LEVEL[sniff_level].lag_vario;
        auto_plug = SetupCommon::isClient() ? nullptr : PhaseS2f;
        break;
    case AM_VARIO:
    case AM_S2F:
        CRMOD.lockTo(s2f_switch_mode.get()==AM_S2F);
        [[fallthrough]];
    case AM_MANUALLY:
    default:
        auto_plug = nullptr; // alias "external", event propagation is intrinsic
        break;
    }
}

// 0/false ~ open, 1/true ~ closed
bool S2fSwitch::getRawState()
{
    return _active_level ^ _state;
}

//////////////
// auto switch filter

// S2F in straight flight after the release: vario on ground, in the launch and the approach, when turning, while
// sniffing and in ridge and wave. The circling phase itself comes too late for the switch: its end is known 10 s
// after it (RESULTS-2026-12-27-s2f-switch.md)
bool PhaseS2f()
{
    const Phase p = flightPhase.phase();
    return flightPhaseSensor && ahrsSensor && FlightPhase::freeFlight(p) && p != Phase::RIDGE && p != Phase::WAVE
        && std::fabs(Units::deg_to_rad(ahrsSensor->getCircleOmegaENUDeg())) < SniffDetector::STRAIGHT
        && ! flightPhaseSensor->sniffing(sniff_level);
}

// call once a second
void S2fSwitch::checkCruiseMode()
{
    if (auto_plug)
    {
        bool cm = (*auto_plug)();
        // an auto switch decision can be reverted before becoming effective
        // when e.g. the criterion toggles in the defined auto lag duration
        if (cm != _auto_state)
        {
            // if (_lag_counter == (_auto_lag / (_auto_state ? 2 : 1))) // go twice as fast into vario mode, as out of it
            if (_lag_counter == (cm ? _auto_lag : _auto_lag_vario))
            {
                _auto_state = cm;
                ESP_LOGI(FNAME, "New S2F auto mode: %d", cm);
                int gotEvent = ModeEvent(cm ? ModeEvent::MODE_S2F : ModeEvent::MODE_VARIO).raw;
                xQueueSend(uiEventQueue, &gotEvent, 0);
            }
            _lag_counter++;
        }
        else
        {
            _lag_counter = 0;
        }
    }
}
