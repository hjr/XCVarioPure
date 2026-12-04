/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

// Full screen UI of the online update boot mode. All drawing happens in tick(),
// rotary callbacks only change state.

#pragma once

#include "setup/primitive/SetupMenuDisplay.h"
#include "driver/time/ClockIntf.h"
#include "OnlineUpdate.h"

#include <atomic>

class OnlineUpdateScreen final : public SetupMenuDisplay, public Clock_I
{
public:
    OnlineUpdateScreen();
    ~OnlineUpdateScreen();
    void display(int mode = 0) override;
    void rot(int count) override;
    void press() override;
    void longPress() override;
    void escape() override { longPress(); }
    bool tick() override;

private:
    void drawState(OnlineUpdate::Phase ph);
    void drawOffers();
    int nrSelectable() const;  // installable offers + "Cancel"
    int offerOfRow(int row) const; // offer index of a selectable row, -1 for "Cancel"

    std::atomic<int> _sel{0};
    std::atomic<bool> _dirty{true};
    std::atomic<bool> _confirm{false};   // second press on a downgrade
    std::atomic<bool> _leave{false};     // reboot requested
    OnlineUpdate::Phase _drawn = OnlineUpdate::Phase::IDLE;
    int _drawn_progress = -1;
    int _end_count = 0;                  // ticks until reboot after DONE
};
