/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "OnlineUpdateScreen.h"

#include "driver/time/Clock.h"
#include "AdaptUGC.h"
#include "Colors.h"
#include "version.h"
#include "logdef.h"

#include <esp_system.h>
#include <cstdio>

extern AdaptUGC *MYUCG;

using namespace OnlineUpdate;

namespace {
constexpr int TICK_MULT = 20;        // Clock atom 10 ms -> 200 ms
constexpr int REBOOT_TICKS = 15;     // 3 s
constexpr int LIST_LINE = 3;         // first line of the offer list
}

OnlineUpdateScreen::OnlineUpdateScreen() :
    SetupMenuDisplay(""),
    Clock_I(TICK_MULT)
{
}

OnlineUpdateScreen::~OnlineUpdateScreen()
{
    Clock::stop(this);
}

void OnlineUpdateScreen::display(int)
{
    clear();
    MYUCG->setFont(ucg_font_fub14_hr, true);
    MYUCG->setColor(COLOR_WHITE);
    menuPrintLn("Online Update", 0, 30);
    char txt[40];
    snprintf(txt, sizeof(txt), "Running %.24s", FW_VERSION);
    menuPrintLn(txt, 1);
    Client::instance().startCheck();
    Clock::start(this);
}

int OnlineUpdateScreen::nrSelectable() const
{
    int n = 1; // Cancel
    for (const auto &o : Client::instance().offers()) {
        n += o.installable ? 1 : 0;
    }
    return n;
}

int OnlineUpdateScreen::offerOfRow(int row) const
{
    const auto &offers = Client::instance().offers();
    for (int i = 0; i < (int)offers.size(); i++) {
        if (offers[i].installable && row-- == 0) {
            return i;
        }
    }
    return -1;
}

void OnlineUpdateScreen::rot(int count)
{
    if (Client::instance().phase() != Phase::SELECT) {
        return;
    }
    int n = nrSelectable();
    int s = _sel + (count > 0 ? 1 : -1);
    _sel = (s < 0) ? 0 : (s >= n ? n - 1 : s);
    _confirm = false;
    _dirty = true;
}

void OnlineUpdateScreen::press()
{
    Client &cl = Client::instance();
    switch (cl.phase()) {
    case Phase::SELECT: {
        int idx = offerOfRow(_sel);
        if (idx < 0) {
            _leave = true; // Cancel
        } else if (cl.offers()[idx].downgrade && !_confirm) {
            _confirm = true;
            _dirty = true;
        } else {
            cl.install(idx);
        }
        break;
    }
    case Phase::NOTHING:
    case Phase::FAILED:
        _leave = true;
        break;
    default:
        break; // busy, no interruption
    }
}

void OnlineUpdateScreen::longPress()
{
    Phase ph = Client::instance().phase();
    if (ph != Phase::DOWNLOADING && ph != Phase::VERIFYING && ph != Phase::DONE) {
        _leave = true;
    }
}

static void setRowColor(bool selected)
{
    if (selected) {
        MYUCG->setColor(COLOR_GREEN);
    } else {
        MYUCG->setColor(COLOR_WHITE);
    }
}

void OnlineUpdateScreen::drawOffers()
{
    const auto &offers = Client::instance().offers();
    char txt[48];
    int line = LIST_LINE;
    for (int l = LIST_LINE; l < maxLines(); l++) {
        menuClearLn(l);
    }
    int row = 0;
    for (const auto &o : offers) {
        if (!o.installable) {
            continue;
        }
        snprintf(txt, sizeof(txt), "%c %.10s %.12s", row == _sel ? '>' : ' ', o.version.c_str(), o.title.c_str());
        setRowColor(row == _sel);
        menuPrintLn(txt, line++);
        row++;
    }
    setRowColor(row == _sel);
    snprintf(txt, sizeof(txt), "%c Cancel", row == _sel ? '>' : ' ');
    menuPrintLn(txt, line++);
    MYUCG->setColor(COLOR_WHITE);

    int sel = offerOfRow(_sel);
    if (sel >= 0 && !offers[sel].date.empty()) {
        snprintf(txt, sizeof(txt), "  built %.10s", offers[sel].date.c_str());
        menuPrintLn(txt, line++);
    }

    // peripherals this firmware cannot install yet, just inform
    line++;
    for (const auto &o : offers) {
        if (o.installable) {
            continue;
        }
        snprintf(txt, sizeof(txt), "%.8s %.8s available", o.product == PRODUCT_MAGSENS ? "MagSens" : o.product.c_str(), o.version.c_str());
        menuPrintLn(txt, line++);
        menuPrintLn(" install via web upload", line++);
    }

    if (_confirm) {
        menuPrintLn("Downgrade! Press again", maxLines() - 1);
    } else if (sel >= 0 && offers[sel].kind == "mandatory") {
        menuPrintLn("Mandatory update", maxLines() - 1);
    } else {
        const char *m = Client::instance().message();
        if (m[0]) {
            menuPrintLn(m, maxLines() - 1);
        }
    }
}

void OnlineUpdateScreen::drawState(Phase ph)
{
    Client &cl = Client::instance();
    char txt[48];
    for (int l = 2; l < maxLines(); l++) {
        menuClearLn(l);
    }
    switch (ph) {
    case Phase::CONNECTING:
        menuPrintLn("Connecting to", 2);
        snprintf(txt, sizeof(txt), " %.30s", cl.ssid());
        menuPrintLn(txt, 3);
        break;
    case Phase::QUERYING:
        menuPrintLn("Asking xcvario.com", 2);
        break;
    case Phase::SELECT:
        menuPrintLn("Select update:", 2);
        drawOffers();
        break;
    case Phase::NOTHING:
        menuPrintLn(cl.message(), 3);
        menuPrintLn("Press to restart", 5);
        break;
    case Phase::DOWNLOADING:
        menuPrintLn("Downloading", 2);
        break;
    case Phase::VERIFYING:
        menuPrintLn("Verifying signature", 2);
        break;
    case Phase::DONE:
        MYUCG->setColor(COLOR_GREEN);
        snprintf(txt, sizeof(txt), "Installed %.24s", cl.message());
        menuPrintLn(txt, 3);
        MYUCG->setColor(COLOR_WHITE);
        menuPrintLn("Rebooting ...", 5);
        break;
    case Phase::FAILED:
        MYUCG->setColor(COLOR_RED);
        menuPrintLn("Update failed:", 2);
        MYUCG->setColor(COLOR_WHITE);
        menuPrintLn(cl.message(), 3);
        menuPrintLn("Firmware unchanged", 5);
        menuPrintLn("Press to restart", 6);
        break;
    default:
        break;
    }
}

bool OnlineUpdateScreen::tick()
{
    if (_leave) {
        Clock::stop(this);
        esp_restart(); // boots back into normal operation, software_update is reset already
        return true;
    }

    Client &cl = Client::instance();
    Phase ph = cl.phase();
    if (ph != _drawn || (_dirty && ph == Phase::SELECT)) {
        _dirty = false;
        drawState(ph);
        _drawn = ph;
        _drawn_progress = -1;
    }
    if (ph == Phase::DOWNLOADING && cl.progress() != _drawn_progress) {
        _drawn_progress = cl.progress();
        char txt[24];
        snprintf(txt, sizeof(txt), "Progress: %d %%  ", _drawn_progress);
        menuPrintLn(txt, 4);
    }
    if (ph == Phase::DONE && ++_end_count > REBOOT_TICKS) {
        _leave = true;
    }
    return false;
}
