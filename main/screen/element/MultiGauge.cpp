/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "MultiGauge.h"

#include "Altimeter.h"
#include "Colors.h"
#include "math/Floats.h"
#include "setup/SetupNG.h"
#include "math/Units.h"
#include "Atmosphere.h"
#include "AdaptUGC.h"
#include "logdefnone.h"

#include <cstdio>
#include <cstring>


extern AdaptUGC *MYUCG;

constexpr int scale[] = { 1, 10, 100, 1000 }; // mantissa length right of the comma

MultiGauge::MultiGauge(int16_t cx, int16_t cy, MultiDisplay d, bool l) :
    ScreenElement(cx, cy),
    _display(d),
    _large(l)
{
    update_nvs();
    _bbox = valueBox().unite(unitBox()).unite(modeBox());
}

void MultiGauge::setDisplay(MultiDisplay d)
{
    if ( d != _display ) {
        invalidate();
    }
    _display = d;
    update_nvs();
}

BoundingBox MultiGauge::valueBox() const
{
    if ( _large ) {
        return BoundingBox::ofText(_ref.x - 100, _ref.y, 101, AdaptUGC::fontBoxHeight(ucg_font_fub25_hn));
    }
    return BoundingBox::ofText(_ref.x - 80, _ref.y, 81, AdaptUGC::fontBoxHeight(ucg_font_fub20_hn));
}

BoundingBox MultiGauge::unitBox() const
{
    const int16_t h = AdaptUGC::fontBoxHeight(ucg_font_fub11_hr);
    return BoundingBox::ofText(_ref.x + 2, _ref.y - (_large ? 3 : 12), 42, h);
}

BoundingBox MultiGauge::modeBox() const
{
    const int16_t h = AdaptUGC::fontBoxHeight(ucg_font_fub11_hr);
    if ( _large ) {
        return BoundingBox::ofText(_ref.x + 2, _ref.y - 17, 42, h);
    }
    return BoundingBox::ofText(1, _ref.y + 18, 42, h);
}

void MultiGauge::showMode(bool show)
{
    if ( show != _show_mode ) {
        _show_mode = show;
        damage(modeBox());
    }
}

// accepts speed in kmh IAS/TAS, translates into configured unit
// right-aligned to value
void MultiGauge::draw()
{
    float fval = 0;
    int precision = 0; // 10^precision; only 0, 1, 2, 3 are supported
    if ( ! _nvsvar->getValid() ) {
        _dirty = true;
    }
    else {
        switch (_display) {
        case GAUGE_IAS_SPEED:
            [[fallthrough]];
        case GAUGE_TAS_SPEED:
            [[fallthrough]];
        case GAUGE_GND_SPEED:
            [[fallthrough]];
        case GAUGE_S2F:
            fval = SpeedUnit->apply(_nvsvar->get());
            break;
        case GAUGE_NETTO:
            fval = VarioUnit->apply(_nvsvar->get());
            if (fval < 10.f) { precision = 1; }
            break;
        case GAUGE_OAT:
            fval = TempUnit->apply(_nvsvar->get());
            if ( TempUnit == &Units::celsius ) { precision = 1; }
            break;
        case GAUGE_SLIP:
            precision = 1;
            [[fallthrough]];
        case GAUGE_HEADING:
            fval = Units::rad_to_deg(_nvsvar->get());
            break;
        case GAUGE_MC:
            fval = VarioUnit->apply(_nvsvar->get());
            if (fval < 10.f) { precision = 1; }
            break;
        case GAUGE_ALTIMETER:
            fval = AltUnit->apply(_nvsvar->get());
            if (alt_display_mode.get() == Altimeter::MODE_QFE) { fval -= airfield_elevation.get(); }
            break;
        default:
            precision = 2;
            fval = _nvsvar->get();
            break;
        }
    }
    int val = fast_iroundf(fval * scale[precision]);

    if (val_prev == val && ! _dirty) { return; }
    ESP_LOGI(FNAME, "draw val %d (old: %d)", val, val_prev);

    char str[sizeof(_text)] = {"---"};
    if (_nvsvar->getValid()) {
        if (precision > 0) {
            snprintf(str, sizeof(str), "%.*f", precision, fval);
        } else {
            // here we have only positive values
            if ( val >= 0 ) {
                snprintf(str, sizeof(str), "%3d", val);
            }
        }
    } else {
        ESP_LOGI(FNAME, "nvs val not valid");
    }
    if ( std::strcmp(str, _text) != 0 ) {
        std::strcpy(_text, str);
        damage(valueBox());
    }

    val_prev = val;
    _dirty = false;
}

void MultiGauge::paint(const BoundingBox &area) const
{
    if ( _large ) {
        MYUCG->setFont(ucg_font_fub25_hn, true);
    } else {
        MYUCG->setFont(ucg_font_fub20_hn, true);
    }
    MYUCG->setFontPosBottom();
    MYUCG->setColor(COLOR_WGREY);
    MYUCG->setPrintPos(_ref.x - MYUCG->getStrWidth(_text), _ref.y);
    MYUCG->print(_text);
    paintUnit();
}

void MultiGauge::paintUnit() const
{
    MYUCG->setFont(ucg_font_fub11_hr);
    MYUCG->setColor( COLOR_HEADER );
    const char *unit_str = "";
    const char *mode_str = "";
    switch (_display) {
    case GAUGE_GND_SPEED:
        mode_str = "GndV";
        [[fallthrough]];
    case GAUGE_S2F:
        if (*mode_str=='\0') mode_str = "S2F";
        [[fallthrough]];
    case GAUGE_IAS_SPEED:
        if (*mode_str=='\0') mode_str = "IAS";
        [[fallthrough]];
    case GAUGE_TAS_SPEED:
        if (*mode_str=='\0') mode_str = "TAS";
        unit_str = SpeedUnit->getName();
        break;
    case GAUGE_NETTO:
        mode_str = "NET";
        unit_str = VarioUnit->getName();
        break;
    case GAUGE_OAT:
        mode_str = "OAT";
        unit_str = TempUnit->getName();
        break;
    case GAUGE_HEADING:
        mode_str = "HDG";
        [[fallthrough]];
    case GAUGE_SLIP:
        if (*mode_str=='\0') mode_str = "SLIP";
        unit_str = "deg";
        break;
    case GAUGE_MC:
        unit_str = "MC";
        break;
    case GAUGE_ALTIMETER:
        if (alt_display_mode.get() == Altimeter::MODE_QFE) {
            mode_str = "QFE";
        }
        else if (alt_display_mode.get() == Altimeter::MODE_QNH) {
            mode_str = "QNH";
        }
        unit_str = AltUnit->getName();
        if (AltUnit == &Units::flightlevel) {
            mode_str = "ISA";
        }
        break;
    default:
        break;
    }
    if ( _large ) {
        MYUCG->setPrintPos(_ref.x+3,_ref.y-3);
        MYUCG->print(unit_str);
        MYUCG->setPrintPos(_ref.x+3,_ref.y-17);
    } else {
        MYUCG->setPrintPos(_ref.x+3,_ref.y-12);
        MYUCG->print(unit_str);
        MYUCG->setPrintPos(4, _ref.y + 18);
    }
    if ( _show_mode ) {
        MYUCG->print(mode_str);
    }
}


void MultiGauge::update_nvs()
{
    switch (_display) {
    case GAUGE_IAS_SPEED:
        _nvsvar = &ias;
        break;
    case GAUGE_TAS_SPEED:
        _nvsvar = &tas;
        break;
    case GAUGE_GND_SPEED:
        _nvsvar = &gnd_speed;
        break;
    case GAUGE_S2F:
        _nvsvar = &s2f_ideal;
        break;
    case GAUGE_NETTO:
        _nvsvar = &te_netto;
        break;
    case GAUGE_HEADING:
        _nvsvar = &heading_tru;
        break;
    case GAUGE_OAT:
        _nvsvar = &OAT;
        break;
    case GAUGE_SLIP:
        _nvsvar = &slip_angle;
        break;
    case GAUGE_MC:
        _nvsvar = &MC;
        break;
    case GAUGE_ALTIMETER:
        _nvsvar = &altitude;
        break;
    case GAUGE_DEBUG:
        _nvsvar = &debugvar;
        break;
    // case GAUGE_TRACK:
    // 	_nvsvar = &;
    // 	break;
    default:
        _nvsvar = &ias;
        break;
    }
}