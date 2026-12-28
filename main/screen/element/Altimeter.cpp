/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "Altimeter.h"

#include "driver/display/Colors.h"
#include "math/Floats.h"
#include "math/Units.h"
#include "driver/display/Lcd.h"
#include "setup/SetupNG.h"
#include "logdefnone.h"

#include <cstdio>
#include <cstring>
#include <algorithm>


static const Units::unit_t* AU[] = { &Units::meter, &Units::foot, &Units::flightlevel };
static const int16_t QantTable[] = { 0, 2, 5, 10, 20 };

Altimeter::Altimeter(int16_t cx, int16_t cy, bool big) :
    ScreenElement(cx, cy),
    _aattr(big ? 0 : ATTR_SMALL)
{
    if ( _aattr & ATTR_SMALL ) {
        Lcd.setFont(Font::Sans28);
    } else {
        Lcd.setFont(Font::Sans32);
    }
    _char_width = Lcd.textWidth("2");
    _char_height = Lcd.font().height() - ((_aattr&ATTR_SMALL) ? 2 : 4);
    _unit = _unit_drawn = (alt_unit_t)alt_unit.get();
    _bbox = valueBox().unite(unitBox());
}

BoundingBox Altimeter::valueBox() const
{
    if ( _aattr & ATTR_SMALL ) {
        return BoundingBox(_ref.x - 7 * _char_width, _ref.y - _char_height * 1.2f, 7 * _char_width + 1, _char_height * 1.2f + 2);
    }
    return BoundingBox(_ref.x - 7 * _char_width, _ref.y - _char_height * 1.4f, 7 * _char_width + 1, _char_height * 1.9f + 1);
}

BoundingBox Altimeter::rollBox() const
{
    BoundingBox box = valueBox();
    box.origin.x = _ref.x - 3 * _char_width;
    box.size.x = 3 * _char_width + 1;
    return box;
}

BoundingBox Altimeter::unitBox() const
{
    const int16_t h = Font::Sans17.height();
    if ( _aattr & ATTR_SMALL ) {
        return BoundingBox::ofText(_ref.x + 2, _ref.y, 30, h).unite(BoundingBox::ofText(1, _ref.y - _char_height - 2, 45, h));
    }
    return BoundingBox::ofText(_ref.x + 4, _ref.y + 3 - 16, 60, h).unite(BoundingBox::ofText(_ref.x + 4, _ref.y + 3 + 16, 60, h));
}

void Altimeter::paintUnit() const
{
    // 'm', 'ft', ..
    Lcd.setFont(Font::Sans17);
    Lcd.setTextAlign(TextAlign::Bottom);
    Lcd.setColor(COLOR_HEADER);
    Lcd.drawText(_ref.x + ((_aattr&ATTR_SMALL) ? 3 : 5), _ref.y+ ((_aattr&ATTR_SMALL) ? 0 : 3+16), AU[(int)_unit_drawn]->getName()); // e.g. 'm', 'ft' ..

    // QNH, QFE
    const char *dmode = "";
    if (_isa_alt) {
        dmode = "STD";
    }
    else if (alt_display_mode.get() == MODE_QFE) {
        dmode = "QFE";
    }
    else if (alt_display_mode.get() == MODE_QNH) {
        dmode = "QNH";
    }
    if ( ! (_aattr & ATTR_SMALL) ) {
        Lcd.drawText(_ref.x+5, _ref.y+3, dmode);
    } else {
        Lcd.drawText(4, _ref.y - _char_height - 2, dmode);
    }

    if ( _aattr & ATTR_SMALL ) {
        return; // no more in small mode
    }

    // QNH number
    char s[16];
    pascal_t qnh = QNH.get();
    if( _isa_alt ) {
        qnh = Units::P0;
    }
    qnh = PressureUnit->apply(qnh);
    if( qnh_unit.get() == QNH_INHG )
        sprintf(s, "%.2f", qnh);
    else
        sprintf(s, "%d", fast_iroundf_positive(qnh));
    Lcd.setColor(COLOR_WGREY);
    Lcd.drawText(_ref.x+5, _ref.y+3-16, s);
}


// right-aligned to value, unit optional behind
// altidude >0 and <0 are displayed correctly with last two digits rolling accoring to their fraction to the right
// > [m] QNH
void Altimeter::draw(meter_t alt_input)
{
    // ESP_LOGI(FNAME,"draw alt %f", altitude);

    if ( ((alt_unit_t)alt_unit.get() == alt_unit_t::ALT_UNIT_FL)
        || ((fl_auto_transition.get() == 1)
            && ((int)Units::pipe(alt_input, Units::flightlevel) + int(_isa_alt) > transition_alt.get())) ) {
        // FL, always standard or above transition altitude
        _isa_alt = true; // -> show alitude in FL
    } else {
        _isa_alt = false;
    }

    // check on the rendered value for change
    // apply mode
    ESP_LOGI(FNAME,"A1 %f", alt_input);
    // a bit lowpass make sense, any jitter would mess up tape display readability
    meter_t altitude = _alt_lpf.filter(_isa_alt ? altitude_isa.get() : alt_input);
    ESP_LOGI(FNAME,"A2 %f", altitude);
    if (alt_display_mode.get() == MODE_QFE)
    {
        altitude -= airfield_elevation.get();
    }

    // moment to take over a changed unit, or quant
    if (_dirty)
    {
        // copy unit
        _unit = _unit_drawn = (alt_unit_t)alt_unit.get();

        // decode quantization
        _quant = QantTable[std::clamp(alt_quantization.get(), 0, 4)];
    }

    // unit conversion
    alt_unit_t unitalt = _unit;
    if (_isa_alt)  // respect autotransition switch
    {
        unitalt = alt_unit_t::ALT_UNIT_FL;
    }
    if (_unit_drawn != unitalt || _dirty)  // update unit display on an autotransition
    {
        _unit_drawn = unitalt;
        _dirty = true;  // need to draw all figures
        damage(unitBox());
    }
    altitude = _isa_alt ? Units::flightlevel.apply(altitude) : AltUnit->apply(altitude);
    ESP_LOGI(FNAME,"A3 %f", altitude);
    int alt = (int)(altitude);

    // track quantization
    int used_quant = _quant;
    if (unitalt == alt_unit_t::ALT_UNIT_FL)
    {                   // may change dynamically in case of autotransition enabled
        used_quant = 1; // we use 1 for FL, this rolls smooth as slowly
    }
    // check dirty according to used quantization
    if (used_quant) {
        alt = (int)(altitude * (20.0 / used_quant)); // respect difference according to choosen quantisation
    }

    //////////////////////
    // finally the dirty criterion
    if (_has_value && alt == _alt_prev && !_dirty) { return; }
    _alt_prev = alt;

    char lead[sizeof(_lead_prev)];
    split(altitude, used_quant, lead);
    if ( !_has_value || _dirty || !used_quant || used_quant != _used_quant || std::strcmp(lead, _lead_prev) != 0 ) {
        damage(valueBox());
    }
    else {
        damage(rollBox());
    }
    std::strcpy(_lead_prev, lead);
    _altitude = altitude;
    _used_quant = used_quant;
    _has_value = true;
    _dirty = false;
}

// the leading digits that do not roll, returns the number of rolling digits behind
int Altimeter::split(float altitude, int used_quant, char *lead) const
{
    sprintf(lead, "%03d", fast_iroundf(altitude)); // need the string with at least three digits !!
    if ( !used_quant ) {
        return 0;
    }
    int len = std::strlen(lead);
    int nr_rolling_digits = (used_quant > 9) ? 2 : 1; // maximum two rolling last digits
    meter_t alt_f = std::abs(altitude);
    int alt = (int)(alt_f);
    alt = ((alt + used_quant / 2) / used_quant) * used_quant;
    int mod = (nr_rolling_digits == 2) ? 100 : 10;
    int alt_leadpart = alt / (mod * 10);
    lead[len - nr_rolling_digits] = '\0';
    len -= nr_rolling_digits;
    int rollover = ((int)(alt_f) % mod) / (mod / 10);
    if ((rollover < 1 && alt_leadpart != 0) || (rollover > 8))
    {
        // the leading digit rolls as well
        nr_rolling_digits++;
        lead[len - 1] = '\0';
    }
    return nr_rolling_digits;
}

void Altimeter::paint(const BoundingBox &area) const
{
    if ( unitBox().intersects(area) ) {
        paintUnit();
    }
    if ( _has_value && valueBox().intersects(area) ) {
        paintValue();
    }
}

void Altimeter::paintValue() const
{
    const float altitude = _altitude;
    const int used_quant = _used_quant;
    if ( _aattr & ATTR_SMALL ) {
        Lcd.setFont(Font::Sans28);
    } else {
        Lcd.setFont(Font::Sans32);
    }
    Lcd.setColor(COLOR_WGREY);

    char s[32];
    const int nr_digits = split(altitude, used_quant, s);
    if (!used_quant)
    {
        // Plain plot of altitude for m and ft
        sprintf(s, "%d", fast_iroundf(altitude));
        Lcd.drawText(_ref.x - Lcd.textWidth(s), _ref.y, s);
        return;
    }

    // Modifications on altitude string when quantization is set
    // for meter and feet
    int nr_rolling_digits = (used_quant > 9) ? 2 : 1; // maximum two rolling last digits
    if ( _aattr & ATTR_SMALL ) {
        Lcd.setClip(BoundingBox(_ref.x - 4*_char_width, _ref.y - _char_height*1.1, 4*_char_width, _char_height*1.1));
    }

    // Quantized altitude, strip and save sign
    meter_t alt_f = std::abs(altitude);           // float altitude w/o sign
    int sign = std::signbit(altitude) ? -1 : 1; // interger sign of the altitude
    int alt = (int)(alt_f);                         // to integer truncated altitude
    alt = ((alt + used_quant / 2) / used_quant) * used_quant;
    meter_t fraction = (alt_f + used_quant / 2 - alt) / used_quant;
    int mod = (nr_rolling_digits == 2) ? 100 : 10; // mod = pow10(nr_rolling_digits);

    // move last used_quant digit(s)
    int base = mod / 10;
    int lastdigit = alt % mod;
    int16_t m = sign * ((1.f - fraction) * _char_height - _char_height / 2); // to pixel offest
    int16_t xp = _ref.x - nr_rolling_digits * _char_width;
    if (!(_aattr&ATTR_SMALL)) Lcd.setClip(BoundingBox(xp, _ref.y - _char_height * 1.35, _char_width * nr_rolling_digits - 1, _char_height * 1.8)); // space to get 2 digits displayed uncut
    char tmp[32];
    sprintf(tmp, "%0*u", nr_rolling_digits, abs((lastdigit + (sign * used_quant)) % mod));
    Lcd.drawText(xp, _ref.y - m - _char_height, tmp); // one above
    sprintf(tmp, "%0*u", nr_rolling_digits, lastdigit);
    Lcd.drawText(xp, _ref.y - m, tmp);
    sprintf(tmp, "%0*u", nr_rolling_digits, abs((lastdigit + mod - (sign * used_quant)) % mod));
    Lcd.drawText(xp, _ref.y - m + _char_height, tmp); // one below
    if (!(_aattr&ATTR_SMALL)) Lcd.undoClip();

    // Roll leading digit independant of quant setting in 2 * (mod/10) range
    if (nr_digits > nr_rolling_digits)
    {
        int lead_quant = 2 * base; // eg. 2 for Q=1 and Q=5
        // Re-Quantized leading altitude part
        fraction = (float)((int)((alt_f + base) * 10) % (mod * 10)) / (lead_quant * 10);
        int16_t m = sign * fraction * _char_height; // to pixel offest
        int lead_digit = ((alt + lead_quant) / mod) % 10;
        xp -= _char_width;   // one to the left

        if (!(_aattr&ATTR_SMALL)) Lcd.setClip(BoundingBox(xp, _ref.y - _char_height, _char_width - 1, _char_height - 1));
        Lcd.printText(xp, _ref.y + m - _char_height, "%d", lead_digit); // one above
        Lcd.printText(xp, _ref.y + m, "%d", (lead_digit + 9) % 10);
        if (!(_aattr&ATTR_SMALL)) Lcd.undoClip();
    }
    Lcd.drawText(_ref.x - Lcd.textWidth(s) - nr_digits * _char_width, _ref.y, s);

    if ( _aattr & ATTR_SMALL ) {
        Lcd.undoClip();
    }
}

void Altimeter::update(uint32_t tick)
{
    draw(altitude.get());
}
