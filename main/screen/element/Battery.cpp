/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "Battery.h"

#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "setup/SetupNG.h"
#include "math/Floats.h"

#include "logdefnone.h"

#include <algorithm>



Battery::Battery(int16_t cx, int16_t cy) :
    ScreenElement(cx, cy)
{
    _bbox = { Point(_ref.x-36, _ref.y-19), Point(55, 18) };
}

// below the red level the battery flashes, every other call shows it
void Battery::draw(float volt)
{
    const bool blank = volt < bat_red_volt.get() && !_blank;
    int chargev = fast_iroundf(volt * 10.f);
    if ( blank == _blank && _charge == chargev ) {
        return;
    }
    _blank = blank;
    _charge = chargev;
    invalidate();
}

void Battery::paint(const BoundingBox &area) const
{
    if ( _blank || _charge < 0 ) {
        return;
    }
    float chargef = _charge / 10.0f;

    int chargep = (int)((chargef - bat_low_volt.get())*100)/( bat_full_volt.get() - bat_low_volt.get());
    ESP_LOGI(FNAME,"Charge: %d , Volt: %.1f V, Delta %.1f V", chargep, chargef, (bat_full_volt.get() - bat_low_volt.get()) );

    chargep = std::clamp(chargep, 0, 100);
    char buf[32];
    char unit;
    if ( battery_display.get() == BAT_PERCENTAGE ){
        Lcd.setColor(COLOR_HEADER);
        Lcd.drawFrame(_ref.x-29, _ref.y-19, 43, 18); // Bat body square
        Lcd.fillRect(_ref.x+14, _ref.y-14, 3, 6); // Bat pluspole pimple
        float v_red    = bat_red_volt.get();
        float v_yellow = bat_yellow_volt.get();
        if (v_yellow < v_red)
            v_yellow = v_red;
        if (chargef >= v_yellow) {
            Lcd.setColor(DARK_GREY);  // gray = moderate to full 
        } else if (chargef >= v_red) {
            Lcd.setColor(COLOR_YELLOW); // yellow = critical to moderate
        } else {
            Lcd.setColor(COLOR_RED);    // red = empty to critical
        }
        int chgpos=(chargep*39)/100;
        if(chgpos <= 4) {
            chgpos = 4;
        }
        Lcd.fillRect(_ref.x-29+2, _ref.y-17, chgpos, 15);  // Bat charge state
        Lcd.setFont(Font::Sans17);
        Lcd.setColor(COLOR_WGREY);
        sprintf(buf, "%3d", chargep);
        unit = '%';
    }
    else {
        Lcd.setColor(COLOR_WGREY);
        Lcd.setFont(Font::Sans20);
        sprintf(buf, "%2.1f", chargef);
        unit = 'V';
    }

    // draw value and unit
    Lcd.drawText(_ref.x - Lcd.textWidth(buf), _ref.y, buf); // ends at the reference point
    Lcd.setFont(Font::Sans17);
    Lcd.setColor(COLOR_HEADER);
    const char str[2] = {unit, 0};
    Lcd.drawText(_ref.x, _ref.y, str);
}

void Battery::update(uint32_t tick)
{
    if ( !(tick % 15) ) {
        draw(battery_voltage.get());
    }
}
