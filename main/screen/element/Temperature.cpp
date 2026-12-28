/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "Temperature.h"

#include "sensor/imu/ImuSensor.h"
#include "setup/SetupNG.h"
#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "logdefnone.h"

#include <cstdio>


void Temperature::draw(temp_status_t mputemp)
{
    float t = OAT.getValid() ? OAT.get() : -1000.f; // invalid value to trigger the "---" display

    bool changed = std::abs(t - _temp) > 0.1;
    if (changed || mputemp != _imut || _dirty) {
        if (changed || _dirty) {
            _temp = t;
            if (_large) {
                Lcd.setFont(Font::Sans28);
            } else {
                Lcd.setFont(Font::Sans18);
            }
            char s[32];
            if (t != -1000.f) {
                float tu = std::roundf(TempUnit->apply(t) * 10.f) / 10.f;
                if (tu < -0.05f) {
                    Lcd.setColor(COLOR_BBLUE);
                } else {
                    Lcd.setColor(COLOR_WGREY);
                }
                tu = std::fabsf(tu);
                if ( tu < 100.f ) {
                    std::sprintf(s, "  %.1f ", tu);
                } else {
                    std::sprintf(s, "  %.0f ", tu);
                }
            } else {
                strcpy(s, "     --- ");
                Lcd.setColor(COLOR_WGREY);
            }
            ESP_LOGI(FNAME,"drawTemperature: %d,%d %s", _ref.x, _ref.y, s);
            int16_t fl = Lcd.textWidth(s);
            Lcd.drawText(_ref.x + _x_offset - fl, _ref.y - (_large ? 0 : 7), s);
        }
        // the number overlapps the little ° symbol, so alway repaint
    // }
    // if ( mputemp != _imut || _dirty ) {
        _imut = mputemp;

        // Color of unit shows if MPU silicon temperature is locked, too high or too low
        switch (mputemp) {
            case temp_status_t::MPU_T_LOCKED:
                Lcd.setColor(COLOR_HEADER);
                break;
            case temp_status_t::MPU_T_LOW:
                Lcd.setColor(COLOR_LBLUE);
                break;
            case temp_status_t::MPU_T_HIGH:
                Lcd.setColor(COLOR_RED);
                break;
            default:
                Lcd.setColor(COLOR_HEADER);
        }
        Lcd.setFont(Font::Sans17);
        Lcd.drawText(_ref.x + _x_offset - 3, _ref.y - 9, TempUnit->getName());
        _dirty = false;
    }
}
