/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "CruiseStatus.h"

#include "setup/CruiseMode.h"
#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "logdefnone.h"



void CruiseStatus::draw() {
    // if ( !_dirty ) { return; }
    // _dirty = false;
    // dirty not used, call only when a refresh is needed

    int16_t text_offset = 0;

    // optional symbol
    if ( _use_symbol ) {
        // clear the symbol area
        Lcd.setColor(COLOR_BLACK);
        Lcd.fillRect(_ref.x - (SYMBOL_SIZE+3), _ref.y - (SYMBOL_SIZE+3), 2*SYMBOL_SIZE+6, 2*SYMBOL_SIZE+6);

        Lcd.setColor(COLOR_WGREY);
        if (CRMOD.getCMode()) {
            // draw litte arrow
            Lcd.fillPolygon({Point(_ref.x - SYMBOL_SIZE, _ref.y - 5), Point(_ref.x - SYMBOL_SIZE-1, _ref.y - 1), Point(_ref.x + SYMBOL_SIZE-4, _ref.y + 5), Point(_ref.x + SYMBOL_SIZE-4, _ref.y + 1)});
            Lcd.fillPolygon({Point(_ref.x, _ref.y + 7), Point(_ref.x + 3, _ref.y - 4), Point(_ref.x + SYMBOL_SIZE+2, _ref.y + 4)});
        } else {
            // draw circle
            Lcd.drawCircle(_ref.x, _ref.y, SYMBOL_SIZE);
            Lcd.drawCircle(_ref.x, _ref.y, SYMBOL_SIZE - 1);
            int tm = _ref.x - SYMBOL_SIZE + 1;
            constexpr const int16_t S2FTS = SYMBOL_SIZE/2;
            Lcd.fillPolygon({Point(tm - S2FTS, _ref.y + 2), Point(tm + S2FTS, _ref.y + 2), Point(tm, _ref.y - S2FTS)});
        }

        text_offset = 3*SYMBOL_SIZE;
    }

    // write netto mode in case set
    if (CRMOD.isNet()) {
        Lcd.setColor(COLOR_WGREY);
    } else {
        Lcd.setColor(COLOR_BLACK);
    }
    const char *s = "  net";
    if (CRMOD.getVMode() == CruiseMode::MODE_REL_NETTO) {
        s = "snet";
    }
    ESP_LOGI(FNAME, "print netto stat %d - %s", CRMOD.isNetto(), s);
    ESP_LOGI(FNAME, "print x/y %d/%d", _ref.x + SYMBOL_SIZE + 3 - Lcd.textWidth(s), _ref.y + text_offset);
    Lcd.setFont(Font::Sans17);
    Lcd.drawText(_ref.x + SYMBOL_SIZE+3 - Lcd.textWidth(s), _ref.y+text_offset, s);
}
