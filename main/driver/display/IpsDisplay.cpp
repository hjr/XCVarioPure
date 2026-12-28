/*
 * IpsDisplay.cpp
 *
 *  Created on: Oct 7, 2019
 *      Author: iltis
 *
 */

#include "IpsDisplay.h"

#include "ipslib/Compositor.h"
#include "setup/SetupNG.h"
#include "driver/display/Lcd.h"
#include "driver/display/Colors.h"
#include "screen/Skins.h"

#include <cstdint>


Compositor* IpsDisplay::compositor = nullptr;

int16_t DISPLAY_H;
int16_t DISPLAY_W;

IpsDisplay *Display = nullptr;


IpsDisplay::IpsDisplay() {
    DISPLAY_W = Lcd.width();
    DISPLAY_H = Lcd.height();
    compositor = new Compositor(Lcd, BoundingBox(0, 0, DISPLAY_W, DISPLAY_H), IpsCanvas::TILE_PIXELS);

    setGlobalColors();
}

IpsDisplay::~IpsDisplay() {
    // never gets deleted, save the flash memory
}

void IpsDisplay::writeText( int line, const char *text )
{
	Lcd.setFont(Font::Sans20);
	Lcd.setColor(COLOR_WHITE);
	Lcd.drawText(1, 26*line, text);
}

void IpsDisplay::writeText( int line, std::string &text ){
	Lcd.setFont(Font::Sans20);
	Lcd.setColor(COLOR_WHITE);
	Lcd.drawText(1, 26*line, text.c_str());
}

// the caller takes over the whole display, a composited screen has to init again
void IpsDisplay::clear(){
	compositor->clear();
	Lcd.setColor(COLOR_BLACK);
	Lcd.fillRect(0, 0, DISPLAY_W, DISPLAY_H);
}

void IpsDisplay::setupDisplay() {
    beginLcd();
    setGlobalColors();
	Lcd.setBackground(COLOR_BLACK);
	Lcd.setColor(COLOR_WHITE);
	clear();
	Lcd.setFont(Font::Sans17);
}

void IpsDisplay::setGlobalColors() {
    skin_apply(color_scheme.get());
}
