/*
 * IpsDisplay.cpp
 *
 *  Created on: Oct 7, 2019
 *      Author: iltis
 *
 */

#include "IpsDisplay.h"

#include "screen/VarioScreen.h"
#include "screen/MessageBox.h"
#include "ipslib/Compositor.h"
#include "math/Floats.h"
#include "math/Quaternion.h"
#include "math/vector_3d.h"
#include "setup/SetupNG.h"
#include "driver/display/Lcd.h"
#include "driver/display/Colors.h"
#include "Skins.h"
#include "test/HeapMark.h"
#include "logdefnone.h"

#include <cmath>
#include <cstdint>
#include <algorithm>


int screens_init = INIT_DISPLAY_NULL;

Compositor* IpsDisplay::compositor = nullptr;
Screen* IpsDisplay::_screen = nullptr;

int16_t DISPLAY_H;
int16_t DISPLAY_W;

IpsDisplay *Display = nullptr;

////////////////////////////
// Geometry helpers

// NED to NAV frame with Z axes up
Point centralProjection(const vector_f &obj, float focus) {
    // camera model: pinhole camera at origin, looking along X axis, display plane at focus distance
    focus *= fast_signf(obj.x); // mirror objects behind the plane
    // project to display plane
    if ( std::abs(obj.x) < 1e-4f ) {
        // avoid division by zero
        return Point( -10000, -10000 );
    }
    focus /= obj.x;
    return Point(fast_iroundf(focus * obj.y), fast_iroundf(focus * -obj.z));
}

// Hesse horizon line parameters in the gliders Y/Z plane
// quaternion q is attitude in NED frame,
// bool respect_mbox limits the line to the area above the message box if true
// Setup line through the center of the display frame in pixel coordinates
// The line result is directly in display coordinates with x to the right and y down,
// and d is the signed distance of the line to the center of the display
Horizon::Horizon(const Quaternion &q, bool respect_mbox) { //, int16_t cx, int16_t cy) {
    const int16_t display_h = (respect_mbox ? (DISPLAY_H - MBOX->getBoxHeight()) : DISPLAY_H);
            // normal vector of the plane
    vector_f up = q.rotate(vector_f(0, 0, -1)); // Earth-Up into body frame
    float d = std::clamp(-up.x, -0.7f, 0.7f) * 100; // projection scale to visible range
    d += up.y * DISPLAY_W/2 + up.z * display_h/2; // offset to the middle of the screen
    static_cast<Line&>(*this) = Line(up.y, up.z, d);
}
Point Horizon::mapToHorizon(Point obj) const
{
    Point ret(DISPLAY_W/2, DISPLAY_H/2);
    float dist = _nx * ret.x + _ny * ret.y - _d; // Project screen reference
    // mapped to horizon line coordinates (P = Horizon_Mid + u·t + v·n)
    ret.x = ret.x - dist * _nx + obj.x * -_ny + obj.y * _nx;
    ret.y = ret.y - dist * _ny + obj.x * _nx + obj.y * _ny;
    return ret;
}

// limit target mapping to screen area, 
// returns a point on the screen border if the target is outside
Point Horizon::limitToScreen(Point p, bool respect_mbox) const
{
    // check p against boundaries
    // pull in some extra pixles from the screen border
    constexpr int16_t BORDER = 7;
    const int16_t display_h = (respect_mbox ? (DISPLAY_H - MBOX->getBoxHeight()) : DISPLAY_H);
    if (p.x >= BORDER && p.x < DISPLAY_W-BORDER && p.y >= BORDER && p.y < display_h-BORDER) {
        return p;
    }

    // project screen reference
    float dist = _nx * DISPLAY_W/2 + _ny * display_h/2 - _d;
    const int16_t cx = std::clamp(DISPLAY_W/2 - fast_iroundf(dist * _nx), 0, DISPLAY_W-1);
    const int16_t cy = std::clamp(display_h/2 - fast_iroundf(dist * _ny), 0, display_h-1);

    // direction vector from center to point
    int16_t dx = p.x - cx;
    int16_t dy = p.y - cy;


    // find intersection with screen border and chop scale
    float t_min = 1.f;
    if ( p.x < BORDER ) {
        float t = (float)(BORDER-cx) / dx;
        if (t < t_min) t_min = t;
    }
    else if ( p.x >= (DISPLAY_W-BORDER) ) {
        float t = (float)(DISPLAY_W-BORDER-1 - cx) / dx;
        if (t < t_min) t_min = t;
    }
    else if ( p.y < BORDER ) {
        float t = (float)(BORDER-cy) / dy;
        if (t < t_min) t_min = t;
    }
    else if ( p.y >= (display_h-BORDER) ) {
        float t = (float)(display_h-BORDER-1 - cy) / dy;
        if (t < t_min) t_min = t;
    }

    // Compute intersection
    return Point(cx + t_min * dx, cy + t_min * dy);
}

////////////////////////////
// IpsDisplay implementation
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


void IpsDisplay::clear(){
	// ESP_LOGI(FNAME,"display clear()");
	deleteScreen();
	Lcd.setColor(COLOR_BLACK);
	Lcd.fillRect(0, 0, DISPLAY_W, DISPLAY_H);
	screens_init = INIT_DISPLAY_NULL;
}

void IpsDisplay::deleteScreen()
{
    delete _screen; // its elements with it
    _screen = nullptr;
    compositor->clear();
}

// another screen takes over the display
void IpsDisplay::releaseScreen()
{
    if ( _screen ) {
        deleteScreen();
        screens_init &= ~(INIT_DISPLAY_RETRO | INIT_DISPLAY_GLOAD);
    }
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

void IpsDisplay::showProgressive()
{
    if ( _screen ) {
        _screen->showProgressive();
    }
}

void IpsDisplay::setCruiseChanged()
{
    VarioScreen::setCruiseChanged();
}

void IpsDisplay::setQnhChanged() {
    VarioScreen::setQnhChanged();
}

// the screen of the init flag shown, a new one when it is not yet
template <typename S>
void IpsDisplay::show(int init_flag, const char *name)
{
    if ( !(screens_init & init_flag) ) {
        clear();
        heapMark("before a screen");
        _screen = new S(*compositor);
        _screen->init();
        heapMark(name);
        screens_init |= init_flag;
    }
    _screen->refresh();
}

void IpsDisplay::drawLoadDisplay()
{
    show<LoadScreen>(INIT_DISPLAY_GLOAD, "load screen");
}

// max. 10 Hz update rate for the display
void IpsDisplay::drawDisplay()
{
    show<VarioScreen>(INIT_DISPLAY_RETRO, "vario screen");
}
