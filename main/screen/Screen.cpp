/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "Screen.h"

#include "VarioScreen.h"
#include "element/ScreenElement.h"
#include "driver/display/IpsDisplay.h"
#include "ipslib/Compositor.h"
#include "test/HeapMark.h"

int screens_init = INIT_DISPLAY_NULL;
Screen *Screen::_shown = nullptr;

Screen::~Screen()
{
    _comp.clear();
    for ( int i = 0; i < _nr; i++ ) {
        delete _elem[i];
    }
}

void Screen::refresh()
{
    _tick++;
    update(_tick);
    for ( int i = 0; i < _nr; i++ ) {
        _elem[i]->update(_tick);
    }
    _comp.flush();
}

void Screen::showProgressive()
{
    if ( _shown && _shown->_tick > PROGRESSIVE_TO ) {
        _shown->_tick = 0;
    }
}

void Screen::releaseShown()
{
    if ( _shown ) {
        delete _shown;
        _shown = nullptr;
        screens_init = INIT_DISPLAY_NULL;
    }
}

template <typename S>
void Screen::show(int init_flag, const char *name)
{
    if ( !(screens_init & init_flag) || !_shown ) {
        releaseShown();
        IpsDisplay::clear();
        heapMark("before a screen");
        _shown = new S(IpsDisplay::getCompositor());
        _shown->init();
        heapMark(name);
        screens_init = init_flag;
    }
    _shown->refresh();
}

// max. 10 Hz update rate for the display
void Screen::showVario()
{
    show<VarioScreen>(INIT_DISPLAY_RETRO, "vario screen");
}

void Screen::showLoad()
{
    show<LoadScreen>(INIT_DISPLAY_GLOAD, "load screen");
}
