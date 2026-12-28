/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "Screen.h"

#include "element/ScreenElement.h"
#include "ipslib/Compositor.h"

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
    if ( _tick > PROGRESSIVE_TO ) {
        _tick = 0;
    }
}
