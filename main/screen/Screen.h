/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include <cstdint>

// the composited screens, as a flag of the one initialized, or none
enum e_screens_t { INIT_DISPLAY_NULL, INIT_DISPLAY_RETRO=1, INIT_DISPLAY_GLOAD=4 };
extern int screens_init; // INIT_DISPLAY_NULL forces the shown screen to init again

class Compositor;
class ScreenElement;

// A composited screen. init() creates its elements by the configuration and adds their layers to the compositor in
// paint order; refresh() lets each element update itself, then paints what changed. The elements live only as long
// as the screen: deleting it frees them.
class Screen
{
public:
    explicit Screen(Compositor &c) : _comp(c) {}
    Screen(const Screen &) = delete;
    Screen &operator=(const Screen &) = delete;
    virtual ~Screen();

    virtual void init() = 0;
    void refresh();
    static constexpr uint32_t PROGRESSIVE_TO = 1000;

    // the composited screen shown, created on its first refresh, deleted when another one takes the display
    static void showVario();
    static void showLoad();
    static void releaseShown();
    static void showProgressive(); // the progressive elements once more, for a while

protected:
    // the screen wide part of a refresh, before the elements
    virtual void update(uint32_t tick) {}
    // the screen owns e from now on
    template <typename T>
    T *own(T *e) { if ( _nr < MAX_ELEMENTS ) { _elem[_nr++] = e; } return e; }

    Compositor &_comp;

private:
    template <typename S>
    static void show(int init_flag, const char *name);
    static Screen *_shown;

    static constexpr int MAX_ELEMENTS = 16;
    ScreenElement *_elem[MAX_ELEMENTS] = {};
    int _nr = 0;
    uint32_t _tick = 0;
};
