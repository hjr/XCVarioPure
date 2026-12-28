
/*
 * IpsDisplay.h
 *
 *  Created on: Jan 25, 2018
 *      Author: iltis
 */

#pragma once

#include "ipslib/Geometry.h"
#include "math/vector_3d_fwd.h"
#include "math/Units.h"

#include <string>
#include <cstdint>
#include <algorithm>

typedef enum e_sreens { INIT_DISPLAY_NULL, INIT_DISPLAY_RETRO=1, INIT_DISPLAY_FLARM=2, INIT_DISPLAY_GLOAD=4, INIT_DISPLAY_HORIZON=8 } e_screens_t;
extern int screens_init;

class Quaternion;
class Compositor;
class Screen;

// NED to NAV frame with Z axes up
Point centralProjection(const vector_f &p, float focus);

// The horizon in display coordinates, x to the right and y down, from the attitude in the NED frame.
// respect_mbox limits the screen to the area above the message box
struct Horizon : public Line {
    Horizon() = default;
    explicit Horizon(const Quaternion &q, bool respect_mbox = false);
    Point mapToHorizon(Point p) const;
    Point limitToScreen(Point p, bool respect_mbox) const;
};

//
// Routines that manipulate the display contents must always be called from the DrawDisplay context!
// Functions that are safe to be called from any context are marked.
//
class IpsDisplay {
public:
	IpsDisplay();
	~IpsDisplay();
	static void setupDisplay();
	static void setGlobalColors();
	static void writeText( int line, const char *text );
	static void writeText( int line, std::string &text );
	static void drawDisplay();
	static void drawLoadDisplay();
    static void showProgressive(); // show progressive elements for some time, then clear them
	static void clear();   // erase whole display
	static void releaseScreen();
    // the following may be called from any context (!)
	static void setCruiseChanged();
    static void setQnhChanged();

  private:
    template <typename S>
    static void show(int init_flag, const char *name);
    static void deleteScreen();
    static Compositor *compositor;
    static Screen *_screen; // the composited screen shown, or none
};

extern IpsDisplay *Display;
