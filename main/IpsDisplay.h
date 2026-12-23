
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

class AdaptUGC;
class PolarGauge;
class WindIndicator;
class WindIcon;
class McCready;
class S2FBar;
class Battery;
class Temperature;
class Altimeter;
class MultiGauge;
class CruiseStatus;
class FlapsBox;
class Quaternion;
class Connection;
class LoadPeaks;
class Compositor;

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
	IpsDisplay( AdaptUGC *aucg );
	~IpsDisplay();
	static void setupDisplay();
	static void setGlobalColors();
	static void writeText( int line, const char *text );
	static void writeText( int line, std::string &text );
	static void drawDisplay();


	static void drawLoadDisplay( float loadFactor );
	static void initDisplay();
    static void showProgressive() { if ( tick > PROGRESSIVE_TO ) tick = 0; } // show progressive elements for some time, then clear them
	static void clear();   // erase whole display
	static void releaseScreen();
	static void redrawValues();
    // the following may be called from any context (!)
	static void setCruiseChanged();
    static void setQnhChanged();

	static inline AdaptUGC *getDisplay() { return ucg; };
	static AdaptUGC *ucg;

  private:
    static PolarGauge *MAINgauge;
    static PolarGauge *WNDgauge;
    static WindIcon *WNDicon;
    static McCready *MCgauge;
    static S2FBar *S2FBARgauge;
    static Battery *BATgauge;
    static Altimeter *ALTgauge;
    static MultiGauge *TOPgauge;
    static CruiseStatus *VCSTATgauge;
    static FlapsBox *FLAPSgauge;
    static Temperature* OATgauge;
    static Connection* CONNgauge;
    static LoadPeaks* LOADpeaks;
    static Compositor *compositor;

    static constexpr int PROGRESSIVE_TO = 1000;
    static int tick;

    // local variabls for dynamic display

    static void drawBT();
    static void drawCable(int16_t x, int16_t y);
    static void drawWifi(int x, int y);
    static void drawConnection(int16_t x, int16_t y);
    static void initLoadDisplay();
};

extern IpsDisplay *Display;
