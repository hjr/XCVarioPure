#pragma once

#include "ipslib/Color.h"

#include <cstdint>

// --------------------------------------------------------------------------
// Skin system — 25-slot color scheme for the XCVario Pure display
// --------------------------------------------------------------------------

// The colors are inverted, as the display shows them inverted
struct skin_t {
    // -- Structural / background
    Color bg;          // outer background
    Color surface;     // instrument face / area
    // -- Text hierarchy (primary → secondary → labels)
    Color primary;     // primary readings: Vario, AVG, Flap reading, S2F tip
    Color secondary;   // secondary readings: airspeed, altitude, wind, battery
    Color s2f_arrow;   // S2F passive (off-optimal) arrows
    Color label;       // labels / units
    // -- Gauge elements
    Color needle_edge; // needle edge / border
    Color track;       // dim track: needle/wind background, inactive icons, mid scale ticks
    Color scale_num;   // scale numbers
    Color needle;      // vario needle
    // -- State colours
    Color climb;       // avg-climb rising  (green)
    Color optimal;     // S2F optimal speed (dark green)
    Color warning;     // warning
    Color alarm;       // alarm / avg-climb falling
    Color info;        // info / avg-climb stable / neutral figure
    // -- Misc elements
    Color wind_disc;   // disc behind the wind arrow
    Color boot_logo;   // boot-screen logo colour
    // -- G-meter
    Color g_needle;    // G-meter needle
    Color g_warn;      // G-meter warning zone
    Color g_limit;     // G-meter limit zone
    // -- Setup menu
    Color menu_text;   // menu text
    Color menu_branch; // menu branch / tree item
    Color menu_value;  // menu value
    // -- Horizon (AHRS)
    Color sky;         // sky
    Color earth;       // earth / ground
};

// Active skin — pointer set at startup from NVS (see Skins.cpp / IpsDisplay.cpp)
extern const skin_t* g_skin;

// --------------------------------------------------------------------------
// Colors — all resolve through the active skin pointer
// --------------------------------------------------------------------------

// Core (previously g_col_background / g_col_highlight)
#define COLOR_BLACK        g_skin->bg
#define COLOR_WHITE        g_skin->primary

// Header / secondary (previously g_col_header_xxx)
#define COLOR_HEADER       g_skin->label
#define COLOR_HEADER_LIGHT g_skin->secondary

// State indicators
#define COLOR_GREEN        g_skin->climb
#define COLOR_DGREEN       g_skin->optimal
#define COLOR_RED          g_skin->alarm
#define COLOR_ORANGE       g_skin->needle
#define COLOR_YELLOW       g_skin->warning

// Gauge face / structure
#define DARK_GREY          g_skin->surface
#define DARK_DGREY         g_skin->bg
#define COLOR_MGREY        g_skin->track
#define COLOR_LGREY        g_skin->label
#define COLOR_WGREY        g_skin->s2f_arrow

// Blue variants
#define COLOR_BLUE         g_skin->info
#define COLOR_LBLUE        g_skin->info
#define COLOR_SKYBLUE      g_skin->sky
#define COLOR_BBLUE        g_skin->info
#define COLOR_LBBLUE       g_skin->menu_branch

// Misc
#define COLOR_EARTH        g_skin->earth
#define COLOR_FIGURE       g_skin->info
#define COLOR_MARINE       g_skin->boot_logo

// -- New macros (no old equivalent; used in updated drawing code) ----------
#define COLOR_WARN         g_skin->warning
#define COLOR_NEEDLE_EDGE  g_skin->needle_edge
#define COLOR_SCALE_NUM    g_skin->scale_num
#define COLOR_S2F_ARROW    g_skin->s2f_arrow
#define COLOR_BOOT_LOGO    g_skin->boot_logo
#define COLOR_G_NEEDLE     g_skin->g_needle
#define COLOR_G_WARN       g_skin->g_warn
#define COLOR_G_LIMIT      g_skin->g_limit
#define COLOR_MENU_TEXT    g_skin->menu_text
#define COLOR_MENU_BRANCH  g_skin->menu_branch
#define COLOR_MENU_VALUE   g_skin->menu_value

// --------------------------------------------------------------------------
// Display dimensions (unchanged)
// --------------------------------------------------------------------------
extern int16_t DISPLAY_H;
extern int16_t DISPLAY_W;
