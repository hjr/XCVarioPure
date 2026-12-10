#pragma once

#include <cstdint>

// --------------------------------------------------------------------------
// Skin system — 25-slot color scheme for the XCVario Pure display
// --------------------------------------------------------------------------

struct skin_rgb_t {
    uint8_t r, g, b;  // inverted values as required by ILI9341 (pass directly to setColor)
};

struct skin_t {
    // -- Structural / background
    skin_rgb_t bg;          // outer background
    skin_rgb_t surface;     // instrument face / area
    // -- Text hierarchy (primary → secondary → labels)
    skin_rgb_t primary;     // primary readings: Vario, AVG, Flap reading, S2F tip
    skin_rgb_t secondary;   // secondary readings: airspeed, altitude, wind, battery
    skin_rgb_t s2f_arrow;   // S2F passive (off-optimal) arrows
    skin_rgb_t label;       // labels / units
    // -- Gauge elements
    skin_rgb_t needle_edge; // needle edge / border
    skin_rgb_t track;       // dim track: needle/wind background, inactive icons, mid scale ticks
    skin_rgb_t scale_num;   // scale numbers
    skin_rgb_t needle;      // vario needle
    // -- State colours
    skin_rgb_t climb;       // avg-climb rising  (green)
    skin_rgb_t optimal;     // S2F optimal speed (dark green)
    skin_rgb_t warning;     // warning
    skin_rgb_t alarm;       // alarm / avg-climb falling
    skin_rgb_t info;        // info / avg-climb stable / neutral figure
    // -- Misc elements
    skin_rgb_t wind_disc;   // disc behind the wind arrow
    skin_rgb_t boot_logo;   // boot-screen logo colour
    // -- G-meter
    skin_rgb_t g_needle;    // G-meter needle
    skin_rgb_t g_warn;      // G-meter warning zone
    skin_rgb_t g_limit;     // G-meter limit zone
    // -- Setup menu
    skin_rgb_t menu_text;   // menu text
    skin_rgb_t menu_branch; // menu branch / tree item
    skin_rgb_t menu_value;  // menu value
    // -- Horizon (AHRS)
    skin_rgb_t sky;         // sky
    skin_rgb_t earth;       // earth / ground
};

// Active skin — pointer set at startup from NVS (see Skins.cpp / IpsDisplay.cpp)
extern const skin_t* g_skin;

// --------------------------------------------------------------------------
// Colour macros — all resolve through the active skin pointer
// --------------------------------------------------------------------------

// Core (previously g_col_background / g_col_highlight)
#define COLOR_BLACK        g_skin->bg.r, g_skin->bg.g, g_skin->bg.b
#define COLOR_WHITE        g_skin->primary.r, g_skin->primary.g, g_skin->primary.b

// Header / secondary (previously g_col_header_xxx)
#define COLOR_HEADER       g_skin->label.r, g_skin->label.g, g_skin->label.b
#define COLOR_HEADER_LIGHT g_skin->secondary.r, g_skin->secondary.g, g_skin->secondary.b

// State indicators
#define COLOR_GREEN        g_skin->climb.r, g_skin->climb.g, g_skin->climb.b
#define COLOR_DGREEN       g_skin->optimal.r, g_skin->optimal.g, g_skin->optimal.b
#define COLOR_RED          g_skin->alarm.r, g_skin->alarm.g, g_skin->alarm.b
#define COLOR_ORANGE       g_skin->needle.r, g_skin->needle.g, g_skin->needle.b
#define COLOR_YELLOW       g_skin->warning.r, g_skin->warning.g, g_skin->warning.b

// Gauge face / structure
#define DARK_GREY          g_skin->surface.r, g_skin->surface.g, g_skin->surface.b
#define DARK_DGREY         g_skin->bg.r, g_skin->bg.g, g_skin->bg.b
#define COLOR_MGREY        g_skin->track.r, g_skin->track.g, g_skin->track.b
#define COLOR_LGREY        g_skin->label.r, g_skin->label.g, g_skin->label.b
#define COLOR_WGREY        g_skin->s2f_arrow.r, g_skin->s2f_arrow.g, g_skin->s2f_arrow.b

// Blue variants
#define COLOR_BLUE         g_skin->info.r, g_skin->info.g, g_skin->info.b
#define COLOR_LBLUE        g_skin->info.r, g_skin->info.g, g_skin->info.b
#define COLOR_SKYBLUE      g_skin->sky.r, g_skin->sky.g, g_skin->sky.b
#define COLOR_BBLUE        g_skin->info.r, g_skin->info.g, g_skin->info.b
#define COLOR_LBBLUE       g_skin->menu_branch.r, g_skin->menu_branch.g, g_skin->menu_branch.b

// Misc
#define COLOR_EARTH        g_skin->earth.r, g_skin->earth.g, g_skin->earth.b
#define COLOR_FIGURE       g_skin->info.r, g_skin->info.g, g_skin->info.b
#define COLOR_MARINE       g_skin->boot_logo.r, g_skin->boot_logo.g, g_skin->boot_logo.b

// -- New macros (no old equivalent; used in updated drawing code) ----------
#define COLOR_WARN         g_skin->warning.r, g_skin->warning.g, g_skin->warning.b
#define COLOR_NEEDLE_EDGE  g_skin->needle_edge.r, g_skin->needle_edge.g, g_skin->needle_edge.b
#define COLOR_SCALE_NUM    g_skin->scale_num.r, g_skin->scale_num.g, g_skin->scale_num.b
#define COLOR_S2F_ARROW    g_skin->s2f_arrow.r, g_skin->s2f_arrow.g, g_skin->s2f_arrow.b
#define COLOR_BOOT_LOGO    g_skin->boot_logo.r, g_skin->boot_logo.g, g_skin->boot_logo.b
#define COLOR_G_NEEDLE     g_skin->g_needle.r, g_skin->g_needle.g, g_skin->g_needle.b
#define COLOR_G_WARN       g_skin->g_warn.r, g_skin->g_warn.g, g_skin->g_warn.b
#define COLOR_G_LIMIT      g_skin->g_limit.r, g_skin->g_limit.g, g_skin->g_limit.b
#define COLOR_MENU_TEXT    g_skin->menu_text.r, g_skin->menu_text.g, g_skin->menu_text.b
#define COLOR_MENU_BRANCH  g_skin->menu_branch.r, g_skin->menu_branch.g, g_skin->menu_branch.b
#define COLOR_MENU_VALUE   g_skin->menu_value.r, g_skin->menu_value.g, g_skin->menu_value.b

// --------------------------------------------------------------------------
// Display dimensions (unchanged)
// --------------------------------------------------------------------------
extern int16_t DISPLAY_H;
extern int16_t DISPLAY_W;
