// Skins.cpp — 9 built-in colour presets for the XCVario Pure display
//
// All RGB values are INVERTED as required by the ILI9341 driver running in
// ILI9341_COLOR_18_BIT mode:  stored = (255-R, 255-G, 255-B).
// Pass them directly to ucg->setColor(r, g, b).
//
// Original (non-inverted) hex values are noted in each comment so the
// xcvario-color-scheme-demo.html tool stays the authoritative reference.

#include "Skins.h"
#include "AdaptUGC.h"

extern AdaptUGC *MYUCG;

// -- Definition of the global skin pointer --------------------------------
const skin_t* g_skin = nullptr;   // set by skin_apply() at startup

// -- Preset definitions ----------------------------------------------------

static const skin_t skin_grass_strip = {
    .bg          = {255,255,255},  // #000000
    .surface     = {229,229,229},  // #1A1A1A
    .primary     = {  0,  0,  0},  // #FFFFFF
    .secondary   = { 95, 95, 95},  // #A0A0A0
    .s2f_arrow   = { 95, 95, 95},  // #A0A0A0
    .label       = { 94, 77, 62},  // #A1B2C1
    .needle_edge = {173,204,252},  // #523303
    .track       = {180,180,180},  // #4B4B4B
    .scale_num   = { 94, 77, 62},  // #A1B2C1
    .needle      = {  0, 96,245},  // #FF9F0A
    .climb       = {255, 61,229},  // #00C21A
    .optimal     = {255,117,237},  // #008A12
    .warning     = {  0, 79,255},  // #FFB000
    .alarm       = {  0,223,223},  // #FF2020
    .info        = {211,138,  2},  // #2C75FD
    .wind_disc   = {255,190, 70},  // #0041B9
    .boot_logo   = {255,190, 70},  // #0041B9
    .g_needle    = {  0, 96,245},  // #FF9F0A
    .g_warn      = {  0, 79,255},  // #FFB000
    .g_limit     = {  0,223,223},  // #FF2020
    .menu_text   = {  0,  0,  0},  // #FFFFFF
    .menu_branch = {211,138,  2},  // #2C75FD
    .menu_value  = { 94, 77, 62},  // #A1B2C1
    .sky         = {190,130,  0},  // #417DFF
    .earth       = {245,245,245},  // #0A0A0A
};  // Grass Strip

static const skin_t skin_cross_country = {
    .bg          = {255,255,255},  // #000000
    .surface     = {239,219,197},  // #10243A
    .primary     = {  0,  0,  0},  // #FFFFFF
    .secondary   = { 97, 52,  0},  // #9ECBFF
    .s2f_arrow   = { 97, 52,  0},  // #9ECBFF
    .label       = {113,100, 87},  // #8E9BA8
    .needle_edge = {179,205,239},  // #4C3210
    .track       = {188,182,176},  // #43494F
    .scale_num   = {113,100, 87},  // #8E9BA8
    .needle      = { 18, 99,206},  // #ED9C31
    .climb       = {214, 92,  0},  // #29A3FF
    .optimal     = {237,140, 33},  // #1273DE
    .warning     = {  0, 43,255},  // #FFD400
    .alarm       = { 21,236,213},  // #EA132A
    .info        = { 54, 41, 28},  // #C9D6E3
    .wind_disc   = {228,197,163},  // #1B3A5C
    .boot_logo   = {214, 92,  0},  // #29A3FF
    .g_needle    = {  0,  0,  0},  // #FFFFFF
    .g_warn      = {  0, 43,255},  // #FFD400
    .g_limit     = { 21,236,213},  // #EA132A
    .menu_text   = {  0,  0,  0},  // #FFFFFF
    .menu_branch = { 54, 41, 28},  // #C9D6E3
    .menu_value  = {113,100, 87},  // #8E9BA8
    .sky         = {167,101, 45},  // #589AD2
    .earth       = {204,215,240},  // #33280F
};  // Cross Country

static const skin_t skin_energy_line = {
    .bg          = {255,255,255},  // #000000
    .surface     = {240,229,189},  // #0F1A42
    .primary     = { 30, 19,  0},  // #E1ECFF
    .secondary   = {109, 71,  0},  // #92B8FF
    .s2f_arrow   = {109, 71,  0},  // #92B8FF
    .label       = {100,133, 14},  // #9B7AF1
    .needle_edge = {179,173,213},  // #4C522A
    .track       = {176,193,132},  // #4F3E7B
    .scale_num   = { 97, 97, 97},  // #9E9E9E
    .needle      = { 19,  0,125},  // #ECFF82
    .climb       = { 73,211,  0},  // #B62CFF
    .optimal     = {207,119,255},  // #308800
    .warning     = {  0, 73,211},  // #FFB62C
    .alarm       = {  0,211,138},  // #FF2C75
    .info        = {211,138,  0},  // #2C75FF
    .wind_disc   = {255,187, 58},  // #0044C5
    .boot_logo   = {135,181,  0},  // #784AFF
    .g_needle    = {211, 32,  0},  // #2CDFFF
    .g_warn      = {  0, 73,211},  // #FFB62C
    .g_limit     = {  0,179,212},  // #FF4C2B
    .menu_text   = { 30, 19,  0},  // #E1ECFF
    .menu_branch = {138, 69,  0},  // #75BAFF
    .menu_value  = { 44, 70,  0},  // #D3B9FF
    .sky         = {235,156, 10},  // #1463F5
    .earth       = {205,216,235},  // #322714
};  // Energy Line

static const skin_t skin_vintage = {
    .bg          = {255,255,255},  // #000000
    .surface     = {225,225,229},  // #1E1E1A
    .primary     = { 10, 15, 35},  // #F5F0DC
    .secondary   = { 55, 65,105},  // #C8BE96
    .s2f_arrow   = { 55, 65,105},  // #C8BE96
    .label       = {113,120,151},  // #8E8768
    .needle_edge = {191,194,207},  // #403D30
    .track       = {178,182,199},  // #4D4938
    .scale_num   = { 66, 76,117},  // #BDB38A
    .needle      = {  0,  0,  0},  // #FFFFFF
    .climb       = {164, 59,149},  // #5BC46A
    .optimal     = {209,116,176},  // #2E8B4F
    .warning     = { 31, 90,209},  // #E0A52E
    .alarm       = { 23,224,236},  // #E81F13
    .info        = { 99, 71, 55},  // #9CB8C8
    .wind_disc   = {213,197,189},  // #2A3A42
    .boot_logo   = { 55, 65,105},  // #C8BE96
    .g_needle    = { 15, 23, 51},  // #F0E8CC
    .g_warn      = { 31, 90,209},  // #E0A52E
    .g_limit     = { 23,224,236},  // #E81F13
    .menu_text   = { 10, 15, 35},  // #F5F0DC
    .menu_branch = { 99, 71, 55},  // #9CB8C8
    .menu_value  = {113,120,151},  // #8E8768
    .sky         = {160,112, 71},  // #5F8FB8
    .earth       = {198,216,240},  // #39270F
};  // Vintage

static const skin_t skin_luftfahrt = {
    .bg          = {255,255,255},  // #000000
    .surface     = {233,222,163},  // #16215C
    .primary     = {  0,  0,  0},  // #FFFFFF
    .secondary   = { 96, 79, 47},  // #9FB0D0
    .s2f_arrow   = { 96, 79, 47},  // #9FB0D0
    .label       = {145,127, 87},  // #6E80A8
    .needle_edge = {172,193,214},  // #533E29
    .track       = {192,182,159},  // #3F4960
    .scale_num   = {  0, 76,191},  // #FFB340
    .needle      = {  0,  0,  0},  // #FFFFFF
    .climb       = {  0, 55,185},  // #FFC846
    .optimal     = {129,129,129},  // #7E7E7E
    .warning     = {  0,117,225},  // #FF8A1E
    .alarm       = { 17,197,210},  // #EE3A2D
    .info        = {112, 87, 39},  // #8FA8D8
    .wind_disc   = {227,210,121},  // #1C2D86
    .boot_logo   = { 18, 94,245},  // #EDA10A
    .g_needle    = {  0,  0,  0},  // #FFFFFF
    .g_warn      = {  0,117,225},  // #FF8A1E
    .g_limit     = { 17,197,210},  // #EE3A2D
    .menu_text   = {  0,  0,  0},  // #FFFFFF
    .menu_branch = {112, 87, 39},  // #8FA8D8
    .menu_value  = {145,127, 87},  // #6E80A8
    .sky         = {251,105,  0},  // #0496FF
    .earth       = {101,184,239},  // #9A4710
};  // Luftfahrt

static const skin_t skin_rieti_rossa = {
    .bg          = {255,255,255},  // #000000
    .surface     = {227,227,227},  // #1C1C1C
    .primary     = {  0,  0,  0},  // #FFFFFF
    .secondary   = { 55, 55, 55},  // #C8C8C8
    .s2f_arrow   = { 55, 55, 55},  // #C8C8C8
    .label       = {117,117,117},  // #8A8A8A
    .needle_edge = {173,186,255},  // #524500
    .track       = {182,182,182},  // #494949
    .scale_num   = { 95, 95, 95},  // #A0A0A0
    .needle      = {  0, 39,255},  // #FFD800
    .climb       = { 39,248,225},  // #D8071E
    .optimal     = {255, 95,195},  // #00A03C
    .warning     = {  0, 45,255},  // #FFD200
    .alarm       = {  0,148,255},  // #FF6B00
    .info        = { 87, 75, 55},  // #A8B4C8
    .wind_disc   = {165,235,223},  // #5A1420
    .boot_logo   = {  0, 45,255},  // #FFD200
    .g_needle    = {  0,  0,  0},  // #FFFFFF
    .g_warn      = {  0, 45,255},  // #FFD200
    .g_limit     = {  0,148,255},  // #FF6B00
    .menu_text   = {  0,  0,  0},  // #FFFFFF
    .menu_branch = { 87, 75, 55},  // #A8B4C8
    .menu_value  = {117,117,117},  // #8A8A8A
    .sky         = {181,128, 75},  // #4A7FB4
    .earth       = {197,213,229},  // #3A2A1A
};  // Rieti Rossa

static const skin_t skin_gold_badge = {
    .bg          = {255,255,255},  // #000000
    .surface     = {241,213,229},  // #0E2A1A
    .primary     = { 18, 40,101},  // #EDD79A
    .secondary   = { 38, 88,190},  // #D9A741
    .s2f_arrow   = { 38, 88,190},  // #D9A741
    .label       = { 87,133,215},  // #A87A28
    .needle_edge = {143,182,229},  // #70491A
    .track       = {161,187,233},  // #5E4416
    .scale_num   = { 16, 52,148},  // #EFCB6B
    .needle      = {  0,  9, 29},  // #FFF6E2
    .climb       = {  4, 24, 94},  // #FBE7A1
    .optimal     = {243,112,181},  // #0C8F4A
    .warning     = { 23,149,239},  // #E86A10
    .alarm       = { 17,200,214},  // #EE3729
    .info        = {128, 79,101},  // #7FB09A
    .wind_disc   = {179,207,243},  // #4C300C
    .boot_logo   = { 16, 52,148},  // #EFCB6B
    .g_needle    = {  4, 16, 41},  // #FBEFD6
    .g_warn      = { 23,149,239},  // #E86A10
    .g_limit     = { 17,200,214},  // #EE3729
    .menu_text   = {  4, 16, 41},  // #FBEFD6
    .menu_branch = {128, 79,101},  // #7FB09A
    .menu_value  = { 38, 88,190},  // #D9A741
    .sky         = {193,133, 97},  // #3E7A9E
    .earth       = {204,215,229},  // #33281A
};  // Gold Badge

static const skin_t skin_vol_a_voile = {
    .bg          = {255,255,255},  // #000000
    .surface     = {235,219,167},  // #142458
    .primary     = {  0,  0,  0},  // #FFFFFF
    .secondary   = {145,100, 23},  // #6E9BE8
    .s2f_arrow   = {145,100, 23},  // #6E9BE8
    .label       = {119,103, 75},  // #8898B4
    .needle_edge = {171,225,207},  // #541E30
    .track       = {190,182,169},  // #414956
    .scale_num   = { 87, 71, 31},  // #A8B8E0
    .needle      = {  9,190,202},  // #F64135
    .climb       = {128, 71,  0},  // #7FB8FF
    .optimal     = {243,131, 23},  // #0C7CE8
    .warning     = {  0, 89,209},  // #FFA62E
    .alarm       = { 10,221,221},  // #F52222
    .info        = {112, 75, 15},  // #8FB4F0
    .wind_disc   = {225,203,119},  // #1E3488
    .boot_logo   = {  9,190,202},  // #F64135
    .g_needle    = {  0,  0,  0},  // #FFFFFF
    .g_warn      = {  0, 89,209},  // #FFA62E
    .g_limit     = { 10,221,221},  // #F52222
    .menu_text   = {  0,  0,  0},  // #FFFFFF
    .menu_branch = {112, 75, 15},  // #8FB4F0
    .menu_value  = {117,103, 63},  // #8A98C0
    .sky         = {251,105,  0},  // #0496FF
    .earth       = {101,184,239},  // #9A4710
};  // Vol a Voile

static const skin_t skin_benalla = {
    .bg          = {255,255,255},  // #000000
    .surface     = {203,215,179},  // #34284C
    .primary     = { 11, 19, 11},  // #F4ECF4
    .secondary   = { 55, 71, 31},  // #C8B8E0
    .s2f_arrow   = { 55, 71, 31},  // #C8B8E0
    .label       = {111,123, 79},  // #9084B0
    .needle_edge = {167,191,179},  // #58404C
    .track       = {180,186,163},  // #4B455C
    .scale_num   = { 39, 59, 35},  // #D8C4DC
    .needle      = { 31, 87,111},  // #E0A890
    .climb       = { 11,115, 83},  // #F48CAC
    .optimal     = {191, 79, 95},  // #40B0A0
    .warning     = { 15, 71,159},  // #F0B860
    .alarm       = { 16,195,148},  // #EF3C6B
    .info        = { 99, 75, 23},  // #9CB4E8
    .wind_disc   = {179,207,143},  // #4C3070
    .boot_logo   = { 11,115, 83},  // #F48CAC
    .g_needle    = { 11, 19, 11},  // #F4ECF4
    .g_warn      = { 15, 71,159},  // #F0B860
    .g_limit     = { 16,195,148},  // #EF3C6B
    .menu_text   = { 11, 19, 11},  // #F4ECF4
    .menu_branch = { 99, 75, 23},  // #9CB4E8
    .menu_value  = { 55, 71, 31},  // #C8B8E0
    .sky         = {167,147, 63},  // #586CC0
    .earth       = {179,207,191},  // #4C3040
};  // Benalla

// -- Preset table (index == NVS color_scheme value) ------------------------

const skin_t* const SKIN_PRESETS[SKIN_COUNT] = {
    &skin_grass_strip,    // 0
    &skin_cross_country,  // 1
    &skin_energy_line,    // 2
    &skin_vintage,        // 3
    &skin_luftfahrt,      // 4
    &skin_rieti_rossa,    // 5
    &skin_gold_badge,     // 6
    &skin_vol_a_voile,    // 7
    &skin_benalla,        // 8
};

const char* const SKIN_NAME[SKIN_COUNT] = {
    "Grass Strip",
    "Cross Country",
    "Energy Line",
    "Vintage",
    "Luftfahrt",
    "Rieti Rossa",
    "Gold Badge",
    "Vol a Voile",
    "Benalla",
};

// -- Apply a skin by index -------------------------------------------------

void skin_apply(int index) {
    if (index < 0 || index >= SKIN_COUNT)
        index = 0;
    g_skin = SKIN_PRESETS[index];
    MYUCG->setColor(1, COLOR_BLACK);
}
