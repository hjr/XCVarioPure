/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "HorizonPage.h"
#include "driver/display/IpsDisplay.h"

#include "math/Units.h"
#include "math/Floats.h"

#include "ScreenRoot.h"
#include "sensor/imu/FlightAHRS.h"
#include "sensor/imu/MountAPI.h"
#include "sensor/gps/GpsVSensor.h"
#include "setup/SetupNG.h"
#include "driver/display/Lcd.h"
#include "driver/display/Colors.h"
#include "test/HeapMark.h"
#include "logdefnone.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

// #define HORIZON_TEST 1


static int heading_old = -1;
static int track_old = -1;
bool BasePage::_DIRTY = true;
HorizonPage *HorizonPage::instance = nullptr;

HorizonPage* HorizonPage::HORIZON()
{
    static HorizonPage* instance = nullptr;
    if ( ! instance ) {
        heapMark("before the horizon page");
        instance = new HorizonPage();
        heapMark("horizon page");
    }
    return instance;
}

HorizonPage::HorizonPage()
{
    _DIRTY = true;
}

// the adjustment shows for some frames; with the mounting estimation its two lines take turns
constexpr int16_t ADJUST_FRAMES = 50;
constexpr int16_t MOUNT_FRAMES = 120;
constexpr int16_t MOUNT_LINE_FRAMES = 30;

void HorizonPage::rot(int count)
{
    // adjust the GAA and thus the horizon pitch, on the ground only: in flight the mounting estimate is the way;
    // the mounting estimation follows a GAA moved by hand
    if ( count != 0 ) {
        if ( airborne.get() ) {
            return;
        }
        _turned = true;
        degree_t gaa = std::clamp(glider_ground_aa.get() + count, glider_ground_aa.getMin(), glider_ground_aa.getMax());
        glider_ground_aa.set( gaa);
        // the line with the GAA first
        _show_adjustment = mountEstimator ? MOUNT_FRAMES - MOUNT_LINE_FRAMES : ADJUST_FRAMES;
    }
    else {
        _applied = false; // entering
        _turned = false;
        _show_adjustment = mountEstimator ? MOUNT_FRAMES : ADJUST_FRAMES;
    }
}

bool HorizonPage::press()
{
    if ( ! mountEstimator || _applied || _turned || ! mountEstimator->apply() ) {
        return false;
    }
    _applied = true;
    _show_adjustment = MOUNT_FRAMES - MOUNT_LINE_FRAMES;
    return true;
}

// The corners outside the disc, the same in both display orientations: a label and a value each, in tiles of a fixed
// width that also clear what was there
enum Corner { TOP_LEFT, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_RIGHT };
constexpr int16_t CORNER_W = 74;
constexpr int16_t CORNER_MARGIN = 3;

static void cornerText(int16_t x0, int16_t bottom, int16_t h, bool right, const Font &f, Color c, const char *text)
{
    Lcd.setFont(f);
    Lcd.setTextAlign(TextAlign::Bottom);
    if ( ! Lcd.beginTile(BoundingBox::ofText(x0, bottom, CORNER_W, h)) ) {
        return;
    }
    Lcd.setColor(c);
    Lcd.drawText(right ? x0 + CORNER_W - Lcd.textWidth(text) : x0, bottom, text);
    Lcd.endTile();
}

// the value in the label's font when it is a word too long for the large one
static void corner(Corner where, const char *label, Color lc, const char *value, Color vc, bool small = false)
{
    const bool right = where == TOP_RIGHT || where == BOTTOM_RIGHT;
    const bool top = where == TOP_LEFT || where == TOP_RIGHT;
    const int16_t x0 = right ? DISPLAY_W - CORNER_MARGIN - CORNER_W : CORNER_MARGIN;
    const int16_t hl = Font::Sans18.height(), hv = Font::Sans28.height();
    const int16_t label_bottom = top ? CORNER_MARGIN + hl : DISPLAY_H - CORNER_MARGIN - hv;
    Lcd.setBackground(COLOR_BLACK);
    cornerText(x0, label_bottom, hl, right, Font::Sans18, lc, label);
    cornerText(x0, label_bottom + hv, hv, right, small ? Font::Sans18 : Font::Sans28, vc, value);
}

// the in flight mounting estimate and what a press does, one at a time in the lower corners
void HorizonPage::drawAdjustment()
{
    char buf[16];
    if ( ! mountEstimator ) {
        snprintf(buf, sizeof(buf), "%.1f'", glider_ground_aa.get());
        corner(BOTTOM_LEFT, "GAA", COLOR_LBBLUE, buf, COLOR_WHITE);
        return;
    }
    if ( _show_adjustment % MOUNT_LINE_FRAMES != 0 ) {
        return; // only at a change
    }
    const bool first = ((MOUNT_FRAMES - _show_adjustment) / MOUNT_LINE_FRAMES) % 2 == 0;
    const MountAPI::Estimate e = mountEstimator->estimate();
    if ( first && ! _applied ) {
        snprintf(buf, sizeof(buf), "%+.1f'", Units::rad_to_deg(e.roll));
        corner(BOTTOM_LEFT, "Roll", COLOR_LBBLUE, buf, e.roll_ready ? COLOR_GREEN : COLOR_MGREY);
        snprintf(buf, sizeof(buf), "%+.1f'", Units::rad_to_deg(e.pitch));
        corner(BOTTOM_RIGHT, "Pitch", COLOR_LBBLUE, buf, e.pitch_ready ? COLOR_GREEN : COLOR_MGREY);
    }
    else {
        snprintf(buf, sizeof(buf), "%.1f'", glider_ground_aa.get());
        corner(BOTTOM_LEFT, "GAA", COLOR_LBBLUE, buf, COLOR_WHITE);
        // two short lines: the corner is narrow beside the disc in the ninety orientation
        const bool ready = e.roll_ready || e.pitch_ready;
        const bool offer = ready && ! _applied && ! _turned;
        corner(BOTTOM_RIGHT, offer ? "Press:" : "Mount", COLOR_LBBLUE,
            _applied ? "applied" : _turned ? "by hand" : ready ? "apply" : "learning", _applied ? COLOR_GREEN : COLOR_WHITE,
            true);
    }
}

// the disc
constexpr float PX_PER_DEG = 1.8f;
constexpr int16_t R = HorizonPage::BOX_SIZE / 2;
constexpr int16_t TILE_ROWS = IpsCanvas::TILE_PIXELS / HorizonPage::BOX_SIZE;
constexpr int16_t LADDER_LONG = 40;  // every 20 deg, with the number on the right; the 10 deg ones half as long
constexpr int16_t LADDER_SHORT = 20;
constexpr int16_t LABEL_GAP = 12;
constexpr int8_t BANK_TICKS[] = { -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 };

// a line of the given width
static void stroke(float x0, float y0, float x1, float y1, float w)
{
    const float len = std::hypot(x1 - x0, y1 - y0);
    if ( len < 1e-3f ) {
        return;
    }
    const float nx = -(y1 - y0) / len * w / 2.f, ny = (x1 - x0) / len * w / 2.f;
    const float xs[4] = { x0 + nx, x1 + nx, x1 - nx, x0 - nx };
    const float ys[4] = { y0 + ny, y1 + ny, y1 - ny, y0 - ny };
    Lcd.fillPolygonAA(xs, ys, 4);
}

// Sky and earth, without a line between them, the pitch ladder and the bank pointer turn with the horizon, the bank scale and the glider stay. The
// whole disc in tiles each time, so the turned ladder needs no erasing and nothing flickers.
void HorizonPage::drawDisc()
{
    const int16_t left = (DISPLAY_W - BOX_SIZE) / 2;
    const int16_t top = (DISPLAY_H - BOX_SIZE) / 2;
    const float cx = DISPLAY_W / 2, cy = DISPLAY_H / 2;
    const float sx = _sky_x, sy = _sky_y; // to the sky
    const float tx = -sy, ty = sx;        // along the horizon, to the right when level
    const float off = PX_PER_DEG * _pitch;
    // a point on the ladder line of pitch p, u along it
    auto at = [&](float p, float u, float &x, float &y) {
        const float d = PX_PER_DEG * p - off;
        x = cx + d * sx + u * tx;
        y = cy + d * sy + u * ty;
    };

    for ( int16_t y0 = top; y0 < top + BOX_SIZE; y0 += TILE_ROWS ) {
        const int16_t h = std::min<int16_t>(TILE_ROWS, top + BOX_SIZE - y0);
        Lcd.setBackground(COLOR_EARTH);
        if ( ! Lcd.beginTile(BoundingBox(left, y0, BOX_SIZE, h)) ) {
            continue;
        }
        // the sky: the tile clipped to where the pitch above the horizon is positive
        {
            const float rx[4] = { left - 1.f, left + BOX_SIZE + 1.f, left + BOX_SIZE + 1.f, left - 1.f };
            const float ry[4] = { y0 - 1.f, y0 - 1.f, y0 + h + 1.f, y0 + h + 1.f };
            float xs[IpsCanvas::MAX_VERTICES], ys[IpsCanvas::MAX_VERTICES];
            int n = 0;
            for ( int i = 0; i < 4; i++ ) {
                const int j = (i + 1) % 4;
                const float fi = sx * (rx[i] - cx) + sy * (ry[i] - cy) + off;
                const float fj = sx * (rx[j] - cx) + sy * (ry[j] - cy) + off;
                if ( fi > 0.f ) {
                    xs[n] = rx[i]; ys[n++] = ry[i];
                }
                if ( (fi > 0.f) != (fj > 0.f) ) {
                    const float k = fi / (fi - fj);
                    xs[n] = rx[i] + k * (rx[j] - rx[i]);
                    ys[n++] = ry[i] + k * (ry[j] - ry[i]);
                }
            }
            if ( n >= 3 ) {
                Lcd.setColor(COLOR_SKYBLUE);
                Lcd.fillPolygonAA(xs, ys, n);
            }
        }
        float x0, y0f, x1, y1;
        Lcd.setFont(Font::Sans17);
        Lcd.setTextAlign(TextAlign::Center);
        for ( int16_t p = -80; p <= 80; p += 10 ) {
            if ( p == 0 || std::fabs(PX_PER_DEG * p - off) > R + 10 ) {
                continue;
            }
            const float half = (p % 20 ? LADDER_SHORT : LADDER_LONG) / 2.f;
            Lcd.setColor(COLOR_ORANGE);
            at(p, -half, x0, y0f);
            at(p, half, x1, y1);
            stroke(x0, y0f, x1, y1, 1.5f);
            if ( p % 20 == 0 ) {
                // upright, beside the turned line's right end
                char buf[4];
                snprintf(buf, sizeof(buf), "%d", std::abs(p));
                const int16_t w = Lcd.textWidth(buf);
                at(p, half + LABEL_GAP + w / 2.f, x0, y0f);
                Lcd.drawText(fast_iroundf(x0 - w / 2.f), fast_iroundf(y0f), buf);
            }
        }

        // the bank scale, fixed, and its pointer, turned with the horizon
        Lcd.setColor(COLOR_WHITE);
        for ( int8_t b : BANK_TICKS ) {
            const float a = Units::deg_to_rad((float)b);
            const float r0 = b % 30 ? R - 6 : R - 12;
            stroke(cx + r0 * std::sin(a), cy - r0 * std::cos(a), cx + (R - 1) * std::sin(a), cy - (R - 1) * std::cos(a), 2.f);
        }
        {
            const float xs[3] = { cx + (R - 14) * sx, cx + (R - 24) * sx - 6 * tx, cx + (R - 24) * sx + 6 * tx };
            const float ys[3] = { cy + (R - 14) * sy, cy + (R - 24) * sy - 6 * ty, cy + (R - 24) * sy + 6 * ty };
            Lcd.setColor(COLOR_ORANGE);
            Lcd.fillPolygonAA(xs, ys, 3);
        }

        // the glider
        const int16_t gx = DISPLAY_W / 2;
        const int16_t gy = DISPLAY_H / 2;
        Lcd.setColor(COLOR_WHITE);
        Lcd.drawCircle(gx, gy, 3);
        Lcd.drawCircle(gx, gy, 4);
        Lcd.fillRect(gx, gy - 9, 1, 4);
        Lcd.fillRect(gx + 13, gy, 30, 2);
        Lcd.fillRect(gx - 43, gy, 30, 2);
        Lcd.fillRect(gx + 13, gy, 2, 4);
        Lcd.fillRect(gx - 14, gy, 2, 4);
        Lcd.drawLine(gx + 43, gy, gx + 49, gy - 4);
        Lcd.drawLine(gx + 43, gy + 1, gx + 49, gy - 4);
        Lcd.drawLine(gx - 43, gy, gx - 49, gy - 4);
        Lcd.drawLine(gx - 43, gy + 1, gx - 49, gy - 4);

        // round: the rim, and the screen's background outside
        Lcd.setColor(COLOR_MGREY);
        Lcd.fillRingAA(cx, cy, R - 1.5f, R);
        Lcd.setColor(COLOR_BLACK);
        Lcd.fillRingAA(cx, cy, R, R * 1.5f);
        Lcd.endTile();
    }
    Lcd.setBackground(COLOR_BLACK);
}

void HorizonPage::draw( Quaternion q )
{
    if ( _DIRTY ) {
        Display->clear();
        _drawn = false;
        _bank_shown = _pitch_shown = INT16_MIN;
        heading_old = -1;
        track_old = -1;
    }

    // the screen direction to the sky and the pitch, as Horizon has them; at a vertical pitch the last direction
    const vector_f up = q.rotate(vector_f(0, 0, -1));
    const float n = std::hypot(up.y, up.z);
    float sx = _sky_x, sy = _sky_y;
    if ( n > 1e-3f ) {
        sx = up.y / n;
        sy = up.z / n;
    }
    const degree_t pitch = Units::rad_to_deg(std::asin(std::clamp(up.x, -1.f, 1.f)));
    if ( ! _drawn || std::fabs(pitch - _pitch) > 0.3f || std::fabs(sx * _sky_y - sy * _sky_x) > 0.005f
        || sx * _sky_x + sy * _sky_y < 0.f ) {
        _sky_x = sx;
        _sky_y = sy;
        _pitch = pitch;
        drawDisc();
        _drawn = true;
    }

    char buf[16];
    const int16_t bank = fast_iroundf(ahrsSensor->getRollDeg());
    if ( bank != _bank_shown ) {
        snprintf(buf, sizeof(buf), "%d'", bank);
        corner(TOP_LEFT, "BANK", COLOR_HEADER, buf, COLOR_WGREY);
        _bank_shown = bank;
    }
    const int16_t ipitch = fast_iroundf(pitch);
    if ( ipitch != _pitch_shown ) {
        snprintf(buf, sizeof(buf), "%d'", ipitch);
        corner(TOP_RIGHT, "PITCH", COLOR_HEADER, buf, COLOR_WGREY);
        _pitch_shown = ipitch;
    }

    _DIRTY = false;

    static bool was_valid = false;
    bool valid = heading_tru.getValid() && GpsVSensor::getValid();
    if ( _show_adjustment > 0 ) {
        // show GAA adjustment for a few seconds
        drawAdjustment();
        _show_adjustment--;
        if ( _show_adjustment == 0 ) {
            _DIRTY = true;
            MenuRoot->inPageSetupDone();
        }
    }
    else {
        // the true heading (HDG), from the compass or the GPS track and the wind correction angle
        if (valid) {
            const int heading = fast_iroundf(Units::rad_to_deg(heading_tru.get()));
            if (heading >= 0 && (heading != heading_old || !was_valid)) {
                snprintf(buf, sizeof(buf), "%d'", heading);
                corner(BOTTOM_LEFT, "HDG", COLOR_HEADER, buf, COLOR_WGREY);
                heading_old = heading;
            }
        } else if (was_valid) {
            // clear when the signal is lost
            corner(BOTTOM_LEFT, "", COLOR_HEADER, "", COLOR_WGREY);
            heading_old = -1;   // force redraw when signal returns
        }
        // the GPS track (TRK)
        if (GpsVSensor::getValid()) {
            const int track = fast_iroundf(Units::rad_to_deg(gnd_course.get()));
            if (track >= 0 && track != track_old) {
                snprintf(buf, sizeof(buf), "%d'", track);
                corner(BOTTOM_RIGHT, "TRK", COLOR_HEADER, buf, COLOR_WGREY);
                track_old = track;
            }
        } else if (track_old != -1) {
            corner(BOTTOM_RIGHT, "", COLOR_HEADER, "", COLOR_WGREY);
            track_old = -1;
        }
    }

    was_valid = valid;

#ifdef HORIZON_TEST
    Horizon l(q);
    // axes for testing
    vector_f north = {500,0,0};
    vector_f east  = {500,20,0};
    vector_f down  = {500,0,20};

    Point pe = centralProjection(east, 1000.f);
    pe = l.mapToHorizon(pe);
    Point pn = centralProjection(north, 1000.f);
    pn = l.mapToHorizon(pn);
    Point pd = centralProjection(down, 1000.f);
    pd = l.mapToHorizon(pd);

    // ESP_LOGI(FNAME, "North %d,%d", pn.x, pn.y);
    // ESP_LOGI(FNAME, "East %d,%d", pe.x, pe.y);
    // ESP_LOGI(FNAME, "Down %d,%d", pd.x, pd.y);

    Lcd.setColor(COLOR_RED);
    Lcd.drawText(pn.x, pn.y, "N");
    Lcd.setColor(COLOR_GREEN);
    Lcd.drawText(pe.x, pe.y, "E");
    Lcd.setColor(COLOR_BLUE);
    Lcd.drawText(pd.x, pd.y, "D");

    // target point test on horizon line
    vector_f test_nav = {1000,0,0};
    Point p = centralProjection(test_nav, 1000.f);
    p = l.mapToHorizon(p);
    Lcd.setColor(COLOR_MGREY);
    Lcd.fillDisc(p.x, p.y, 7);

    // above / below test
    vector_f above = {1000,0,-50};
    p = centralProjection(above, 1000.f);
    p = l.mapToHorizon(p);
    Lcd.setColor(COLOR_RED);
    Lcd.fillDisc(p.x, p.y, 7);

    vector_f below = {1000,0,50};
    p = centralProjection(below, 1000.f);
    p = l.mapToHorizon(p);
    Lcd.setColor(COLOR_BLUE);
    Lcd.fillDisc(p.x, p.y, 7);
#endif
}


void HorizonPage::leave() {
    _show_adjustment = 0; // reset the show adjustment flag when leaving the page
}