/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "HorizonPage.h"

#include "math/Units.h"
#include "math/Floats.h"

#include "ScreenRoot.h"
#include "sensor/imu/FlightAHRS.h"
#include "sensor/imu/MountAPI.h"
#include "sensor/gps/GpsVSensor.h"
#include "setup/SetupNG.h"
#include "driver/display/Lcd.h"
#include "Colors.h"
#include "logdefnone.h"

#include <cstdint>

// #define HORIZON_TEST 1


static int heading_old = -1;
bool BasePage::_DIRTY = true;
HorizonPage *HorizonPage::instance = nullptr;

HorizonPage* HorizonPage::HORIZON()
{
    static HorizonPage* instance = nullptr;
    if ( ! instance ) {
        instance = new HorizonPage();
    }
    return instance;
}

HorizonPage::HorizonPage()
{
    int16_t left = (DISPLAY_W-BOX_SIZE) / 2;
    int16_t top = (DISPLAY_H-BOX_SIZE) / 2;
    // ( 20, 60, 200, 200 );

    horizon_box[0] = {left, (int16_t)(top+BOX_SIZE-1)};
    horizon_box[1] = {(int16_t)(left+BOX_SIZE-1), (int16_t)(top+BOX_SIZE-1)};
    horizon_box[2] = {(int16_t)(left+BOX_SIZE-1), top};
    horizon_box[3] = {left, top};
    _DIRTY = true;
}

// the adjustment shows for some frames; with the mounting estimation its two lines take turns
constexpr int16_t ADJUST_FRAMES = 50;
constexpr int16_t MOUNT_FRAMES = 120;
constexpr int16_t MOUNT_LINE_FRAMES = 30;

void HorizonPage::rot(int count)
{
    // adjust the GAA and thus the horizon pitch; the mounting estimation follows a GAA moved by hand
    if ( count != 0 ) {
        degree_t gaa = std::clamp(glider_ground_aa.get() + count, glider_ground_aa.getMin(), glider_ground_aa.getMax());
        glider_ground_aa.set( gaa);
        // the line with the GAA first
        _show_adjustment = mountEstimator ? MOUNT_FRAMES - MOUNT_LINE_FRAMES : ADJUST_FRAMES;
    }
    else {
        _applied = false; // entering
        _show_adjustment = mountEstimator ? MOUNT_FRAMES : ADJUST_FRAMES;
    }
}

bool HorizonPage::press()
{
    if ( ! mountEstimator || _applied || ! mountEstimator->apply() ) {
        return false;
    }
    _applied = true;
    _show_adjustment = MOUNT_FRAMES - MOUNT_LINE_FRAMES;
    return true;
}

// the in flight mounting estimate and what a press does, one line at a time
void HorizonPage::drawAdjustment(int16_t ypos)
{
    const int16_t x0 = (DISPLAY_W - BOX_SIZE) / 2;
    if ( _show_adjustment % MOUNT_LINE_FRAMES != 0 ) {
        return; // only at a change
    }
    const bool first = ((MOUNT_FRAMES - _show_adjustment) / MOUNT_LINE_FRAMES) % 2 == 0;
    Lcd.setColor(COLOR_BLACK);
    Lcd.fillRect(x0, ypos - 30, BOX_SIZE, 36);
    Lcd.setFont(Font::Sans18);
    Lcd.setTextAlign(TextAlign::Bottom);
    char buf[32];
    int16_t x = x0;
    const MountAPI::Estimate e = mountEstimator->estimate();
    if ( first && ! _applied ) {
        Lcd.setColor(COLOR_LBBLUE);
        x += Lcd.drawText(x, ypos, "Roll ");
        Lcd.setColor(e.roll_ready ? COLOR_GREEN : COLOR_MGREY);
        snprintf(buf, sizeof(buf), "%+.1f°", Units::rad_to_deg(e.roll));
        x += Lcd.drawText(x, ypos, buf);
        Lcd.setColor(COLOR_LBBLUE);
        x += Lcd.drawText(x, ypos, "  Pitch ");
        Lcd.setColor(e.pitch_ready ? COLOR_GREEN : COLOR_MGREY);
        snprintf(buf, sizeof(buf), "%+.1f°", Units::rad_to_deg(e.pitch));
        Lcd.drawText(x, ypos, buf);
    }
    else {
        Lcd.setColor(_applied ? COLOR_GREEN : COLOR_LBBLUE);
        x += Lcd.drawText(x, ypos, _applied ? "Applied" : (e.roll_ready || e.pitch_ready) ? "Press: apply" : "Learning");
        Lcd.setColor(COLOR_WHITE);
        snprintf(buf, sizeof(buf), "  GAA %.1f°", glider_ground_aa.get());
        Lcd.drawText(x, ypos, buf);
    }
}

void HorizonPage::draw( Quaternion q )
{
    if ( _DIRTY ) {
        Display->clear();
        previous_horizon_line = Line();
    }

    // draw sky and earth and panel
    Horizon l(q);
    if ( ! l.similar(previous_horizon_line) || _DIRTY ) {
        Polygon above, below, opta, optb;
        clipPolygonByLine(horizon_box, 4, l, above, below);

        if ( previous_horizon_line.isDefined() ) {
            // also clip the previous horizon line for a minimal transition
            Line shifted = previous_horizon_line;
            shifted._d += 1.0f;   // 1 Pixel down 

            clipPolygonByLine(above.pts, above.n, shifted, optb, opta);
            Lcd.setColor(COLOR_SKYBLUE);
            Lcd.fillPolygon(opta);
            shifted._d -= 2.0f;   // 1-2 = -1 so 1 pixel up 
            clipPolygonByLine(below.pts, below.n, shifted, optb, opta);
            Lcd.setColor(COLOR_EARTH);
            Lcd.fillPolygon(optb);
        }
        else {
            ESP_LOGI(FNAME, "First draw full horizon");
            Lcd.setColor(COLOR_SKYBLUE);
            Lcd.fillPolygon(above);
            Lcd.setColor(COLOR_EARTH);
            Lcd.fillPolygon(below);
        }

        // --- aircraft symbol ---
        const int16_t cx = DISPLAY_W / 2;
        const int16_t cy = DISPLAY_H / 2;
        Lcd.setColor(COLOR_WHITE);
        // center ring
        Lcd.drawCircle(cx, cy, 3);
        Lcd.drawCircle(cx, cy, 4);

        // small top post
        Lcd.fillRect(cx, cy - 9, 1, 4);

        // wings
        Lcd.fillRect(cx + 13, cy, 30, 1);
        Lcd.fillRect(cx + 13, cy + 1, 30, 1);

        Lcd.fillRect(cx - 43, cy, 30, 1);
        Lcd.fillRect(cx - 43, cy + 1, 30, 1);

        // vertical hooks near fuselage
        Lcd.fillRect(cx + 13, cy, 1, 4);
        Lcd.fillRect(cx + 14, cy, 1, 4);
        Lcd.fillRect(cx - 13, cy, 1, 4);
        Lcd.fillRect(cx - 14, cy, 1, 4);

        // wing tips upwards
        Lcd.drawLine(cx + 43, cy, cx + 49, cy - 4);
        Lcd.drawLine(cx + 43, cy + 1, cx + 49, cy - 4);
        Lcd.drawLine(cx - 43, cy, cx - 49, cy - 4);
        Lcd.drawLine(cx - 43, cy + 1, cx - 49, cy - 4);


        constexpr int16_t full_len = 44;
        constexpr int16_t short_len = (int)(full_len * 0.3f);
        constexpr float PX_PER_5DEG = 9.0f;

        // text config
        Lcd.setFont(Font::Sans17);   // small, readable
        Lcd.setTextAlign(TextAlign::Center);
        constexpr int16_t gap = 8; // space between line and number

        for (int16_t deg = -45; deg <= 45; deg += 5) {

            if (deg == 0) continue;
            if (deg == 5)
                Lcd.setColor(COLOR_WHITE);
            else
                Lcd.setColor(COLOR_ORANGE);

            int16_t y = cy - (int)((deg / 5.0f) * PX_PER_5DEG);
            int16_t len = (!(deg % 10) ? full_len : short_len);

            // draw pitch tick line
            Lcd.fillRect(cx - len/2, y, len, 1);

            // numbers only for 20deg
            int absDeg = abs(deg);
            if (absDeg == 30) {
                char buf[4];
                sprintf(buf, "%d", absDeg);
                int16_t str_w = Lcd.textWidth(buf);

                // left number
                int tx = cx - len/2 - gap - str_w;
                // choose background color
                if (l.fct(Point(tx + str_w / 2, y)) > 0.f) {
                    Lcd.setBackground(COLOR_SKYBLUE); // bg color sky
                } else {
                    Lcd.setBackground(COLOR_EARTH);   // bg color earth
                }
                Lcd.drawText(cx - len/2 - gap - str_w, y, buf);

                // right number
                tx = cx + len/2 + gap;
                // choose background color
                if (l.fct(Point(tx + str_w / 2, y)) > 0.f) {
                    Lcd.setBackground(COLOR_SKYBLUE); // bg color sky
                } else {
                    Lcd.setBackground(COLOR_EARTH);   // bg color earth
                }
                Lcd.drawText(cx + len/2 + gap, y, buf);
            }
        }
        Lcd.setBackground(COLOR_BLACK);

        // --- bank label ---
        Lcd.setBackground(COLOR_BLACK); // bg color
        Lcd.setFont(Font::Sans18);
        Lcd.setTextAlign(TextAlign::Bottom);
        Lcd.setColor(COLOR_HEADER);
        int baseY = DISPLAY_H / 2 - BOX_SIZE / 2 - 10;
        Lcd.drawText((DISPLAY_W-BOX_SIZE)/2, baseY-4, "BANK");
        char buf[20];
        // --- bank value
        int roll = fast_iroundf(ahrsSensor->getRollDeg());
        Lcd.setFont(Font::Sans28);
        snprintf(buf, sizeof(buf), " % 4d", roll);
        int strWidth = Lcd.textWidth(buf);
        Lcd.setColor(COLOR_WGREY);
        int16_t x = DISPLAY_W / 2 - strWidth / 2 +5;
        x += Lcd.drawText(x, baseY, buf);
        Lcd.setColor(COLOR_HEADER);
        Lcd.drawText(x, baseY, "°  ");

        previous_horizon_line = l;
    }

    _DIRTY = false;

    static bool was_valid = false;
    bool valid = heading_tru.getValid() && GpsVSensor::getValid();
    if ( _show_adjustment > 0 ) {
        // show GAA adjustment for a few seconds
        int16_t ypos = std::min((DISPLAY_H + BOX_SIZE) / 2 + 25, DISPLAY_H - 10);
        if ( mountEstimator ) {
            drawAdjustment(ypos);
        }
        else {
            Lcd.setFont(Font::Sans20);
            char buf[30];
            snprintf(buf, sizeof(buf), "% 2.1f°  ", glider_ground_aa.get());
            Lcd.setColor(COLOR_LBBLUE);
            int16_t x = (DISPLAY_W - BOX_SIZE) / 2;
            x += Lcd.drawText(x, ypos, "Pitch Adjust: ");
            Lcd.setColor(COLOR_WHITE);
            Lcd.drawText(x, ypos, buf);
        }
        _show_adjustment--;
        if ( _show_adjustment == 0 ) {
            _DIRTY = true;
            MenuRoot->inPageSetupDone();
        }
    }
    else {
        // --- Magnetic Heading (HDG) / Track (TRK) ---
        if (valid) {
            int heading;
            bool isMag = heading_tru.getValid();
            if (isMag) {
                heading = fast_iroundf(Units::rad_to_deg(heading_tru.get()));
            } else {
                heading = fast_iroundf(Units::rad_to_deg(gnd_course.get()));
            }
            if (heading >= 0 && (heading != heading_old || !was_valid)) {
                int16_t baseY = (DISPLAY_H + BOX_SIZE) / 2 + 25;
                // hdg/trk label
                Lcd.setFont(Font::Sans18);
                Lcd.setColor(COLOR_HEADER);
                Lcd.drawText((DISPLAY_W - BOX_SIZE) / 2, baseY + 3, isMag ? "HDG" : "TRK");
                // hdg/trk value
                Lcd.setFont(Font::Sans28);
                Lcd.setColor(COLOR_WGREY);
                char buf[20];
                snprintf(buf, sizeof(buf), " % 4d°", heading);
                int16_t strWidth = Lcd.textWidth(buf);
                Lcd.drawText((DISPLAY_W / 2) - strWidth / 2 +5, baseY + 7, buf);
                heading_old = heading;
            }

        } else {
            // clear display when signal lost ---
            if (was_valid) {
                int baseY = DISPLAY_H / 2 + BOX_SIZE / 2;
                Lcd.setColor(COLOR_BLACK);
                Lcd.fillRect((DISPLAY_W - BOX_SIZE) / 2, baseY, BOX_SIZE, 40);
                heading_old = -1;   // force redraw when signal returns
            }
        }
    }

    was_valid = valid;

#ifdef HORIZON_TEST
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