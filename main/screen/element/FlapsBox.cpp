/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "FlapsBox.h"

#include "Flap.h"
#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "comm/DeviceMgr.h"
#include "protocol/NMEA.h"
#include "driver/audio/ESPAudio.h"
#include "driver/time/Clock.h"
#include "math/Floats.h"
#include "math/Units.h"
#include "sensor/imu/Accelerometer.h"
#include "setup/SetupNG.h"
#include "screen/MessageBox.h"
#include "logdefnone.h"

#include <cstdio>
#include <algorithm>
#include <cmath>


constexpr const int16_t BAND_OFF   = 26;
constexpr const int16_t BOX_WIDTH  = 28;
constexpr const int16_t BOX_CORNER = 6;
constexpr const int16_t LABEL_SPACING = 26;
constexpr const int     SOUND_LATENCY = 5000; // msec to wait before making sound at all
constexpr second_t      FP_TAU = 1.5f;        // the indicator's damping, at the draw period of 0.3 s

int16_t FlapsBox::BOX_LENGTH = BOX_WIDTH * 3;

/////////////////////////
// FBoxStateHash
/////////////////////////
FBoxStateHash::FBoxStateHash(float f, int16_t c_pix) :
    wkidx10( fast_iroundf(f*10.) )
{
    center_pix = c_pix;
}

bool FBoxStateHash::operator!=(const FBoxStateHash &other) const noexcept
{
    // position of the wk labels
    if ( wkidx10 != other.wkidx10 ) return true;
    // position of the speed band
    if ( center_pix != other.center_pix ) return true;
    return false;
}

/////////////////////////
// FlapsBox
/////////////////////////
FlapsBox::FlapsBox(Flap* flap, int16_t cx, int16_t cy, bool vertical) :
    ScreenElement(cx, cy),
    _flap(flap),
    _fp_filter(LowPassFilterT<float>::alphaFromTau(FP_TAU, 0.3f)),
    _last_event(0,0),
    _vertical(vertical)
{
    Lcd.setFont(Font::Sans17);
    _LFH = Lcd.font().height() + 4;
    ESP_LOGI(FNAME, "FlapsBox label height %d, a%d d%d", _LFH, Lcd.font().ascent, Lcd.font().descent);
    _bbox = BoundingBox(_ref.x - 5, _ref.y - BOX_LENGTH/2 - BOX_CORNER, BOX_WIDTH + 6, BOX_LENGTH + 2 * BOX_CORNER + 1);
}

BoundingBox FlapsBox::bandBox() const
{
    return BoundingBox(_ref.x, _ref.y - BOX_LENGTH / 2, BOX_WIDTH + 1, BOX_LENGTH + 1);
}

// void FlapsBox::setLength(int16_t length)
// {
//     BOX_LENGTH = length;
//     ESP_LOGI(FNAME, "setLength %d, PIX_PER_MPS %.3f", BOX_LENGTH, PIX_PER_MPS);
// }

void FlapsBox::paint(const BoundingBox &area) const
{
    Lcd.setColor(DARK_DGREY);
    Lcd.fillRoundRect(_ref.x, _ref.y - BOX_LENGTH/2 - BOX_CORNER, BOX_WIDTH, 2 * BOX_CORNER + 1, BOX_CORNER);
    Lcd.fillRoundRect(_ref.x, _ref.y + BOX_LENGTH/2 - BOX_CORNER, BOX_WIDTH, 2 * BOX_CORNER + 1, BOX_CORNER);

    Lcd.setColor(COLOR_WHITE);
    Lcd.setClip(BoundingBox(_ref.x - 5, _ref.y - BOX_WIDTH/2, 6, BOX_WIDTH + 1));
    Lcd.drawRoundFrame(_ref.x - 5, _ref.y - BOX_WIDTH/2, 11, BOX_WIDTH + 1, 4);
    Lcd.undoClip();

    drawLabels(_state);
}

void FlapsBox::drawLabels(FBoxStateHash cs) const
{
    ESP_LOGI(FNAME, "draw wkf=%.1f, %d", cs.wkidx10/10.f, cs.center_pix);
    const BoundingBox band = bandBox();
    Lcd.setClip(band);

    // background speed band
    Lcd.setColor(DARK_DGREY);
    Lcd.fillRect(band.origin.x, band.origin.y, band.size.x, band.size.y);
    int16_t green_top =  _ref.y + cs.center_pix - BOX_WIDTH/2;
    if ( green_top < band.bottom() ) { // the green part
        Lcd.setColor(COLOR_DGREEN);
        Lcd.fillRect(band.origin.x, green_top, band.size.x, BOX_WIDTH);
    }
    Lcd.setBackground(COLOR_BLACK);

    // max. three foreground labels
    Lcd.setFont(Font::Sans20);
    const int from = std::max((int)(fast_floorf(cs.getWk() - 0.8)), 0);
    const int to   = std::min(fast_iroundf(cs.getWk() + 1.3), _flap->getNrPositions() - 1);
    for (int wk = from; wk <= to; wk++)
    {
        const char *label = _flap->getFL(wk)->label;
        int16_t pixoff = -(cs.getWk() - wk) * LABEL_SPACING; // 20 pixels per flap step
        // ESP_LOGI(FNAME, "wk %d, pixoff %d", wk, pixoff);
        int16_t lwidth = Lcd.textWidth(label);
        if ( cs.wkidx10/10 == wk ) {
            Lcd.setColor(COLOR_WHITE); // highlight the recommendation, or current position
        } else {
            Lcd.setColor(COLOR_HEADER_LIGHT);
        }
        Lcd.drawText(_ref.x + (BOX_WIDTH - lwidth)/2 + 1, _ref.y + pixoff + _LFH/2, label);
    }

    // box frame
    Lcd.setColor(COLOR_WHITE);
    Lcd.fillRect(band.origin.x, _ref.y - 14, BOX_WIDTH, 1);
    Lcd.fillRect(band.origin.x, _ref.y + 14, BOX_WIDTH, 1);
    Lcd.undoClip();
}

// currently called ca. every 0,3sec, 
// but only redraws when the position changes enough to change the state hash
void FlapsBox::draw(mps_t ias)
{
    float curr_fp;
    bool have_sens = Flap::sensAvailable();
    float flap_ideal = _flap->getOptimum(ias);
    // the speed band at the load corrected speed getOptimum() takes, the flap speeds rise with sqrt(g)
    mps_t v_g = ias / std::sqrt(accSensor ? std::max(accSensor->getGload(), 0.3f) : 1.f);
    if ( have_sens ) {
        curr_fp = flap_pos.get();
        ESP_LOGI(FNAME, "flap position from sensor: %1.2f", curr_fp);
        // rasterize to .0, and .5
        float fp_base = fast_floorf(curr_fp);
        if ( curr_fp - fp_base < 0.25f ) {
            curr_fp = fp_base;
        } else if ( curr_fp - fp_base < 0.75f ) {
            curr_fp = fp_base + 0.5f;
        } else {
            curr_fp = fp_base + 1.f;
        }
    } else {
        curr_fp = std::roundf(flap_ideal); // without sensor, just show the recommendation, and play sound when it changes
    }
    // damp speed of indicator to make it good readable
    curr_fp = _fp_filter.filter(curr_fp);

    if ( airborne.get() == false ) {
        // on ground, set the ias virtually into the green band for the correct start position
        flap_ideal = flap_takeoff.get();
        v_g = _flap->getSpeed(flap_ideal); // pretend start speed
        ESP_LOGI(FNAME, "on ground, set ias to %.1f for flap position %.1f", v_g, flap_ideal);
    }

    mps_t minv, maxv;
    minv = _flap->getSpeedBand(curr_fp, maxv);
    float pix_per_mps = std::max(BAND_OFF / (maxv - minv), 4.f); // ensure a minimum for level 0 (ca. 180 - VNE)
    int16_t band_offset = std::clamp((int16_t)fast_iroundf((_flap->getSpeed(curr_fp) - v_g) * pix_per_mps), (int16_t)-BAND_OFF, BAND_OFF);
    ESP_LOGI(FNAME,"bandoff - wkset: %.1f -> %.1fmps wkideal: %.1f pix_per_mps %.3f", curr_fp, _flap->getSpeed(curr_fp), flap_ideal, pix_per_mps);
    minv -= v_g;
    maxv -= v_g;
    // the three variables that define the box state
    FBoxStateHash current_state( curr_fp, band_offset);
    if ( current_state != _state ) {
        ESP_LOGI(FNAME,"wkf:%.1f bo:%d minv:%.1f maxv:%.1f v_g:%.1f", current_state.getWk(), band_offset, minv, maxv, v_g);
        damage(bandBox());
    }

    // Check on logging
    if ( logging.get() == LOGG_RAW_SENSOR_DATA && _state.wkidx10 != current_state.wkidx10 ) {
        ProtocolItf *prtcl = DEVMAN->getProtocol(NAVI_DEV, XCVARIO_P);
        if ( prtcl ) {
            (static_cast<NmeaPrtcl*>(prtcl))->sendXcvIntItem("FLP", current_state.wkidx10);
        }
    }

    _state = current_state;

    if ( flapbox_enable.get() == (uint8_t)flap_box_conf::FLAP_BOX_VIS ) {
        return; // only show the indicator, do not play sounds
    }

    // do sounds when stepping over the speed range (with sensor),
    // or when the recommended position changes (without sensor)
    int16_t flap_idx = fast_iroundf(curr_fp);
    if ( have_sens ) {
        _last_flap_idx = flap_idx; // keep in sync with actual position, option to not play any sound
        if ( minv > 0. && flap_idx < _flap->getNrPositions()-1 ) { // slipped below the speed band
            flap_idx++;
        }
        else if ( maxv < 0. && flap_idx > 0 ) { // exceeded the speed band
            flap_idx--;
        }
    }

    // play sounds after some latency
    if ( flap_idx != _last_flap_idx ) {
        SwitchEvent current_event = SwitchEvent(_last_flap_idx, flap_idx);
        if ( current_event != _last_event ) {
            if ( Clock::getMillis() - _snd_event_time > SOUND_LATENCY ) {
                ESP_LOGI(FNAME, "flap_idx changed from %d to %d", _last_flap_idx, flap_idx);
                if ( flap_idx > _last_flap_idx ) {
                    // flap back sound
                    AUDIO->startSound(AUDIO_FLAP_BACK, true);
                } else {
                    // flap forward sound
                    AUDIO->startSound(AUDIO_FLAP_FORWARD, true);
                }
                _last_event = current_event;
                _same_event_to = 200;
                _last_flap_idx = flap_idx;
            }
        }
        else {
            if ( _same_event_to > 0 ) {
                _same_event_to--;
            } else {
                // reset to allow sound again
                _last_event = SwitchEvent(0,0);
            }
        }
    }
    else {
        // reset latency counter when back in same position
        _snd_event_time = Clock::getMillis();
        _last_event = SwitchEvent(0,0);
    }

}

void FlapsBox::update(uint32_t tick)
{
    if ( tick % 3 ) {
        return;
    }
    draw(ias.get());
    static bool speed_msg_shown = false; // once after boot
    if ( FLAP->getNrPositions() == 0 && ! speed_msg_shown ) {
        MBOX->pushMessage(2, "Pls. set flap speeds" );
        speed_msg_shown = true;
    }
}
