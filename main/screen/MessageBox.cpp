/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "MessageBox.h"

#include "Colors.h"
#include "DrawDisplay.h"
#include "UiEvents.h"
#include "driver/time/Clock.h"
#include "AdaptUGC.h"
#include "logdefnone.h"

#include <mutex>

extern AdaptUGC *MYUCG;
MessageBox *MBOX; // the global representation

constexpr int CLOCK_DIVIDER = 8;

// A message is represented through
// - alert level (1,2,3,4)
// - a text message
// - a time-out in seconds (0 means default per alert level, a time-out >180 sec enforces a confirmation option)
// - has a pseudo unique id to identify messages for confirmation (e.g. to confirm a landing, or a flarm alarm)
ScreenMsg::ScreenMsg(int a, const char *str, int to) : alert_level(a), text(str), _time_out(to)
{
    if ( alert_level >= 5 ) {
        _id = alert_level;
    } else {
        _id = (rand() % 254) + 1; // generate a pseudo unique id != 0
    }
}

void MessageBox::createMessageBox()
{
    if ( ! MBOX ) {
        MBOX = new MessageBox();
    }
}

MessageBox::MessageBox() :
    ScreenElement(0, 0),
    Clock_I(CLOCK_DIVIDER),
    RotaryReceiver()
{
}

MessageBox::~MessageBox()
{
    Clock::stop(this);
    _msg_list.clear();
}

void MessageBox::resume()
{
    _active = true;

    if (!current && !_msg_list.empty()) {
        Clock::start(this);
    }
}

// Push a new message onto the message box. Returns the message ID.
// Message text gets copied into a new ScreenMsg instance
uint8_t MessageBox::pushMessage(int alert_level, const char *str, int to, bool confirm)
{
    if (_msg_list.size() >= 10) {
        ESP_LOGW(FNAME, "Message list full, dropping message: %s", str);
        return 0;
    }
    
    std::unique_ptr<ScreenMsg> msg = std::make_unique<ScreenMsg>(alert_level, str, to);
    uint8_t ret = msg->_id;
    {
        std::lock_guard<SemaphoreMutex> lock(_list_mutex);
        if ( alert_level >= 5 && !_msg_list.empty() && _msg_list.front()->_id == msg->_id) {
            _msg_list.front() = std::move(msg); // replace the front message with the new one if IDs match
        }
        else if ( alert_level >= 3 ) {
            _msg_list.push_front(std::move(msg));
        }
        else {
            _msg_list.push_back(std::move(msg));
        }
    }
    
    if ( alert_level >= 4 ) {
        _msg_to = 0; // trigger immediate display
    }
    if ( ! current && _active ) {
        Clock::start(this);
    }
    return ret;
}

// todo messages should have id's to make this work properly
void MessageBox::popMessage(uint8_t id)
{
    // only acts on the current message, if id matches or id is 0 (default)
    if ( id != 0 ) {
        if ( current && current->_id == id ) {
            _msg_to = 0; // trigger immediate display of next message
        }
    }
    else {
        // pop current message
        if ( current ) {
            _msg_to = 0; // trigger immediate display of next message
        }
    }
}

void MessageBox::keepMessage(uint8_t id, int to)
{
    if ( current && current->_id == id ) {
        int tmp_to = (to > 0) ? to :  current->alert_level * 10; // x 10 sec
        tmp_to *= (1000/(CLOCK_DIVIDER*Clock::TICK_ATOM)); // convert to ticks
        _msg_to = tmp_to; // reset time-out for current message
    }
}

// returns true in case a message is now on the display
bool MessageBox::nextMsg()
{
    {
        // make this block atomic
        std::lock_guard<SemaphoreMutex> lock(_list_mutex);
        if (!_msg_list.empty()) {
            current = std::move(_msg_list.front());
            _msg_list.pop_front();
        }
        else {
            current = nullptr;
        }
    }
    if ( ! current ) {
        // All done
        hide();
        return false;
    }
    if ( current->wantsConfirmation() ) {
        attach(); // observe rotary for confirmation
        current->text += ", please confirm";
    }

    const int16_t dwidth = MYUCG->getDisplayWidth();
    MYUCG->setFont(ucg_font_fub14_hr, true);
    const int16_t w = MYUCG->getStrWidth(current->text.c_str());
    _print_pos = 1;
    if  ( current->alert_level == 4 && w < dwidth ) {
        _print_pos = (dwidth - w) / 2; // center text
    }
    _flash_red = false;

    // set time counter
    _start_scroll = 0;
    _nr_scroll = std::max(w - dwidth +2, 0);
    _msg_to = (current->_time_out > 0) ? current->_time_out :  current->alert_level * 10; // x 10 sec
    _msg_to *= (1000/(CLOCK_DIVIDER*Clock::TICK_ATOM)); // convert to ticks

    show(true);
    return true;
}

void MessageBox::clip(bool on)
{
    if ( on && !_clipped ) {
        MYUCG->setClipRange(0, 0, MYUCG->getDisplayWidth(), MYUCG->getDisplayHeight() - MSG_BOX_HEIGHT);
    }
    else if ( !on && _clipped ) {
        MYUCG->undoClipRange();
    }
    _clipped = on;
}

// on a screen of its own: whole clears the box first, else the opaque text overwrites the previous one
void MessageBox::show(bool whole)
{
    if ( isAttached() ) {
        invalidate();
        return;
    }
    clip(false);
    if ( whole ) {
        clearBox();
    }
    paintText();
    clip(true);
}

void MessageBox::hide()
{
    if ( isAttached() ) {
        invalidate();
        return;
    }
    clip(false);
    clearBox();
}

void MessageBox::clearBox() const
{
    MYUCG->setColor(COLOR_BLACK);
    MYUCG->drawBox(0, MYUCG->getDisplayHeight() - MSG_BOX_HEIGHT, MYUCG->getDisplayWidth(), MSG_BOX_HEIGHT);
}

void MessageBox::paintText() const
{
    const int16_t dheight = MYUCG->getDisplayHeight();
    if ( current->alert_level == 1 || current->alert_level >= 5 ) {
        MYUCG->setColor(COLOR_BLUE);
    }
    else if ( current->alert_level == 2 ) {
        MYUCG->setColor(COLOR_WARN);
    }
    else {
        MYUCG->setColor(COLOR_RED);
    }
    MYUCG->drawHLine(0, dheight - MSG_BOX_HEIGHT, MYUCG->getDisplayWidth());

    MYUCG->setFont(ucg_font_fub14_hr, true);
    MYUCG->setFontPosBottom();
    MYUCG->setPrintPos(_print_pos, dheight-2);
    if ( _flash_red ) {
        MYUCG->setColor(COLOR_RED);
    }
    else {
        MYUCG->setColor(COLOR_WHITE);
    }
    MYUCG->print(current->text.c_str());
}

void MessageBox::paint(const BoundingBox &area) const
{
    if ( ! current ) {
        return;
    }
    clearBox();
    paintText();
}

void MessageBox::attached(bool on)
{
    if ( on ) {
        clip(false);
        const int16_t dheight = MYUCG->getDisplayHeight();
        setBounds(BoundingBox(0, dheight - MSG_BOX_HEIGHT, MYUCG->getDisplayWidth(), MSG_BOX_HEIGHT));
    }
    else if ( current ) {
        show(true);
    }
}

// drive and draw the message box
// only call when there are messages queued
void MessageBox::draw()
{
    ESP_LOGI(FNAME, "draw message");
    if ( _msg_to <= 0 ) {
        if ( ! nextMsg() ) {
            Clock::stop(this);
            ESP_LOGI(FNAME, "message tick stopped");
            return;
        }
    }

    if (!current->wantsConfirmation()) {
       _msg_to--;
    }

    _start_scroll++;
    if ( current->alert_level != 4 ) {
        // move text to expose the full message
        if (_start_scroll > (2000/(CLOCK_DIVIDER*Clock::TICK_ATOM)) && _nr_scroll > 0) {
            _nr_scroll--;
            _print_pos--;
            show(false);
        }
    }
    else if ( (_start_scroll % 2) == 0 ) {
        // flash the message
        _flash_red = _start_scroll & 0x2;
        show(false);
    }
}

int16_t MessageBox::getBoxWidth() const
{
    return MYUCG->getDisplayWidth();
}

int16_t MessageBox::getCharWidth(char c) const
{
    MYUCG->setFont(ucg_font_fub14_hr, true);
    return MYUCG->getCharWidth(c);
}

bool MessageBox::tick()
{
    int evt = ScreenEvent(ScreenEvent::MSG_BOX).raw;
    xQueueSend(uiEventQueue, &evt, 0);
    return false;
}

void MessageBox::press()
{
    popMessage();
    detach();
}
