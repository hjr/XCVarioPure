/*
 * SetupMenu.h
 *
 *  Created on: Feb 4, 2018
 *      Author: iltis
 */

#pragma once

#include "MenuEntry.h"

#include <cstdint>
#include <string>

class CharFilter {
public:
    CharFilter( const char *chset );
    bool isValidChar( char c );
    char succChar(char c);
    char predChar(char c);
private:
    struct {
        uint16_t upper:1;
        uint16_t lower:1;
        uint16_t digit:1;
        uint16_t special:1;
        uint16_t signs:1;
        uint16_t whitespace:1;
    } _flags;
};

class SetupMenuChar : public MenuEntry {
public:
    SetupMenuChar() = delete;
    SetupMenuChar(const char *title, const char *chset, int mlen, e_restart_mode_t restart = RST_NONE, int (*exit_action)(SetupMenuChar *p) = nullptr, const char *achar = 0);
    virtual ~SetupMenuChar() = default;
    void enter() override;
    void display(int mode = 0) override;
    void rot(int count);
    void press() override;
    void longPress() override;
    const char *value() const override;

    int valSize() { return _value.size(); };
    void reset();
    // Replace the value. A placeholder (e.g. "****") is shown, but editing starts with an empty value.
    void setValue(const char *v, bool placeholder = false);
    bool isPlaceholder() const { return _placeholder; }
    bool isDirty() const { return _dirty; }     // a character was actually altered
    bool wasBlank() const { return _blank; }    // the edited value consisted of white space only (trimmed to empty)

private:
    void trim();
    CharFilter _chfilter;
    int16_t _m_len = 0; // max length of the char array
    bool _mode = false; // false: select char index, true: edit character
    int16_t _char_index = 0; // position of character to be altered
    std::string _value; // current value as string
    int (*_exit_action)(SetupMenuChar *p);
    bool _dirty = false;
    bool _placeholder = false;
    bool _blank = false;
};
