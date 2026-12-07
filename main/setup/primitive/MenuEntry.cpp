/*
 * SetupMenu.cpp
 *
 *  Created on: Feb 4, 2018
 *      Author: iltis
 */
#include "MenuEntry.h"

#include "SetupMenu.h"
#include "setup/SetupCommon.h"
#include "Colors.h"
#include "driver/audio/ESPAudio.h"
#include "AdaptUGC.h"
#include "logdefnone.h"

#include <esp_memory_utils.h>

#include <cstdint>
#include <algorithm>
#include <cstdlib>
#include <cstring>
#ifdef DEBUG_AND_TEST
#include <cstdio>
#endif

extern AdaptUGC *MYUCG;
extern MenuEntry *MenuRoot;

MenuEntry* MenuEntry::current = nullptr;
uint8_t MenuEntry::_restart = 0;
int16_t MenuEntry::cur_indent;
int16_t MenuEntry::cur_row;
int16_t MenuEntry::dwidth;
int16_t MenuEntry::dheight;

// help line break offsets of the help text on display, shared by all entries
static uint8_t s_help_brk[MAX_HELP_LINES];

MenuEntry::MenuEntry(const char *t) :
    RotaryReceiver(),
    _title(t ? t : "")
{
    if ( t && !esp_ptr_in_drom(t) ) {
        // e.g. built at runtime in a buffer, keep an own copy
        _title = strdup(t);
        bits._own_title = true;
    }
}

MenuEntry::~MenuEntry()
{
    if ( bits._own_title ) {
        free(const_cast<char*>(_title));
    }
}

void MenuEntry::grabDisplaySize()
{
	dwidth = MYUCG->getDisplayWidth();
	dheight = MYUCG->getDisplayHeight();
}

void MenuEntry::escape()
{
	exit(-1); // exit all levels
}


// const MenuEntry* MenuEntry::findMenu(const char *title) const
// {
// 	ESP_LOGI(FNAME,"MenuEntry findMenu() %s %p", title, this );
// 	if( _title == title ) {
// 		ESP_LOGI(FNAME,"Menu entry found for start %s", title );
// 		return this;
// 	}
// 	return nullptr;
// }

// ln is the line enumeration, starting with 0
void MenuEntry::menuPrintLn(const char* str, int ln, int x) const {
    MYUCG->setPrintPos(x,(ln+1)*LINE_HEIGHT);
    MYUCG->print(str);
}

void MenuEntry::menuClearLn(int ln) const {
    MYUCG->setColor(COLOR_BLACK);
    MYUCG->drawBox(1, ln * LINE_HEIGHT + 1, dwidth - 2, LINE_HEIGHT);
    MYUCG->setColor(COLOR_WHITE);
}

void MenuEntry::menuPrintChar(char chr, int ln, int x) const {
    if ( chr == ' ' ) {
        chr = '_';
    }
    MYUCG->setPrintPos(x,(ln+1)*LINE_HEIGHT);
    MYUCG->print(chr);
}

void MenuEntry::printTitle() const {
    MYUCG->setFont(ucg_font_fub14_hr, true);
    if ( _title[0] != '\0' ) {
        menuPrintLn("  <", 0);
        menuPrintLn(_title, 0, 30);
    }
}

void MenuEntry::reBoot(int s) {
    delete AUDIO;
    clear();
    MYUCG->setPrintPos(10, 50);
    MYUCG->print("...rebooting now");
    SetupCommon::commitDirty();
    vTaskDelay(s * 1000 / portTICK_PERIOD_MS);
    esp_restart();
}

// void MenuEntry::uprint( int x, int y, const char* str ) {
// 	MYUCG->setPrintPos(x,y);
// 	MYUCG->print( str );
// }

void MenuEntry::SavedDelay(bool showit)
{
	if ( showit ) {
		MYUCG->setColor( COLOR_BLACK );
		MYUCG->drawBox(1, dheight-LINE_HEIGHT, dwidth, LINE_HEIGHT);
		MYUCG->setPrintPos(1, dheight-3);
		MYUCG->setColor( COLOR_WHITE );
		MYUCG->print("Saved");
		vTaskDelay(pdMS_TO_TICKS(650));
	}
}


// Handle the basics to jump in- and out of setup menu levels
void MenuEntry::enter() {
    if (isLocked()) {
        return;
    }
    current = this;

    // enter a level of setup menu
    attach();  // set rotary focus
    if (isLeaf()) {
        if (canInline()) {
            showHelp(true);
            bits._is_inline = true;
        } else {
            clear();
            showHelp();
        }
    }
    display();
    ESP_LOGI(FNAME,"MenuEntry %p enter %p", this, getCurrentMenu() );
}

void MenuEntry::exit(int ups) {
    // exit a level of setup menu
    if (ups != 0 && _parent != 0) {
        detach();
        current = _parent;
        current->exit(--ups); // display parent
        return; // stop further execution after recursive exit
    }
    display();
    ESP_LOGI(FNAME, "MenuEntry exit %p to %p", this, current);
}

void MenuEntry::regParent(SetupMenu *p)
{
    assert( _parent == nullptr );
    _parent = p;
}

bool MenuEntry::isFirstLevel() const
{
    // parent is root
    return  _parent == MenuRoot;
}

SetupMenu *MenuEntry::getCurrentMenu()
{
    if (current) {
        return current->isLeaf() ? current->getParent() : static_cast<SetupMenu*>(current);
    }
    return nullptr;
}

void MenuEntry::setHelp( const char *txt )
{
    helptext = txt;
#ifdef DEBUG_AND_TEST
    if ( helptext && nrOfHelpLines() > maxLines() - SetupMenu::menuRows() - 1 ) {
        std::printf("Help too long for '%s': %d lines\n", _title, nrOfHelpLines());
    }
#endif
}

// Wrap the text to the display width, fills s_help_brk with the start offsets
// of the 2nd, 3rd.. line (0 terminated), returns the number of lines.
int MenuEntry::wrapHelp(const char *txt)
{
    s_help_brk[0] = 0;
    MYUCG->setFont(ucg_font_fub14_hr);
    int16_t nlidx = MYUCG->IdxToTextWidth(txt, dwidth);
    if (nlidx == 0) {
        return 1; // fits in one line, no need to split
    }
    const char *nlptr = reinterpret_cast<const char*>(std::memchr(txt, '\n', nlidx));
    if ( nlptr != nullptr ) {
        nlidx = nlptr - txt; // force split at first newline, ignore width
    }

    const char* p = txt + nlidx;
    int16_t nlidx_prev = 0;
    int lines = 0;
    while (lines < MAX_HELP_LINES) {
        // go backwards, find the last space before end_idx
        while ( (p > txt) ) {
            if ( (*p == ' ') || (*p == '\n') ) {
                p++;
                nlidx++;
                break;
            }
            p--;
            nlidx--;
        }
        s_help_brk[lines] = nlidx_prev + nlidx;
        nlidx_prev = s_help_brk[lines];
        lines++;
        // get the potential next line end
        nlidx = MYUCG->IdxToTextWidth(p, dwidth);
        if ( nlidx == 0 ) {
            break;
        }
        nlptr = reinterpret_cast<const char*>(std::memchr(p, '\n', nlidx));
        if ( nlptr != nullptr ) {
            nlidx = nlptr - p;
        }
        p += nlidx;
    }

    if ( lines < MAX_HELP_LINES ) {
        s_help_brk[lines] = 0; // mark end of help text
    }
    ESP_LOGI(FNAME,"wrapHelp() lines %d, %d,%d,%d", lines, s_help_brk[0], s_help_brk[1], s_help_brk[2] );
    return lines + 1;
}

void MenuEntry::doHighlight(int sel) const
{
	MYUCG->setColor(COLOR_WHITE);
	MYUCG->drawFrame(1, (sel+1)*LINE_HEIGHT+2, dwidth-2, LINE_HEIGHT-1 );
}

void MenuEntry::unHighlight(int sel) const
{
	MYUCG->setColor(COLOR_BLACK);
	MYUCG->drawFrame(1, (sel+1)*LINE_HEIGHT+2, dwidth-2, LINE_HEIGHT-1 );
}

void MenuEntry::indentHighlight(int sel)
{
	cur_indent = MYUCG->getStrWidth(_title) + 4;
	cur_row = sel+1;
	MYUCG->setColor(COLOR_BLACK);
	MYUCG->drawFrame(1, cur_row*LINE_HEIGHT + 2, dwidth-2, LINE_HEIGHT-1);
	MYUCG->setColor(COLOR_WHITE);
	MYUCG->drawFrame(cur_indent, cur_row*LINE_HEIGHT + 2, dwidth-cur_indent-1, LINE_HEIGHT-1);
}

void MenuEntry::indentPrintLn(const char *str) const
{
	MYUCG->setColor(COLOR_BLACK);
	MYUCG->drawBox(cur_indent+3, cur_row*LINE_HEIGHT + 6, dwidth-3, 19);
	MYUCG->setColor(COLOR_WHITE);
	menuPrintLn(str, cur_row, cur_indent+7);
}

void MenuEntry::focusPosLn(const char *str, int16_t pos, bool mode) const
{
    indentPrintLn(str);
    if ( mode ) {
        MYUCG->setColor(COLOR_RED);
    } else {
        MYUCG->setColor(COLOR_YELLOW);
    }
    int16_t len = strlen(str);
    if ( pos > len ) {
        pos = len;
    }
    int16_t w = 0;
    if ( pos > 0) {
        char pbuf[100];
        strncpy(pbuf, str, pos);
        pbuf[pos] = '\0';
        w = MYUCG->getStrWidth(pbuf);
    }
    // behind the end, e.g. of an empty value, there is no character to highlight: show a cursor mark
    menuPrintChar(pos < len ? str[pos] : '_', cur_row, cur_indent+7 + w);
}

// Leafs edit inline on their menu row, the help goes below the menu window.
// Only entries with own full screen views are excluded.
bool MenuEntry::canInline() const
{
    return isLeaf() && !bits._never_inline;
}

int MenuEntry::nrOfHelpLines() const
{
    return helptext ? wrapHelp(helptext) : 0;
}

// In case inline is requested: Try to squeeze the help under
// the parents menu lines,
// returns true when help lines fit on the display
bool MenuEntry::showHelp(bool inln)
{
    ESP_LOGI(FNAME, "MenuEntry showHelp() %s inline=%d", _title, inln);
    bool ret = true; // no help text fits always
    if (helptext) {
        // option to fit the help under the menu lines
        int needed_ln = wrapHelp(helptext);
        int16_t first_hln = firstHelpLine();
        if (inln) {
            first_hln = MenuEntry::getCurrentMenu()->firstHelpLine();
        }
        if ( needed_ln > maxLines() - first_hln) {
            ret = false;
        }

        clearHelpLines(first_hln);
        MYUCG->setColor(COLOR_BBLUE);
        MYUCG->drawLine(30, first_hln * LINE_HEIGHT + 2, dwidth - 30, first_hln * LINE_HEIGHT + 2);  // separator
        MYUCG->setColor(COLOR_WHITE);

        if ( s_help_brk[0] == 0 ) {
            // just one line
            menuPrintLn(helptext, first_hln);
            ESP_LOGI(FNAME,"MenuEntry showHelp() line 0: '%s'",  helptext );
        }
        else {
            // multiple lines
            int16_t start = 0;
            int16_t i;
            char lbuf[100];
            for (i=0; i < MAX_HELP_LINES && s_help_brk[i] != 0; i++) {
                int16_t len = std::min<int16_t>(s_help_brk[i] - start, sizeof(lbuf) - 1);
                std::memcpy(lbuf, helptext + start, len);
                lbuf[len] = '\0';
                ESP_LOGI(FNAME,"MenuEntry showHelp() line %d: '%s'", i, lbuf );
                menuPrintLn(lbuf, first_hln + i);
                start = s_help_brk[i];
            }
            menuPrintLn(helptext + start, first_hln + i);
        }
    }
    return ret;
}

void MenuEntry::clear() {
    MYUCG->setColor(COLOR_BLACK);
    MYUCG->drawBox(0, 0, dwidth, dheight);
    MYUCG->setColor(COLOR_WHITE);
}

void MenuEntry::clearHelpLines(int16_t ln) const
{
	ESP_LOGI(FNAME,"clearHelpLines %s", _title);
	int16_t hy = ln * LINE_HEIGHT + 2;
	MYUCG->setColor(COLOR_BLACK);
	MYUCG->drawBox(0, hy, dwidth, dheight-hy-1);
	MYUCG->setColor(COLOR_WHITE);
}
