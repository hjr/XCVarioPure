/*
 * SetupMenu.cpp
 *
 *  Created on: Feb 4, 2018
 *      Author: iltis
 */
#include "MenuEntry.h"

#include "SetupMenu.h"
#include "setup/SetupCommon.h"
#include "driver/display/Colors.h"
#include "driver/audio/ESPAudio.h"
#include "driver/display/Lcd.h"
#include "logdefnone.h"

#include <esp_memory_utils.h>

#include <cstdint>
#include <algorithm>
#include <cstdlib>
#include <cstring>
#ifdef DEBUG_AND_TEST
#include <cstdio>
#endif

extern MenuEntry *MenuRoot;

MenuEntry* MenuEntry::current = nullptr;
uint8_t MenuEntry::_restart = 0;
int16_t MenuEntry::cur_indent;
int16_t MenuEntry::cur_row;
int16_t MenuEntry::dwidth;
int16_t MenuEntry::dheight;

// What the help area currently shows, to skip or limit redraws
static const char *s_help_txt = nullptr; // nullptr: unknown
static int16_t s_help_ln = 0;            // first line
static int16_t s_help_cnt = 0;           // nr of drawn lines
static bool s_help_fits = true;

void MenuEntry::helpScreenDirty()
{
    s_help_txt = nullptr;
}

// The lower scroll arrow lives in the help area, restore it after the help got (re-)drawn
// or cleared, as long as the menu itself is on screen (and not a full screen leaf).
static void restoreScrollMarks(int16_t help_ln)
{
    SetupMenu *m = MenuEntry::getCurrentMenu();
    if ( m && m->firstHelpLine() == help_ln
        && (MenuEntry::getCurrent() == m || MenuEntry::getCurrent()->isInline()) ) {
        m->drawScrollMarks();
    }
}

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
	dwidth = Lcd.width();
	dheight = Lcd.height();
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
int16_t MenuEntry::menuPrintLn(const char* str, int ln, int x) const {
    return x + Lcd.drawText(x, (ln+1)*LINE_HEIGHT, str);
}

void MenuEntry::menuClearLn(int ln) const {
    Lcd.setColor(COLOR_BLACK);
    Lcd.fillRect(1, ln * LINE_HEIGHT + 1, dwidth - 2, LINE_HEIGHT);
    Lcd.setColor(COLOR_WHITE);
}

void MenuEntry::menuPrintChar(char chr, int ln, int x) const {
    if ( chr == ' ' ) {
        chr = '_';
    }
    const char str[2] = {chr, 0};
    Lcd.drawText(x, (ln+1)*LINE_HEIGHT, str);
}

void MenuEntry::printTitle() const {
    Lcd.setFont(Font::Sans20);
    if ( _title[0] != '\0' ) {
        menuPrintLn("  <", 0);
        menuPrintLn(_title, 0, 30);
    }
}

void MenuEntry::reBoot(int s) {
    delete AUDIO;
    clear();
    Lcd.drawText(10, 50, "...rebooting now");
    SetupCommon::commitDirty();
    vTaskDelay(s * 1000 / portTICK_PERIOD_MS);
    esp_restart();
}

// void MenuEntry::uprint( int x, int y, const char* str ) {
// 	Lcd.drawText(x, y, str);
// }

void MenuEntry::SavedDelay(bool showit)
{
	if ( showit ) {
		helpScreenDirty();
		Lcd.setColor(COLOR_BLACK);
		Lcd.fillRect(1, dheight-LINE_HEIGHT, dwidth, LINE_HEIGHT);
		Lcd.setColor(COLOR_WHITE);
		Lcd.drawText(1, dheight-3, "Saved");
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
    helpScreenDirty(); // the text behind the pointer may change
#ifdef DEBUG_AND_TEST
    if ( helptext && nrOfHelpLines() > maxLines() - SetupMenu::menuRows() - 1 ) {
        std::printf("Help too long for '%s': %d lines\n", _title, nrOfHelpLines());
    }
#endif
}

// Word wrap the help text to the display width in one forward pass.
// Breaks at the last space that fits, at '\n', or hard within a word wider than the display.
// With draw, the lines get printed from line first_ln on, as far as the display reaches.
// Returns the number of lines the text needs.
int MenuEntry::layoutHelp(int16_t first_ln, bool draw) const
{
    Lcd.setFont(Font::Sans20);
    int lines = 0;
    const char *line = helptext;
    while ( *line ) {
        const char *p = line;
        const char *space = nullptr; // last break opportunity
        int16_t w = 0;
        while ( *p && *p != '\n' ) {
            if ( *p == ' ' ) {
                space = p; // a space may overflow, it gets dropped at the break
            }
            w += Lcd.charWidth(*p);
            if ( w > dwidth ) {
                break;
            }
            p++;
        }
        const char *end = p;  // end of the printed part
        const char *next = p; // start of the next line
        if ( *p == '\n' ) {
            next = p + 1;
        }
        else if ( *p && space ) {
            end = space; // word wrap
            next = space + 1;
        }
        else if ( *p && p == line ) {
            end = next = p + 1; // not even one char fits, avoid a dead loop
        }

        if ( draw && first_ln + lines < maxLines() ) {
            char lbuf[100];
            int16_t len = std::min<int16_t>(end - line, sizeof(lbuf) - 1);
            std::memcpy(lbuf, line, len);
            lbuf[len] = '\0';
            menuPrintLn(lbuf, first_ln + lines);
        }
        lines++;
        line = next;
    }
    return lines;
}

void MenuEntry::doHighlight(int sel) const
{
	Lcd.setColor(COLOR_WHITE);
	Lcd.drawFrame(1, (sel+1)*LINE_HEIGHT+2, dwidth - 1, LINE_HEIGHT);
}

void MenuEntry::unHighlight(int sel) const
{
	Lcd.setColor(COLOR_BLACK);
	Lcd.drawFrame(1, (sel+1)*LINE_HEIGHT+2, dwidth - 1, LINE_HEIGHT);
}

void MenuEntry::indentHighlight(int sel)
{
	cur_indent = Lcd.textWidth(_title) + 4;
	cur_row = sel+1;
	Lcd.setColor(COLOR_BLACK);
	Lcd.drawFrame(1, cur_row*LINE_HEIGHT + 2, dwidth - 1, LINE_HEIGHT);
	Lcd.setColor(COLOR_WHITE);
	Lcd.drawFrame(cur_indent, cur_row*LINE_HEIGHT + 2, dwidth-cur_indent, LINE_HEIGHT);
}

void MenuEntry::indentPrintLn(const char *str) const
{
	Lcd.setColor(COLOR_BLACK);
	Lcd.fillRect(cur_indent+3, cur_row*LINE_HEIGHT + 6, dwidth-3, 19);
	Lcd.setColor(COLOR_WHITE);
	menuPrintLn(str, cur_row, cur_indent+7);
}

void MenuEntry::focusPosLn(const char *str, int16_t pos, bool mode) const
{
    indentPrintLn(str);
    if ( mode ) {
        Lcd.setColor(COLOR_RED);
    } else {
        Lcd.setColor(COLOR_YELLOW);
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
        w = Lcd.textWidth(pbuf);
    }
    // behind the end, e.g. of an empty value, there is no character to highlight: show a cursor mark
    menuPrintChar(pos < len ? str[pos] : '_', cur_row, cur_indent+7 + w);
}

// Leafs edit inline on their menu row, the help goes below the menu window.
// Only entries with own full screen views are excluded, as well as leafs started
// standalone under the root (e.g. QNH at boot-up): there is no menu to inline into.
bool MenuEntry::canInline() const
{
    return isLeaf() && !bits._never_inline && !isFirstLevel();
}

int MenuEntry::nrOfHelpLines() const
{
    return helptext ? layoutHelp(0, false) : 0;
}

// In case inline is requested: Try to squeeze the help under
// the parents menu lines,
// returns true when help lines fit on the display
bool MenuEntry::showHelp(bool inln)
{
    ESP_LOGI(FNAME, "MenuEntry showHelp() %s inline=%d", _title, inln);
    if ( ! helptext ) {
        return true; // no help text fits always
    }
    int16_t first_hln = firstHelpLine();
    if (inln) {
        first_hln = MenuEntry::getCurrentMenu()->firstHelpLine();
    }
    if ( helptext == s_help_txt && first_hln == s_help_ln ) {
        return s_help_fits; // already on display
    }

    if ( s_help_txt && first_hln == s_help_ln ) {
        // clear only the lines of the previous help
        int16_t hy = first_hln * LINE_HEIGHT + 2;
        Lcd.setColor(COLOR_BLACK);
        Lcd.fillRect(0, hy, dwidth, std::min<int16_t>(s_help_cnt * LINE_HEIGHT, dheight - hy - 1));
    }
    else {
        clearHelpLines(first_hln);
    }
    Lcd.setColor(COLOR_BBLUE);
    Lcd.drawLine(30, first_hln * LINE_HEIGHT + 2, dwidth - 30, first_hln * LINE_HEIGHT + 2);  // separator
    Lcd.setColor(COLOR_WHITE);

    // option to fit the help under the menu lines
    int16_t lines = layoutHelp(first_hln, true);
    s_help_txt = helptext;
    s_help_ln = first_hln;
    s_help_cnt = std::min<int16_t>(lines, maxLines() - first_hln);
    s_help_fits = lines <= maxLines() - first_hln;
    restoreScrollMarks(first_hln);
    return s_help_fits;
}

void MenuEntry::clear() {
    helpScreenDirty();
    Lcd.setColor(COLOR_BLACK);
    Lcd.fillRect(0, 0, dwidth, dheight);
    Lcd.setColor(COLOR_WHITE);
}

void MenuEntry::clearHelpLines(int16_t ln) const
{
	ESP_LOGI(FNAME,"clearHelpLines %s", _title);
	helpScreenDirty();
	int16_t hy = ln * LINE_HEIGHT + 2;
	Lcd.setColor(COLOR_BLACK);
	Lcd.fillRect(0, hy, dwidth, dheight-hy-1);
	Lcd.setColor(COLOR_WHITE);
	restoreScrollMarks(ln);
}
