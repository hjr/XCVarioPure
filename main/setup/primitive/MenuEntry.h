/*
 * MenuEntry.h
 *
 *  Created on: Feb 4, 2018
 *      Author: iltis
 */

#pragma once

#include "driver/gpio/ESPRotary.h"
#include "setup/SetupMenuCommon.h"

#include <string>
#include <cstdint>

struct bitfield {
    e_restart_mode_t _restart :2;
    bool _end_menu            :1; // just terminate the containing menu (two levels up)
    bool _end_setup           :1; // terminate the whole setup (exit to main screen)
    bool _locked              :1; // cannot enter
    bool _is_inline           :1; // inline menu
    bool _never_inline        :1; // never inline menu
    bool _live_update         :1; // update value on rotation
    uint8_t _precision        :4;
    bool _own_title           :1; // title is a heap copy, not a literal in flash
};

// restart bit field
constexpr uint8_t RESTART_SCHEDULED = 0x80;
constexpr uint8_t RESTART_BT_CHANGE = 0x01; // because of BT change
constexpr uint8_t RESTART_WIFI_CHANGE = 0x02; // because of WIFI change

constexpr const int16_t LINE_HEIGHT = 25;

// forwards
class PressureSensor;
class SetupMenu;
class ScreenRoot;

class MenuEntry : public RotaryReceiver
{
	friend class ScreenRoot;

public:
	MenuEntry(const char *t);
	virtual ~MenuEntry();
	MenuEntry(const MenuEntry&) = delete;
	MenuEntry& operator=(const MenuEntry&) = delete;

	static void grabDisplaySize();

	// from RotaryReceiver
	void release() override {} // not used
	void escape() override;

	// own API
	virtual void enter();
	virtual void exit(int ups=1);
	virtual void display( int mode=0 ) = 0;
	virtual void refresh() {} // reread temp values coping with side efects on refreshing the display
	virtual constexpr bool isLeaf() const { return true; }
	virtual bool isHeader() const { return false; } // section header line, not selectable
	virtual const char* value() const = 0; // content as string
    virtual int16_t firstHelpLine() const { return maxLines() / 2; };

	void lock() { bits._locked = true; }
	void unlock() { bits._locked = false; }
	bool isLocked() const { return bits._locked; }
	bool isInline() const { return bits._is_inline; }
	void setNeverInline() { bits._never_inline = true; }
	void setTerminateMenu() { bits._end_menu = true; }
	void setTerminateSetup() { bits._end_setup = true; }

	// helper
	const char* getTitle() const { return _title; }
	SetupMenu* getParent() const { return _parent; }
	void regParent(SetupMenu* p);
	bool isFirstLevel() const;
    static MenuEntry *getCurrent() { return current; }
    static SetupMenu *getCurrentMenu();
	void setHelp( const char *txt );
    bool hasHelp() const { return helptext != nullptr; }
	void doHighlight(int sel) const;
    void unHighlight(int sel) const;
    void indentHighlight(int sel);
	void indentPrintLn(const char *str) const;
	void focusPosLn(const char *str, int16_t pos, bool mode=false) const;
	bool canInline() const;
	int nrOfHelpLines() const;
	bool showHelp(bool inln=false);
	static void clear();
	static void helpScreenDirty(); // the help area got overdrawn, next showHelp() draws it fully
	void clearHelpLines(int16_t ln) const;
	// const MenuEntry* findMenu(const char *title) const;
	int16_t menuPrintLn(const char* str, int ln, int x=1) const;
	void menuClearLn(int ln) const;
	void menuPrintChar(char chr, int ln, int x) const;
    void printTitle() const;
	// void uprint( int x, int y, const char* str );
	void SavedDelay(bool showit=true);
	void scheduleReboot(uint8_t r = 0x80) { _restart |= r; }
	void unscheduleReboot(uint8_t r) { _restart &= ~r; }
	static void reBoot(int s=1);
    static uint16_t maxLines() { return dheight / LINE_HEIGHT; }

public:
	static int16_t dwidth;
	static int16_t dheight;

  private:
    static uint8_t _restart; // restart bit field. 0x80 = scheduled, 0x01 = because of BT change, 0x02 = because of WIFI change

protected:
	SetupMenu  *_parent = nullptr; // nullptr for first level menu
	const char *_title; // points into flash for literals, else to an own heap copy
	bitfield bits = {};
	static int16_t cur_indent;
	static int16_t cur_row;

  private:
    const char* helptext = nullptr;
    int layoutHelp(int16_t first_ln, bool draw) const; // wrap (and draw) the help text, returns nr of lines
    
  protected:
    static MenuEntry* current; // the currently selected menu entry, may be a menu or a leaf
};
