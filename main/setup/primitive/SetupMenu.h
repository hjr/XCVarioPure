/*
 * SetupMenu.h
 *
 *  Created on: Feb 4, 2018
 *      Author: iltis
 */

#pragma once

#include "MenuEntry.h"

#include <vector>

class SetupMenuValFloat;
class SetupMenuSelect;
extern char small_buf[64];
extern int set_parent_parent_dirty(SetupMenuSelect* p);
extern int set_parent_dirty(SetupMenuSelect* p);
extern int set_parent_dirty(SetupMenuValFloat* p);


class SetupMenu : public MenuEntry
{
public:
	using SetupMenuCreator_t = void (*)(SetupMenu*);

	SetupMenu() = delete;
	explicit SetupMenu(const char* title, SetupMenuCreator_t, int cont_id=0);
	virtual ~SetupMenu();
	void enter() override;
	void display( int mode=0 ) override;
	bool isLeaf() const override { return false; }
	const char *value() const override { return buzzword; };
	int16_t freeBottomLines() const;
    int16_t firstHelpLine() const override;
	static int16_t menuRows(); // max nr of entry lines shown at once (scroll window)
	int16_t visibleRows() const;
	void drawScrollMarks() const; // scroll arrows and position counter, when entries are hidden

	// accessors
	int getHighlight() const { return highlight; }
	int getHighlightRow() const { return (highlight < 0) ? -1 : highlight - _top; } // display row of the highlight
	int incHighlight() { return ++highlight; }
	void highlightTop() { highlight = -1; }
	void highlightFirst() { highlight = 0; }
	void highlightLast() { highlight = _childs.size()-1; }
	// void setHighlight(MenuEntry*);
	void setHighlight(int chnr);
	int getNrChilds() const { return _childs.size(); }
	void setDynContent() { dyn_content = true; }
	void setDirty() { dirty = true; }
	int getContId() const { return content_id; }
	void setBuzzword(const char *bz=nullptr) { buzzword = bz; }

	// the submenu structure
	MenuEntry* addEntry(MenuEntry* item);
	void       delEntry(MenuEntry* item);
	// const MenuEntry* findMenu(const char *title) const;
	// int findMenuIdx(int contId) const;
	MenuEntry* getEntry(int n) const;

	void rot( int count ) override;
	void press() override;
	void longPress() override;

	static int switch_alt_source(SetupMenuSelect* p);

	// deferred help: shown once the rotary rests
	static bool helpPending();
	static int64_t helpPendingSince();
	static bool helpIdle(); // call when idle, returns true when a pending help got drawn

#ifdef DEBUG_AND_TEST
	// heap statistics of one setup session
	static void heapStatStart();
	static void heapStatSample();
	static void heapStatReport();
#endif

	static SetupMenu* createTopSetup();
	static SetupMenu* createFactorySetup();
	static SetupMenuValFloat *createQNHMenu(bool inln = false);
	static SetupMenuValFloat *createBallastMenu();
	static SetupMenuValFloat *createVoltmeterAdjustMenu();


protected:
	SetupMenuCreator_t populateMenu;
	std::vector<MenuEntry*> _childs;
	int highlight = -1;
	bool dyn_content = false; // reentrant create routine required, call it when dirty
	bool dirty = false; // need to refresh content/child list
	int content_id; // for dynamic content creation, eg device id for device menu
	const char *buzzword = nullptr;
private:
    void updateHelp();
    void freeChilds();
    void freeSiblings();
    bool adjustWindow();
    void drawEntry(int i) const;
    void drawEntries();
    int _top = 0; // first visible child in the scroll window
    bool _help_dirty = false;
};

