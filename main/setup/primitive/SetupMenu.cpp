/*
 * SetupMenu.cpp
 *
 *  Created on: Feb 4, 2018
 *      Author: iltis
 */

#include "SetupMenu.h"

#include "Colors.h"
#include "AdaptUGC.h"

#include "setup/SetupNG.h"
#include "SetupMenuSelect.h"
#include "SetupMenuValFloat.h"
#include "logdefnone.h"

#ifdef DEBUG_AND_TEST
#include "screen/ScreenRoot.h"

#include <esp_heap_caps.h>
#include <cstdio>
#endif

#include <esp_timer.h>

#include <algorithm>
#include <cstdint>

extern AdaptUGC *MYUCG;

// some menu helper functions
char small_buf[64];
int set_parent_parent_dirty(SetupMenuSelect* p) {
    p->getParent()->getParent()->setDirty();
    return 0;
}
int set_parent_dirty(SetupMenuSelect* p) {
    p->getParent()->setDirty();
    return 0;
}
int set_parent_dirty(SetupMenuValFloat* p) {
    p->getParent()->setDirty();
    return 0;
}


SetupMenu::SetupMenu(const char *title, SetupMenuCreator_t menu_create, int cont_id) :
	MenuEntry(title),
	populateMenu(menu_create),
	content_id(cont_id)
{
	// ESP_LOGI(FNAME,"SetupMenu::SetupMenu( %s ) ", title );
	setRotDynamic(1.f);
}

// Deferred help: the menu whose help update waits for the rotary to rest
static SetupMenu *s_help_menu = nullptr;
static int64_t s_help_time = 0; // time of the last rotation, usec
constexpr int64_t HELP_DELAY_US = 120000;

SetupMenu::~SetupMenu() {
	ESP_LOGI(FNAME,"del SetupMenu( %s ) ", _title );
	if ( s_help_menu == this ) {
		s_help_menu = nullptr;
	}
	for (auto *c : _childs) {
		delete c;
	}
	_childs.clear();
}

void SetupMenu::enter()
{
    if (isLocked()) { return; }

	ESP_LOGI(FNAME,"enter inSet %d, mptr: %p", MenuRoot->inSetup(), populateMenu );
	freeSiblings(); // keep only the active menu path populated
	if ((_childs.empty() || dyn_content) && populateMenu) {
		(populateMenu)(this); // callback needs to be designed for this !!!
		ESP_LOGI(FNAME,"created childs %d", _childs.size());
	}
#ifdef DEBUG_AND_TEST
	heapStatSample();
#endif
	MenuEntry::enter();
}

// Delete all entries, they get recreated by populateMenu on the next enter
void SetupMenu::freeChilds()
{
	for (auto *c : _childs) {
		delete c;
	}
	_childs.clear();
	_childs.shrink_to_fit();
}

// Free the subtrees of the sibling menus, a menu is entered from its parent,
// so none of them is active (on the call stack) at this point.
void SetupMenu::freeSiblings()
{
	if ( !_parent || isFirstLevel() ) {
		return; // root level holds the queued setups, not siblings
	}
	const auto &sib = _parent->_childs;
	if ( std::find(sib.begin(), sib.end(), this) == sib.end() ) {
		return; // pushed on top of a menu, not part of its child list
	}
	for (auto *c : sib) {
		if ( c == this || c->isLeaf() ) {
			continue;
		}
		SetupMenu *m = static_cast<SetupMenu*>(c);
		if ( m->populateMenu && !m->_childs.empty() ) {
			ESP_LOGI(FNAME,"free subtree %s", m->getTitle());
			m->freeChilds();
		}
	}
}

#ifdef DEBUG_AND_TEST
// Heap statistics: free heap at setup start, and its lowest value while the menus are built
static size_t heap_start = 0;
static size_t heap_low = 0;

void SetupMenu::heapStatStart()
{
	heap_start = heap_caps_get_free_size(MALLOC_CAP_8BIT);
	heap_low = heap_start;
}

void SetupMenu::heapStatSample()
{
	size_t f = heap_caps_get_free_size(MALLOC_CAP_8BIT);
	if ( f < heap_low ) {
		heap_low = f;
	}
}

void SetupMenu::heapStatReport()
{
	if ( heap_start == 0 ) {
		return;
	}
	heapStatSample();
	std::printf("Setup heap: start %u, lowest %u, peak use %d bytes\n",
		(unsigned)heap_start, (unsigned)heap_low, (int)(heap_start - heap_low));
	heap_start = 0;
}
#endif

void SetupMenu::display(int mode)
{
	if (dirty && dyn_content && populateMenu) {
		// Cope with changes in menu item presence
		ESP_LOGI(FNAME,"SetupMenu display() dirty %d", dirty );
		(populateMenu)(this);
		ESP_LOGI(FNAME,"create_childs %d", _childs.size());
	}
	ESP_LOGI(FNAME,"SetupMenu display(%s-%d)", _title, highlight );
	if ( highlight >= (int)(_childs.size()) ) {
		highlight = _childs.size()-1;
	}
	ESP_LOGI(FNAME,"SetupMenu display %d", highlight );
	clear();
	ESP_LOGI(FNAME,"Title: %s child size:%d", _title, _childs.size());
	MYUCG->setFont(ucg_font_fub14_hr, true);
	MYUCG->setFontPosBottom();
	printTitle();
	if ( dirty ) {
		// cope with potential external change to the e.g. nvs representation of values
		for (auto *child : _childs) { child->refresh(); }
	}
	adjustWindow();
	drawEntries();
	doHighlight(getHighlightRow());
	showHelp(true);
	dirty = false;
}

// Draw child i on its row within the scroll window
void SetupMenu::drawEntry(int i) const
{
	const MenuEntry *child = _childs[i];
	const int ln = i - _top + 1;

	// Section header
	if ( child->isHeader() ) {
		MYUCG->setColor(COLOR_WHITE);
		menuPrintLn(child->getTitle(), ln, 10);
		return;
	}

	// Menu entry
	MYUCG->setColor(COLOR_MENU_TEXT);
	const char *cv = child->value();
	if ( ! child->isLeaf()  || cv ) {
		MYUCG->setColor(COLOR_MENU_BRANCH);
	}
	menuPrintLn(child->getTitle(), ln);

	// Optional value or detail
	if (cv && *cv != '\0')
	{
		// Detail seperator
		const char *sep = "> ";
		int entry_len = MYUCG->getStrWidth(child->getTitle());
		if ( child->isLeaf() ) {
			sep = ": ";
		}
		menuPrintLn(sep, ln, 1+entry_len);

		if (child->isLeaf() ) {
			MYUCG->setColor(COLOR_MENU_TEXT);
		} else {
			MYUCG->setColor(COLOR_MENU_VALUE);
		}
		menuPrintLn(cv, ln, 1 + entry_len + MYUCG->getStrWidth(sep));
		ESP_LOGI(FNAME,"Child V: %s", cv );
	}
}

// (Re-)draw all entry rows of the scroll window, the title row and help area stay untouched
void SetupMenu::drawEntries()
{
	const int rows = visibleRows();
	MYUCG->setColor(COLOR_BLACK);
	MYUCG->drawBox(0, LINE_HEIGHT + 1, dwidth, rows * LINE_HEIGHT);
	MYUCG->setFont(ucg_font_fub14_hr, true);
	MYUCG->setFontPosBottom();
	for (int i = _top; i < _top + rows; i++) {
		drawEntry(i);
	}
	drawScrollMarks();
	MYUCG->setColor(COLOR_WHITE);
}

// Scroll indication, only when entries are hidden:
// - "more above" arrow at the right end of the title row, the top edge of the window
// - "more below" arrow at the right end of the help separator, the bottom edge of the window
// - position counter "n/N" of the selectable entries left of the upper arrow
void SetupMenu::drawScrollMarks() const
{
	const int n = _childs.size();
	if ( n <= menuRows() ) {
		return;
	}
	constexpr int16_t AW = 9;  // half width of an arrow
	constexpr int16_t AH = 10; // height of an arrow
	const int16_t x = dwidth - AW - 3; // arrow center

	// title row: counter and upper arrow
	int pos = 0, total = 0;
	for (int i = 0; i < n; i++) {
		if ( ! _childs[i]->isHeader() ) {
			total++;
			if ( i <= highlight ) { pos = total; }
		}
	}
	char cnt[24];
	if ( highlight >= 0 ) {
		snprintf(cnt, sizeof(cnt), "%d/%d", pos, total);
	} else {
		snprintf(cnt, sizeof(cnt), "-/%d", total);
	}
	MYUCG->setFont(ucg_font_fub11_tr, true);
	MYUCG->setFontPosBottom();
	const int16_t cw = MYUCG->getStrWidth("88/88"); // reserve a fixed width, avoids left overs
	const int16_t cx = x - AW - 6 - cw;
	MYUCG->setFont(ucg_font_fub14_hr, true);
	const int16_t title_end = 30 + MYUCG->getStrWidth(_title);
	MYUCG->setColor(COLOR_BLACK);
	const int16_t clr_x = std::max<int16_t>(cx, title_end + 2); // never wipe the title
	MYUCG->drawBox(clr_x, 1, dwidth - clr_x, LINE_HEIGHT);
	if ( title_end + 4 < cx ) {
		// only when it does not collide with a long title
		MYUCG->setFont(ucg_font_fub11_tr, true);
		MYUCG->setColor(COLOR_HEADER_LIGHT);
		MYUCG->setPrintPos(cx + cw - MYUCG->getStrWidth(cnt), LINE_HEIGHT - 4);
		MYUCG->print(cnt);
	}
	MYUCG->setColor(COLOR_ORANGE); // needle colour, stands out in every skin
	if ( _top > 0 ) {
		const int16_t y = (LINE_HEIGHT - AH) / 2;
		MYUCG->drawTriangle(x, y, x - AW, y + AH, x + AW, y + AH);
	}

	// bottom edge: lower arrow hangs below the help separator line, the separator spares the right end
	const int16_t ys = firstHelpLine() * LINE_HEIGHT + 2;
	MYUCG->setColor(COLOR_BLACK);
	MYUCG->drawBox(x - AW, ys + 1, 2 * AW + 1, AH);
	if ( _top + menuRows() < n ) {
		MYUCG->setColor(COLOR_ORANGE);
		MYUCG->drawTriangle(x - AW, ys + 1, x + AW, ys + 1, x, ys + AH);
	}
	MYUCG->setFont(ucg_font_fub14_hr, true);
	MYUCG->setColor(COLOR_WHITE);
}

// Move the scroll window so the highlighted entry is visible,
// returns true when the window moved
bool SetupMenu::adjustWindow()
{
	const int n = _childs.size();
	const int rows = menuRows();
	const int old_top = _top;
	if ( n <= rows || highlight < 0 ) {
		_top = 0;
	}
	else {
		if ( highlight < _top ) {
			_top = highlight;
			// keep the section header of the entry in view
			if ( _top > 0 && rows > 1 && _childs[_top-1]->isHeader() ) {
				_top--;
			}
		}
		else if ( highlight >= _top + rows ) {
			_top = highlight - rows + 1;
		}
		_top = std::clamp(_top, 0, n - rows);
	}
	return _top != old_top;
}

// Landscape: limit the menu to the upper half and keep the lower half for help text
int16_t SetupMenu::menuRows()
{
	if ( dwidth > dheight ) {
		return 4;
	}
	return 6; // portrait: leaves 5 lines for help
}

int16_t SetupMenu::visibleRows() const
{
	return std::min<int16_t>(_childs.size(), menuRows());
}

int16_t SetupMenu::freeBottomLines() const
{
    return maxLines() - visibleRows() - 1;
}

int16_t SetupMenu::firstHelpLine() const
{
    return visibleRows() + 1;
}

// void SetupMenu::setHighlight(MenuEntry *value)
// {
// 	int found = -1;
// 	for (int i = 0; i < _childs.size(); ++i) {
// 		if (_childs[i] == value) {
// 			found = i;
// 			break;
// 		}
// 	}
// 	if ( found >= 0 ) {
// 		highlight = found;
// 	}
// }
void SetupMenu::setHighlight(int chnr)
{
	if ( chnr >= 0 && chnr < (int)_childs.size() ) {
		highlight = chnr;
	}
}

MenuEntry* SetupMenu::addEntry( MenuEntry * item )
{
	ESP_LOGI(FNAME,"add to childs");
	item->regParent(this);
	_childs.push_back( item );
	return item;
}

void SetupMenu::delEntry( MenuEntry * item ) {
	ESP_LOGI(FNAME,"SetupMenu delMenu() title %s", item->getTitle() );
	std::vector<MenuEntry *>::iterator position = std::find(_childs.begin(), _childs.end(), item );
	if (position != _childs.end()) {
		ESP_LOGI(FNAME,"found entry, now erase" );
		delete *position;
		_childs.erase(position);
	}
}

// not yet used
// const MenuEntry* SetupMenu::findMenu(const char *title) const
// {
// 	ESP_LOGI(FNAME,"MenuEntry findMenu() %s %p", title, this );
// 	if( _title == title ) {
// 		ESP_LOGI(FNAME,"Menu entry found for start %s", title );
// 		return this;
// 	}
// 	for (const MenuEntry* child : static_cast<const SetupMenu*>(this)->_childs) {
// 		const MenuEntry* m = child->findMenu(title);
// 		if( m != nullptr ) {
// 			ESP_LOGI(FNAME,"Menu entry found for %s", title);
// 			return m;
// 		}
// 	}
// 	ESP_LOGW(FNAME,"Menu entry not found for %s", title);
// 	return nullptr;
// }
//
// int SetupMenu::findMenuIdx(int contId) const
// {
// 	int idx = 0;
// 	for (const MenuEntry* child : _childs) {
// 		if( !child->isLeaf() && static_cast<const SetupMenu*>(child)->getContId() == contId ) {
// 			ESP_LOGI(FNAME,"Menu entry found for %s", title);
// 			return idx;
// 		}
// 		idx++;
// 	}

// 	return -1; // not found
// }


MenuEntry *SetupMenu::getEntry(int n) const
{
	if ( n < _childs.size() ) {
		return _childs[n];
	}
	return nullptr;
}

static int modulo(int a, int b) {
	return (a % b + b) % b;
}

void SetupMenu::rot(int count)
{
    // ESP_LOGI(FNAME,"select %d: %d/%d", count, highlight, _childs.size() );
    unHighlight(getHighlightRow());
    // positions -1 (the title, back) .. n-1, either wrapping around or stopping at the ends
    const int n = _childs.size();
    const bool roll = menu_rollover.get();
    auto step = [n, roll](int h, int d) {
        return roll ? modulo(h + 1 + d, n + 1) - 1 : std::clamp(h + d, -1, n - 1);
    };
    const int prev = highlight;
    highlight = step(highlight, count);
    // skip section headers in the turning direction
    const int dir = (count < 0) ? -1 : 1;
    for (int k = 0; highlight >= 0 && _childs[highlight]->isHeader() && k <= n; k++) {
        const int h = step(highlight, dir);
        if ( h == highlight ) {
            highlight = prev; // a header at the very end, stay where we were
            break;
        }
        highlight = h;
    }
    if ( adjustWindow() ) {
        drawEntries(); // scroll, includes the scroll marks
    }
    else {
        drawScrollMarks(); // update the position counter
    }
    doHighlight(getHighlightRow());

    // the help follows when the rotary rests, keeps turning fast
    s_help_menu = this;
    s_help_time = esp_timer_get_time();
    ESP_LOGI(FNAME, "new highlight %d dyn %.1f", highlight, getRotDynamic());
}

// show help like a mouse over for the highlighted entry
void SetupMenu::updateHelp()
{
    MenuEntry* child = (highlight >= 0) ? _childs[highlight] : nullptr;
    // any focused entry with a help text shows it, submenus and full screen leafs included
    if (child && child->hasHelp() ) {
        child->showHelp(true);
        _help_dirty = true;
    }
    else {
        if ( _help_dirty ) {
            if ( hasHelp() ) { showHelp(true); }
            else { clearHelpLines(firstHelpLine()); }
            _help_dirty = false;
        }
    }
}

bool SetupMenu::helpPending()
{
    return s_help_menu != nullptr;
}

int64_t SetupMenu::helpPendingSince()
{
    return s_help_time;
}

bool SetupMenu::helpIdle()
{
    if ( !s_help_menu || esp_timer_get_time() - s_help_time < HELP_DELAY_US ) {
        return false;
    }
    SetupMenu *m = s_help_menu;
    s_help_menu = nullptr;
    if ( MenuEntry::current != m ) {
        return false; // menu left or a leaf got entered meanwhile
    }
    m->updateHelp();
    return true;
}

void SetupMenu::press()
{
	ESP_LOGI(FNAME,"press() inSet %d highl: %d", MenuRoot->inSetup(), highlight );
	if (highlight == -1) {
        if (normal_setup.get()) { // normal menu, or factory jail
            exit();
        }
	} else {
		ESP_LOGI(FNAME,"SetupMenu to child");
		if ((highlight >= 0) && (highlight < _childs.size())) {
			_childs[highlight]->enter();
		}
	}
}

void SetupMenu::longPress()
{
	if (highlight == -1) {
        if (normal_setup.get()) { // lock factory menu
            exit(-1); // fast exit
        }
	} else {
		press();
	}
}

