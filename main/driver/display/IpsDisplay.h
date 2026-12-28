/*
 * IpsDisplay.h
 *
 *  Created on: Jan 25, 2018
 *      Author: iltis
 */

#pragma once

#include <string>

class Compositor;

// The display: its setup, the colours and the compositor the screens paint through.
// Routines that manipulate the display contents must always be called from the DrawDisplay context!
class IpsDisplay {
public:
	IpsDisplay();
	~IpsDisplay();
	static void setupDisplay();
	static void setGlobalColors();
	static void writeText( int line, const char *text );
	static void writeText( int line, std::string &text );
	static void clear();   // erase whole display
	static Compositor &getCompositor() { return *compositor; }

  private:
    static Compositor *compositor;
};

extern IpsDisplay *Display;
