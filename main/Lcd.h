#pragma once

#include "ipslib/IpsCanvas.h"

// the display, all screens draw on it
extern IpsCanvas Lcd;

// start it with the pins of the board, and the clock and orientation from the setup
void beginLcd();
