
#pragma once

#include "ipslib/IpsCanvas.h"
#include <cstdint>
#include <cstring>
#include <algorithm>

// later we want to get rid of UGC, so lets add all needed API definitions here

union ucg_color_t
{
    struct {
        uint8_t r;
        uint8_t g;
        uint8_t b;
    };
    uint8_t color[3];             /* 0: Red, 1: Green, 2: Blue */
    constexpr ucg_color_t() : color{0, 0, 0} {}
    constexpr ucg_color_t(uint8_t r_, uint8_t g_, uint8_t b_) : color{r_, g_, b_} {}
    void fadeTo(const ucg_color_t& target, float fade) {
        r = ifade(target.r, fade);
        g = ifade(target.g, fade);
        b = ifade(target.b, fade);
    } 
    static constexpr uint8_t ifade(int target, float fade){
        return uint8_t(255 - std::clamp(int((256 - target) * fade), 0, 255)); // be able to fade to 255 as well
        
    };
};

constexpr Color to_color(const ucg_color_t& ucg) { return Color(ucg.r, ucg.g, ucg.b); }

#define UCG_DRAW_UPPER_RIGHT UPPER_RIGHT
#define UCG_DRAW_UPPER_LEFT  UPPER_LEFT
#define UCG_DRAW_LOWER_LEFT  LOWER_LEFT
#define UCG_DRAW_LOWER_RIGHT LOWER_RIGHT
#define UCG_DRAW_ALL         ALL_QUADRANTS


typedef enum _fonts_enum {
	// UCG_FONT_9x15B_MF,
	// UCG_FONT_NCENR14_HR,
	UCG_FONT_FUB11_TR,
	UCG_FONT_FUB11_HR,
	UCG_FONT_FUB14_HR,
	// UCG_FONT_FUB14_HF,
	// UCG_FONT_FUB17_HF,
	UCG_FONT_FUB20_HN,
	UCG_FONT_FUB20_HR,
	// UCG_FONT_FUB20_HF,
	// UCG_FONT_FUB25_HR,
	UCG_FONT_FUB25_HF,
	// UCG_FONT_FUR25_HF,
	UCG_FONT_FUB35_HN,
	// UCG_FONT_FUB35_HR,
	// UCG_FONT_FUR14_HF,
	// UCG_FONT_FUR20_HF,
	// UCG_FONT_PROFONT22_MR,
	UCG_FONT_FUB25_HN,
	UCG_FONT_FUB11_HN,
	UCG_FONT_FUB14_HN
	// EGLIB_FONT_FREE_SANSBOLD_66,
} e_fonts_enum;

// to be activated as soon as ucg.h is replaced by AdaptUGC.h

// extern const uint8_t ucg_font_9x15B_mf[];
// extern const uint8_t ucg_font_ncenR14_hr[];
extern const uint8_t ucg_font_fub11_tr[];
extern const uint8_t ucg_font_fub11_hr[];
extern const uint8_t ucg_font_fub14_hn[];
extern const uint8_t ucg_font_fub14_hr[];
// extern const uint8_t ucg_font_fub14_hf[];
// extern const uint8_t ucg_font_fur14_hf[];
// extern const uint8_t ucg_font_fub17_hf[];
extern const uint8_t ucg_font_fub20_hn[];
extern const uint8_t ucg_font_fub20_hr[];
// extern const uint8_t ucg_font_fub20_hf[];
// extern const uint8_t ucg_font_fur20_hf[];
// extern const uint8_t ucg_font_fub25_hr[];
extern const uint8_t ucg_font_fub25_hf[];
// extern const uint8_t ucg_font_fur25_hf[];
extern const uint8_t ucg_font_fub35_hn[];
// extern const uint8_t ucg_font_fub35_hr[];
extern const uint8_t ucg_font_profont22_mr[];
extern const uint8_t ucg_font_fub25_hn[];
// extern const uint8_t ucg_font_fub11_hn[];
// extern const uint8_t eglib_font_free_sansbold_66[];


// The API of the display code so far, on top of ipslib
class AdaptUGC
{
public:
	// init
	void begin();
	IpsCanvas &canvas() { return _canvas; }
	int16_t getDisplayWidth() const { return _canvas.width(); }
	int16_t getDisplayHeight() const { return _canvas.height(); }
	// color
	inline void setColor( uint8_t idx, uint8_t r, uint8_t g, uint8_t b ) { if ( idx == 0 ) _canvas.setColor(Color(r, g, b)); else _canvas.setBackground(Color(r, g, b)); }
	inline void setColor( uint8_t r, uint8_t g, uint8_t b ) { _canvas.setColor(Color(r, g, b)); }

	// graphics
	inline void drawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1)  { _canvas.drawLine(x0, y0, x1, y1); }
	inline void drawBox(int16_t x, int16_t y, int16_t w, int16_t h)  { _canvas.fillRect(x, y, w, h); }
	inline void drawFrame(int16_t x, int16_t y, int16_t w, int16_t h)  { _canvas.drawFrame(x, y, w + 1, h + 1); }
	inline void drawHLine(int16_t x, int16_t y, int16_t len)  { _canvas.fillRect(x, y, len, 1); }
	inline void drawVLine(int16_t x, int16_t y, int16_t len)  { _canvas.fillRect(x, y, 1, len); }
	inline void drawPixelColor(int16_t x, int16_t y, ucg_color_t color)  { _canvas.drawPixel(x, y, to_color(color)); }
	inline void drawRBox(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r) { _canvas.fillRoundRect(x, y, w, h + 1, r); }
	inline void drawRFrame(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r) { _canvas.drawRoundFrame(x, y, w + 1, h + 1, r); }
	inline void drawTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2) {
		const Point p[3] = {{x0, y0}, {x1, y1}, {x2, y2}};
		_canvas.fillPolygon(p, 3);
	}
	inline void drawTetragon(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, int16_t x3, int16_t y3) {
		const Point p[4] = {{x0, y0}, {x1, y1}, {x2, y2}, {x3, y3}};
		_canvas.fillPolygon(p, 4);
	}
	inline void fillPolygon(const Polygon &p) { _canvas.fillPolygon(p); }
	inline void drawDisc(int16_t x, int16_t y, int16_t radius, uint8_t = UCG_DRAW_ALL) { _canvas.fillDisc(x, y, radius); }
	inline void drawCircle(int16_t x, int16_t y, int16_t radius, uint8_t options=UCG_DRAW_ALL){ _canvas.drawCircle(x, y, radius, options); }
	// anti-aliased shapes at sub-pixel positions, drawn only while buffering
	inline void fillPolygonAA(const float *xs, const float *ys, int n, const float *inset = nullptr) { _canvas.fillPolygonAA(xs, ys, n, inset); }
	inline void fillTriangleAA(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, const float *inset) {
		const float xs[3] = {(float)x0, (float)x1, (float)x2};
		const float ys[3] = {(float)y0, (float)y1, (float)y2};
		_canvas.fillPolygonAA(xs, ys, 3, inset);
	}
	inline void fillDiscAA(float x, float y, float r) { _canvas.fillDiscAA(x, y, r); }
	inline void fillRoundRectAA(float x0, float y0, float x1, float y1, float r, float stroke = 0.f) { _canvas.fillRoundRectAA(x0, y0, x1, y1, r, stroke); }
	inline void fillRingAA(float x, float y, float r_in, float r_out, uint8_t option = UCG_DRAW_ALL) { _canvas.fillRingAA(x, y, r_in, r_out, option); }

	// Text Printing
	size_t printf(const char * format, ...)  __attribute__ ((format (printf, 2, 3)));
	inline void print(const char *str) { _x += _canvas.drawText(_x, _y, str); }
	inline void print(char c) { const char s[2] = {c, 0}; print(s); }
	inline void print(int i) { printf("%d", i); }
	inline void setPrintPos(int16_t x, int16_t y) { _x = x; _y = y; };
	inline int16_t getCharWidth( const char c ) { return _canvas.font().advance(uint8_t(c)); };
	inline int16_t getStrWidth( const char *s ) { return _canvas.font().width(s); };

	// Font related
	inline void setFont(const uint8_t *f, bool = false) { _canvas.setFont(fontOf(f)); }
	// the height of the text box a font draws, from the top of its ascent to the bottom of its descent
	static int16_t fontBoxHeight(const uint8_t *f) { return fontOf(f).height(); }
	inline void setFontPosBottom() { _canvas.setTextAlign(TextAlign::Bottom); }
	inline void setFontPosCenter() { _canvas.setTextAlign(TextAlign::Center); }
	inline int16_t getFontAscent() { return _canvas.font().ascent; }
	inline int16_t getFontDescent() { return _canvas.font().descent; }

	// scrolling, clipping
	inline void scrollLines(int16_t lines) { _canvas.panel().scrollTo(lines); }
	inline void scrollSetMargins( int16_t top, int16_t bottom ) { _canvas.panel().setScrollMargins(top, bottom); }
	inline void setClipRange( int16_t x, int16_t y, int16_t w, int16_t h ) { _canvas.setClip(BoundingBox(x, y, w, h)); }
	inline void undoClipRange() { _canvas.undoClip(); }

	// render into a tile, only the part of it within the current clip range reaches the display
	bool startBuffering( int16_t x, int16_t y, int16_t w, int16_t h ) { return _canvas.beginTile(BoundingBox(x, y, w, h)); }
	void finishBuffering() { _canvas.endTile(); }

private:
	static const Font &fontOf(const uint8_t *f);

	IpsCanvas _canvas;
	int16_t _x = 0, _y = 0;
};
