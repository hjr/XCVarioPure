#include "AdaptUGC.h"

#include "setup/SetupNG.h"
#include "sensor.h"
#include "logdefnone.h"


#include <eglib/display/ili9341.h>
#include <eglib/hal/four_wire_spi/esp32/esp32_ili9341.h>
#include <driver/spi_master.h>

#define FREQ_UGC_SPI 12000000  // *3 for SPI display clock, /2 for BMP pressure sensor clock

static eglib_t myeglib;

// const uint8_t ucg_font_9x15B_mf[] = { UCG_FONT_9x15B_MF };
// const uint8_t ucg_font_ncenR14_hr[] = { UCG_FONT_NCENR14_HR };
const uint8_t ucg_font_fub11_tr[] = { UCG_FONT_FUB11_TR };
const uint8_t ucg_font_fub11_hr[] = { UCG_FONT_FUB11_HR };
const uint8_t ucg_font_fub14_hn[] = { UCG_FONT_FUB14_HN };
const uint8_t ucg_font_fub14_hr[] = { UCG_FONT_FUB14_HR };
// const uint8_t ucg_font_fub14_hf[] = { UCG_FONT_FUB14_HF };
// const uint8_t ucg_font_fur14_hf[] = { UCG_FONT_FUR14_HF };
// const uint8_t ucg_font_fub17_hf[] = { UCG_FONT_FUB17_HF };
const uint8_t ucg_font_fub20_hn[] = { UCG_FONT_FUB20_HN };
const uint8_t ucg_font_fub20_hr[] = { UCG_FONT_FUB20_HR };
// const uint8_t ucg_font_fub20_hf[] = { UCG_FONT_FUB20_HF };
// const uint8_t ucg_font_fur20_hf[] = { UCG_FONT_FUR20_HF };
// const uint8_t ucg_font_fub25_hr[] = { UCG_FONT_FUB25_HR };
const uint8_t ucg_font_fub25_hf[] = { UCG_FONT_FUB25_HF };
// const uint8_t ucg_font_fur25_hf[] = { UCG_FONT_FUR25_HF };
const uint8_t ucg_font_fub35_hn[] = { UCG_FONT_FUB35_HN };
// const uint8_t ucg_font_fub35_hr[] = { UCG_FONT_FUB35_HR };
// const uint8_t ucg_font_profont22_mr[] = {  UCG_FONT_PROFONT22_MR };
const uint8_t ucg_font_fub25_hn[] = { UCG_FONT_FUB25_HN };
// const uint8_t ucg_font_fub11_hn[] = { UCG_FONT_FUB11_HN };
// const uint8_t eglib_font_free_sansbold_66[] = { EGLIB_FONT_FREE_SANSBOLD_66 };

static ili9341_config_t ili9341_config = {
		.width = 240,
		.height = 320,
		.color = ILI9341_COLOR_16_BIT,
		.page_address = ILI9341_PAGE_ADDRESS_TOP_TO_BOTTOM,
		.colum_address = ILI9341_COLUMN_ADDRESS_LEFT_TO_RIGHT,
		.page_column_order = ILI9341_PAGE_COLUMN_ORDER_NORMAL,
		.vertical_refresh = ILI9341_VERTICAL_REFRESH_TOP_TO_BOTTOM,
		.horizontal_refresh = ILI9341_HORIZONTAL_REFRESH_LEFT_TO_RIGHT,
};

static esp32_hal_config_t esp32_ili9341_config = {
		.spi_num = SPI3_HOST,
		.freq =	FREQ_UGC_SPI,  // max 40 MHz
		.dataMode = 0,
		.bitOrder = 0,
		.gpio_scl = SPI_SCLK,
		.gpio_sda = SPI_MOSI, // I/O Pin 27
		.gpio_sdo = SPI_MISO, // I/O Pin 32
		.gpio_cs  = CS_Display,
		.gpio_dc  = SPI_DC,
		.gpio_rs  = RESET_Display,
};

const struct font_t *AdaptUGC::fontOf(const uint8_t *f)
{
	switch( f[0] ){
	case UCG_FONT_FUB11_TR:
	case UCG_FONT_FUB11_HR:
		return &font_Liberation_SansBold_17px_AA2;
	case UCG_FONT_FUB14_HN:
		return &font_FreeFont_FreeSansBold_18px_AA2;
	case UCG_FONT_FUB14_HR:
		return &font_FreeFont_FreeSansBold_20px_AA2;
	case UCG_FONT_FUB20_HN:
	case UCG_FONT_FUB20_HR:
		return &font_FreeFont_FreeSansBold_28px_AA2;
	case UCG_FONT_FUB25_HF:
	case UCG_FONT_FUB25_HN:
		return &font_FreeFont_FreeSansBold_32px_AA2;
	case UCG_FONT_FUB35_HN:
		return &font_FreeFont_FreeSansBold_48px_AA2;
	default:
		ESP_LOGI(FNAME, "Font not found %d!\n", f[0]);
		return nullptr;
	}
}

void AdaptUGC::setFont(const uint8_t *f, bool filled ){    // adapter
	eglib_setFilledMode( eglib, filled );
	if ( const struct font_t *font = fontOf(f) ) {
		eglib_SetFont(eglib, font);
	}
}

int16_t AdaptUGC::fontBoxHeight(const uint8_t *f)
{
	const struct font_t *font = fontOf(f);
	return font ? font->ascent - font->descent : 0;
}

void AdaptUGC::fillTriangleAA(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, const float *inset)
{
	const float xs[3] = {(float)x0, (float)x1, (float)x2};
	const float ys[3] = {(float)y0, (float)y1, (float)y2};
	eglib_FillConvexPolygonAA(eglib, xs, ys, 3, inset);
}

// the integer shapes include their edge pixels, so their anti-aliased edges lie half a pixel further out

void AdaptUGC::drawTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2)
{
	static constexpr float pixel_edges[3] = {-.5f, -.5f, -.5f};
	if (eglib->do_buffer) {
		fillTriangleAA(x0, y0, x1, y1, x2, y2, pixel_edges);
	}
	else {
		eglib_DrawFilledTriangle(eglib, x0, y0, x1, y1, x2, y2);
	}
}

void AdaptUGC::drawDisc(int16_t x, int16_t y, int16_t radius, uint8_t options)
{
	if (eglib->do_buffer && options == EGLIB_DRAW_ALL) {
		eglib_FillDiscAA(eglib, x, y, radius + .5f);
	}
	else {
		eglib_DrawDisc(eglib, x, y, radius, options);
	}
}

// eglib_DrawRoundBox() spans h + 1 rows but w columns
void AdaptUGC::drawRBox(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r)
{
	if (eglib->do_buffer) {
		eglib_FillRoundRectAA(eglib, x - .5f, y - .5f, x + w - .5f, y + h + .5f, r + .5f, 0.f);
	}
	else {
		eglib_DrawRoundBox(eglib, x, y, w, h, r);
	}
}

void AdaptUGC::drawRFrame(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r)
{
	if (eglib->do_buffer) {
		eglib_FillRoundRectAA(eglib, x - .5f, y - .5f, x + w + .5f, y + h + .5f, r + .5f, 1.f);
	}
	else {
		eglib_DrawRoundFrame(eglib, x, y, w, h, r);
	}
}

void  AdaptUGC::begin() {
	eglib = &myeglib;
	if( display_orientation.get() == DISPLAY_TOPDOWN ){  // default is DISPLAY_NORMAL
		ili9341_config.page_address =  ILI9341_PAGE_ADDRESS_BOTTOM_TO_TOP;
		ili9341_config.colum_address = ILI9341_COLUMN_ADDRESS_RIGHT_TO_LEFT;
	}
	else if( display_orientation.get() == DISPLAY_NINETY ){
		ili9341_config.page_address =  ILI9341_PAGE_ADDRESS_TOP_TO_BOTTOM;
		ili9341_config.colum_address = ILI9341_COLUMN_ADDRESS_RIGHT_TO_LEFT;
		ili9341_config.page_column_order = ILI9341_PAGE_COLUMN_ORDER_REVERSE;
		ili9341_config.width = 320;
		ili9341_config.height = 240;
	}
	esp32_ili9341_config.freq = rint( FREQ_UGC_SPI * 3 * ((100.0 + display_clock_adj.get())/100.0));
	ESP_LOGI(FNAME, "eglib_Send() &eglib:%x  hal-driv:%x config:%x  clk:%.3f MHz\n", (unsigned int)eglib, (unsigned int)&esp32_ili9341, (unsigned int)&esp32_ili9341_config, (double)(esp32_ili9341_config.freq/1000000.0) );
	eglib_Init( &myeglib, &esp32_ili9341, &esp32_ili9341_config, &ili9341, &ili9341_config );
	setClipRange( 0, 0, ili9341_config.width, ili9341_config.height );
	gpio_set_drive_capability( (gpio_num_t)SPI_SCLK, GPIO_DRIVE_CAP_0);
        gpio_set_drive_capability( (gpio_num_t)SPI_MOSI, GPIO_DRIVE_CAP_0);
}
int16_t AdaptUGC::getDisplayWidth() const
{
	return ili9341_config.width;
}
int16_t AdaptUGC::getDisplayHeight() const
{
	return ili9341_config.height;
}

void AdaptUGC::advanceCursor( size_t delta ){
	switch(eglib_print_dir) {
	case UCG_PRINT_DIR_LR:
		eglib_print_xpos += delta;
		break;
	case UCG_PRINT_DIR_RL:
		eglib_print_xpos -= delta;
		break;
	case UCG_PRINT_DIR_TD:
		delta = eglib->drawing.font->ascent - eglib->drawing.font->descent;
		eglib_print_ypos += delta;
		break;
	default: case UCG_PRINT_DIR_BU:
		delta = eglib->drawing.font->ascent - eglib->drawing.font->descent;
		eglib_print_ypos -= delta;
	}
	// ESP_LOGI(FNAME, "advanceCursor() delta: %d newc:%d", delta,  eglib_print_xpos );
}

size_t AdaptUGC::write(const uint8_t *buffer, size_t size){
	size_t delta = eglib_DrawText(eglib, eglib_print_xpos, eglib_print_ypos, (const char *)buffer );
	advanceCursor( delta );
	return size;
}

size_t AdaptUGC::write(uint8_t c) {
	size_t delta = eglib_DrawWChar(eglib, eglib_print_xpos, eglib_print_ypos, wchar_t (c));
	advanceCursor( delta );
	return 1;
};


size_t AdaptUGC::printf(const char *format, ...)
{
    char loc_buf[64];
    char * temp = loc_buf;
    va_list arg;
    va_list copy;
    va_start(arg, format);
    va_copy(copy, arg);
    int len = vsnprintf(temp, sizeof(loc_buf), format, copy);
    va_end(copy);
    if(len < 0) {
        va_end(arg);
        return 0;
    };
    if(len >= sizeof(loc_buf)){
        temp = (char*) malloc(len+1);
        if(temp == NULL) {
            va_end(arg);
            return 0;
        }
        len = vsnprintf(temp, len+1, format, arg);
    }
    va_end(arg);
    len = write((uint8_t*)temp, len);
    if(temp != loc_buf){
        free(temp);
    }
    return len;
}

size_t AdaptUGC::print(long n, int base)
{
    if(base == 0) {
        return write(n);
    } else if(base == 10) {
        if(n < 0) {
            int t = print('-');
            n = -n;
            return printNumber(n, 10) + t;
        }
        return printNumber(n, 10);
    } else {
        return printNumber(n, base);
    }
}

size_t AdaptUGC::printNumber(unsigned long n, uint8_t base)
{
    char buf[8 * sizeof(long) + 1]; // Assumes 8-bit chars plus zero byte.
    char *str = &buf[sizeof(buf) - 1];

    *str = '\0';

    // prevent crash if called with base == 1
    if(base < 2) {
        base = 10;
    }

    do {
        unsigned long m = n;
        n /= base;
        char c = m - base * n;
        *--str = c < 10 ? c + '0' : c + 'A' - 10;
    } while(n);

    return print(str);
}

// render into the shared partial frame buffer of eglib, it covers the area x,y,w,h
// only the part of it within the current clip range reaches the display
bool AdaptUGC::startBuffering( int16_t x, int16_t y, int16_t w, int16_t h )
{
    if (eglib->do_buffer) {
        ESP_LOGE(FNAME, "startBuffering() already buffering");
        return false;
    }
    if (w <= 0 || h <= 0 || w * h * EGLIB_PIXEL_BYTES > EGLIB_FRAMEBUFFER_SIZE) {
        ESP_LOGE(FNAME, "startBuffering() area w:%d h:%d does not fit", w, h);
        return false;
    }
    eglib_setClipRange(eglib, x, y, w, h);
    eglib->do_buffer = true;
    eglib->drawing.buffer_x = x;
    eglib->drawing.buffer_y = y;
    eglib->drawing.frame_width = w;

    eglib_FillPixels(eglib->frame_buffer, eglib->drawing.color_index[1], w * h);
    return true;
}

void AdaptUGC::finishBuffering()
{
    if ( !eglib->do_buffer ) {
        return;
    }
    const drawing_t &d = eglib->drawing;
    const int16_t width = d.clip_xmax - d.clip_xmin;
    const int16_t height = d.clip_ymax - d.clip_ymin;
    if (width > 0 && height > 0) {
        if (width != d.frame_width || d.clip_xmin != d.buffer_x || d.clip_ymin != d.buffer_y) {
            for (int16_t row = 0; row < height; row++) {
                const uint8_t *src = eglib->frame_buffer
                    + ((d.clip_ymin - d.buffer_y + row) * d.frame_width + (d.clip_xmin - d.buffer_x)) * EGLIB_PIXEL_BYTES;
                memmove(eglib->frame_buffer + row * width * EGLIB_PIXEL_BYTES, src, width * EGLIB_PIXEL_BYTES);
            }
        }
        eglib->display.driver->send_buffer(eglib, eglib->frame_buffer, d.clip_xmin, d.clip_ymin, width, height);
    }
    eglib->do_buffer = false;
    eglib_undoClipRange(eglib);
}
