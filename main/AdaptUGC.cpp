#include "AdaptUGC.h"

#include "setup/SetupNG.h"
#include "sensor.h"
#include "logdefnone.h"


#include <driver/gpio.h>
#include <driver/spi_common.h>

#include <cmath>
#include <cstdarg>
#include <cstdio>

constexpr float DISPLAY_SPI_CLOCK = 18e6f; // Hz, kept low against radio interference in the aviation band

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

const Font &AdaptUGC::fontOf(const uint8_t *f)
{
	switch( f[0] ){
	case UCG_FONT_FUB14_HN:
		return Font::Sans18;
	case UCG_FONT_FUB14_HR:
		return Font::Sans20;
	case UCG_FONT_FUB20_HN:
	case UCG_FONT_FUB20_HR:
		return Font::Sans28;
	case UCG_FONT_FUB25_HF:
	case UCG_FONT_FUB25_HN:
		return Font::Sans32;
	case UCG_FONT_FUB35_HN:
		return Font::Sans48;
	default:
		return Font::Sans17;
	}
}

void AdaptUGC::begin()
{
	Ili9341::Config c = {};
	c.spi_host = SPI3_HOST;
	c.clock_hz = std::lround(DISPLAY_SPI_CLOCK * (100.f + display_clock_adj.get()) / 100.f);
	c.sclk = SPI_SCLK;
	c.mosi = SPI_MOSI;
	c.cs = CS_Display;
	c.dc = SPI_DC;
	c.reset = RESET_Display;
	c.bus_mutex = spiMutex;
	switch( display_orientation.get() ){
	case DISPLAY_TOPDOWN:
		c.orientation = Ili9341::Orientation::TopDown;
		break;
	case DISPLAY_NINETY:
		c.orientation = Ili9341::Orientation::Ninety;
		break;
	default:
		c.orientation = Ili9341::Orientation::Normal;
	}
	_canvas.begin(c);
}

size_t AdaptUGC::printf(const char *format, ...)
{
	char buf[128];
	va_list arg;
	va_start(arg, format);
	const int len = vsnprintf(buf, sizeof(buf), format, arg);
	va_end(arg);
	print(buf);
	return len;
}
