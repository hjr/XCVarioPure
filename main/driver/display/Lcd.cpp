#include "Lcd.h"

#include "setup/SetupNG.h"
#include "sensor.h"
#include "logdefnone.h"

#include <driver/gpio.h>
#include <driver/spi_common.h>

#include <cmath>

constexpr float DISPLAY_SPI_CLOCK = 18e6f; // Hz, kept low against radio interference in the aviation band

IpsCanvas Lcd;

void beginLcd()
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
    switch (display_orientation.get()) {
    case DISPLAY_TOPDOWN:
        c.orientation = Ili9341::Orientation::TopDown;
        break;
    case DISPLAY_NINETY:
        c.orientation = Ili9341::Orientation::Ninety;
        break;
    default:
        c.orientation = Ili9341::Orientation::Normal;
    }
    Lcd.begin(c);
}
