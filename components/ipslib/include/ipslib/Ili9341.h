/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "Color.h"

#include <cstdint>

struct spi_device_t;
struct QueueDefinition; // SemaphoreHandle_t points to it

// The ILI9341 display controller, on an SPI bus it shares with other devices.
class Ili9341
{
public:
    enum class Orientation { Normal, TopDown, Ninety };
    struct Config {
        int spi_host;
        int clock_hz;
        int sclk, mosi, cs, dc, reset; // GPIO numbers
        QueueDefinition *bus_mutex;
        Orientation orientation;
    };

    void begin(const Config &config);
    int16_t width() const { return _width; }
    int16_t height() const { return _height; }

    // w * h pixels in wire order, row by row, from memory the DMA can read; the area has to be on the screen
    void write(int16_t x, int16_t y, int16_t w, int16_t h, const uint16_t *pixels);

    // rows at the top and the bottom that do not scroll
    void setScrollMargins(int16_t top, int16_t bottom);
    void scrollTo(int16_t row);

private:
    void select();
    void release();
    void command(uint8_t cmd);
    void command(uint8_t cmd, const uint8_t *data, int n);
    void transmit(const void *data, int bytes);

    spi_device_t *_spi = nullptr;
    QueueDefinition *_mutex = nullptr;
    int _cs = -1;
    int _dc = -1;
    int16_t _width = 240;
    int16_t _height = 320;
};
