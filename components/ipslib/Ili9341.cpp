/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "ipslib/Ili9341.h"

#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_err.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <cstring>

namespace {

constexpr const char *TAG = "ILI9341";

constexpr uint8_t SOFTWARE_RESET = 0x01;
constexpr uint8_t SLEEP_OUT = 0x11;
constexpr uint8_t NORMAL_MODE_ON = 0x13;
constexpr uint8_t INVERSION_OFF = 0x20;
constexpr uint8_t DISPLAY_ON = 0x29;
constexpr uint8_t COLUMN_ADDRESS = 0x2a;
constexpr uint8_t ROW_ADDRESS = 0x2b;
constexpr uint8_t MEMORY_WRITE = 0x2c;
constexpr uint8_t SCROLL_DEFINITION = 0x33;
constexpr uint8_t MEMORY_ACCESS = 0x36;
constexpr uint8_t SCROLL_START = 0x37;
constexpr uint8_t PIXEL_FORMAT = 0x3a;

constexpr uint8_t BOTTOM_TO_TOP = 0x80;
constexpr uint8_t RIGHT_TO_LEFT = 0x40;
constexpr uint8_t SWAP_ROW_COLUMN = 0x20;
constexpr uint8_t BGR = 0x08;
constexpr uint8_t RGB565 = 0x05;

struct Setting {
    uint8_t cmd;
    uint8_t n;
    uint8_t data[5];
};
constexpr Setting POWER_AND_TIMING[] = {
    {0xb6, 4, {0x0a, 0xa2, 0x27, 0x00}},       // display function: scan direction, 320 lines
    {0xc0, 1, {0x21}},                         // power control 1: reference voltage
    {0xc1, 1, {0x02}},                         // power control 2: step up factor
    {0xc7, 1, {0xc0}},                         // VCOM control 2
    {0xc5, 2, {0x31, 0x3c}},                   // VCOM control 1
    {0xcb, 5, {0x39, 0x2c, 0x00, 0x34, 0x02}}, // power control A
    {0xcf, 3, {0x00, 0x81, 0x30}},             // power control B
    {0xe8, 3, {0x84, 0x11, 0x7a}},             // driver timing control A
    {0xea, 2, {0x66, 0x00}},                   // driver timing control B
};

void delayMs(int ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms) + 1);
}

}

void Ili9341::begin(const Config &c)
{
    _mutex = c.bus_mutex;
    _cs = c.cs;
    _dc = c.dc;

    uint8_t access = BGR;
    if (c.orientation == Orientation::TopDown) {
        access |= BOTTOM_TO_TOP | RIGHT_TO_LEFT;
    }
    else if (c.orientation == Orientation::Ninety) {
        access |= RIGHT_TO_LEFT | SWAP_ROW_COLUMN;
        _width = 320;
        _height = 240;
    }

    for (int pin : {c.cs, c.dc, c.reset}) {
        gpio_reset_pin(gpio_num_t(pin));
        gpio_set_level(gpio_num_t(pin), 1);
        gpio_set_direction(gpio_num_t(pin), GPIO_MODE_OUTPUT);
    }
    // the weakest edges, to keep the radio interference in the aviation band low
    gpio_set_drive_capability(gpio_num_t(c.sclk), GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability(gpio_num_t(c.mosi), GPIO_DRIVE_CAP_0);

    spi_device_interface_config_t dev = {};
    dev.mode = 0;
    dev.clock_speed_hz = c.clock_hz;
    dev.spics_io_num = -1; // select() drives it, for a whole sequence of transfers
    dev.flags = SPI_DEVICE_HALFDUPLEX;
    dev.queue_size = 1;
    xSemaphoreTake(_mutex, portMAX_DELAY);
    ESP_ERROR_CHECK(spi_bus_add_device(spi_host_device_t(c.spi_host), &dev, &_spi));
    xSemaphoreGive(_mutex);
    ESP_LOGI(TAG, "%dx%d, %d kHz", _width, _height, c.clock_hz / 1000);

    gpio_set_level(gpio_num_t(c.reset), 0);
    delayMs(10);
    gpio_set_level(gpio_num_t(c.reset), 1);
    delayMs(120);

    select();
    command(SOFTWARE_RESET);
    release();
    delayMs(5);
    select();
    command(SLEEP_OUT);
    release();
    delayMs(120);

    select();
    command(PIXEL_FORMAT, &RGB565, 1);
    command(MEMORY_ACCESS, &access, 1);
    command(INVERSION_OFF);
    command(NORMAL_MODE_ON);
    for (const Setting &s : POWER_AND_TIMING) {
        command(s.cmd, s.data, s.n);
    }
    command(DISPLAY_ON);
    release();
}

void Ili9341::write(int16_t x, int16_t y, int16_t w, int16_t h, const uint16_t *pixels)
{
    const int16_t x1 = x + w - 1, y1 = y + h - 1;
    const uint8_t columns[4] = {uint8_t(x >> 8), uint8_t(x), uint8_t(x1 >> 8), uint8_t(x1)};
    const uint8_t rows[4] = {uint8_t(y >> 8), uint8_t(y), uint8_t(y1 >> 8), uint8_t(y1)};
    select();
    command(COLUMN_ADDRESS, columns, 4);
    command(ROW_ADDRESS, rows, 4);
    command(MEMORY_WRITE);
    transmit(pixels, w * h * int(sizeof(uint16_t)));
    release();
}

void Ili9341::setScrollMargins(int16_t top, int16_t bottom)
{
    const int16_t middle = _height - top - bottom;
    if (middle < 0) {
        return;
    }
    const uint8_t data[6] = {uint8_t(top >> 8), uint8_t(top), uint8_t(middle >> 8), uint8_t(middle), uint8_t(bottom >> 8), uint8_t(bottom)};
    select();
    command(SCROLL_DEFINITION);
    transmit(data, 4);
    transmit(data + 4, 2);
    release();
}

void Ili9341::scrollTo(int16_t row)
{
    const uint8_t data[2] = {uint8_t(row >> 8), uint8_t(row)};
    select();
    command(SCROLL_START, data, 2);
    release();
}

void Ili9341::select()
{
    xSemaphoreTake(_mutex, portMAX_DELAY);
    gpio_set_level(gpio_num_t(_cs), 0);
}

void Ili9341::release()
{
    gpio_set_level(gpio_num_t(_cs), 1);
    xSemaphoreGive(_mutex);
}

void Ili9341::command(uint8_t cmd)
{
    gpio_set_level(gpio_num_t(_dc), 0);
    transmit(&cmd, 1);
    gpio_set_level(gpio_num_t(_dc), 1); // anything after it is data
}

void Ili9341::command(uint8_t cmd, const uint8_t *data, int n)
{
    command(cmd);
    for (int i = 0; i < n; i += 4) {
        transmit(data + i, n - i < 4 ? n - i : 4);
    }
}

void Ili9341::transmit(const void *data, int bytes)
{
    spi_transaction_t t = {};
    t.length = bytes * 8;
    esp_err_t err;
    if (bytes <= 4) {
        // within the transaction, and polled: a few bytes take less time than a task switch
        t.flags = SPI_TRANS_USE_TXDATA;
        memcpy(t.tx_data, data, bytes);
        err = spi_device_polling_transmit(_spi, &t);
    }
    else {
        t.tx_buffer = data;
        err = spi_device_transmit(_spi, &t);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI transfer failed: %s", esp_err_to_name(err));
    }
}
