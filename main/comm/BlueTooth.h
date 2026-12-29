/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include <atomic>
#include <cstdint>

class BlueTooth {
public:
    // the controller modes, as esp_bt_mode_t
    static constexpr uint8_t BLE = 0x01;
    static constexpr uint8_t CLASSIC = 0x02;

    static BlueTooth& instance();
    // Once at boot, before the first acquire(): the memory of the modes no configured device uses goes back to the
    // heap. A released mode comes back only with a reboot.
    void reserve(bool classic, bool ble);
    void acquire();
    void release();
    bool isActive() const { return refCount > 0; } // the radio is in use, WiFi can't run at the same time
    bool running(uint8_t mode) const { return _running && (_mode & mode); } // the stack is up for this mode

private:
    BlueTooth() = default;
    void init();
    void deinit();

    std::atomic<int> refCount{0};
    uint8_t _mode = BLE | CLASSIC; // the modes whose memory is still reserved
    bool _running = false;
};
