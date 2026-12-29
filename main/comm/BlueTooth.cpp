/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "BlueTooth.h"
#include "setup/SetupCommon.h"
#include "test/HeapMark.h"
#include "logdefnone.h"

#include <esp_bt.h>
#include <esp_bt_main.h>
#include <esp_bt_device.h>
#include <esp_gap_bt_api.h>


BlueTooth& BlueTooth::instance()
{
    static BlueTooth inst;
    return inst;
}

void BlueTooth::reserve(bool classic, bool ble)
{
    const uint8_t mode = (classic ? CLASSIC : 0) | (ble ? BLE : 0);
    const uint8_t unused = (BLE | CLASSIC) & ~mode;
    if ( refCount > 0 || _mode != (BLE | CLASSIC) || ! unused ) {
        return;
    }
    // without any mode the Bluedroid stack's own static memory goes as well
    const esp_err_t ret = mode ? esp_bt_controller_mem_release(static_cast<esp_bt_mode_t>(unused))
                               : esp_bt_mem_release(ESP_BT_MODE_BTDM);
    if ( ret != ESP_OK ) {
        ESP_LOGE(FNAME, "Bluetooth memory release failed: %s", esp_err_to_name(ret));
        return;
    }
    _mode = mode;
    ESP_LOGI(FNAME, "Bluetooth memory released, modes kept %x", mode);
    heapMark("Bluetooth memory released");
}

void BlueTooth::acquire()
{
    if (++refCount == 1) {
        init();
    }
}

void BlueTooth::release()
{
    if (--refCount == 0) {
        deinit();
    }
}

void BlueTooth::init()
{
    ESP_LOGI(FNAME,"BT init()" );
    if ( ! _mode ) {
        ESP_LOGW(FNAME, "Bluetooth memory released, a reboot brings it back");
        return;
    }
    heapMark("before Bluetooth");

    // Initialize BlueTooth, the controller only in the modes still reserved
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    bt_cfg.mode = _mode;
    esp_err_t ret = esp_bt_controller_init(&bt_cfg);
    if (ret) {
        ESP_LOGE(FNAME, "BlueTooth controller initialize failed");
        return;
    }
    ret = esp_bt_controller_enable(static_cast<esp_bt_mode_t>(_mode));
    if (ret) {
        ESP_LOGE(FNAME, "BlueTooth controller enable failed");
        return;
    }

    // Initialize Bluedroid stack
    ret = esp_bluedroid_init();
    if (ret) {
        ESP_LOGE(FNAME, "Bluedroid stack initialize failed");
        return;
    }

    ret = esp_bluedroid_enable();
    if (ret) {
        ESP_LOGE(FNAME, "Bluedroid stack enable failed");
        return;
    }

    heapMark("Bluetooth controller and Bluedroid");
    _running = true;
    // Set the classic BlueTooth device name, BLE sets its own with the advertising
    if ( _mode & CLASSIC ) {
        ret = esp_bt_gap_set_device_name(SetupCommon::getID());
        if (ret != ESP_OK)
        {
            ESP_LOGE(FNAME, "Failed to set device name: %s", esp_err_to_name(ret));
        }
    }
}


void BlueTooth::deinit()
{
    if ( ! _running ) {
        return;
    }
    _running = false;
    esp_bluedroid_disable();
    esp_bluedroid_deinit();
    esp_bt_controller_disable();
    esp_bt_controller_deinit();
}