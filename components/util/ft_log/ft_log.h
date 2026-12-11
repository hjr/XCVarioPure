/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/
 
/*
 * Factory test log.
 *
 * All results of the assembly assessment go into one NVS blob (namespace "ft"),
 * independent of the setup variables. A factory reset or the "Clear NVS" action
 * of the setup do not touch it. It can be released with ft::clear().
 *
 * Life cycle:
 *  ft::begin()      at boot in factory mode; loads the stored log, counts the boot
 *  ft::check/set    record results; ignored when no session is active
 *  ft::commit()     write the log to NVS (only if something changed)
 *  ft::finalize()   mark the log complete; from then on it is read-only
 *  ft::clear()      erase the blob
 *
 * The report is served as one self contained HTML file (GET /ft/report), with
 * the raw data embedded as JSON. Print to PDF from the browser.
 */
#pragma once

#include "ft_tests.h"

#include <esp_err.h>
#include <esp_http_server.h>

#include <cstdint>
#include <string_view>

namespace ft {

enum class Status : uint8_t { NotRun = 0, Pass, Fail, Skip }; // stored in NVS, do not reorder

// Start recording, unless the stored log is already finalized. Returns true if recording.
bool begin();
bool active();
// A valid log is stored (draft or final).
bool present();
// Check a raw value (see scale in ft_tests.h) against the limits and record it.
bool check(Test id, int32_t raw);
// Record a verdict; value is shown in the report for tests with a unit, else it is an error code (0 = none).
void set(Test id, bool pass, int32_t value = 0);
void skip(Test id);
// Device information shown in the report header, e.g. note("IMU", "ICM20602"). Kept in the blob.
void note(std::string_view key, std::string_view value);
esp_err_t commit();
// Timestamp and close the log; further results are ignored until clear().
esp_err_t finalize();
esp_err_t clear();
// GET /ft/report -> HTML download, POST /ft/clear -> erase blob. Uses two URI handler slots.
esp_err_t registerHttp(httpd_handle_t srv);

} // namespace ft
