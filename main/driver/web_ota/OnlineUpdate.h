/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

// Online firmware update client, see docs/online-update.md
//
// Runs only in the dedicated update boot mode. A worker task brings up a plain WiFi station
// (no XCVario client socket), asks xcvario.com for offers, and on request downloads, verifies
// (SHA-256 + ECDSA P-256 signature) and installs the main application image.

#pragma once

#include <atomic>
#include <string>
#include <vector>
#include <cstdint>

#ifndef XCV_UPDATE_BASE_URL
#define XCV_UPDATE_BASE_URL "https://xcvario.com/wp-json/xcvario/v1/"
#endif

namespace OnlineUpdate {

constexpr const char *PRODUCT_MAIN = "xcvario_pure";
constexpr const char *PRODUCT_MAGSENS = "CanMagSens";
constexpr int PROTO = 1;
constexpr int MAX_OFFERS = 6; // up to 3 per product, two products

enum class Phase : uint8_t {
    IDLE,
    CONNECTING,  // WiFi station connect
    QUERYING,    // POST /check
    SELECT,      // offers available, waiting for the user
    NOTHING,     // no offer, message() tells why
    DOWNLOADING, // progress() in percent
    VERIFYING,
    DONE,        // new image is set as boot partition
    FAILED       // message() tells why
};

struct Offer {
    int id = 0;
    std::string product;
    std::string kind;    // fix, feature, mandatory, downgrade
    std::string version;
    std::string title;
    std::string date;    // build date of the image, "2026-12-10", empty from older servers
    std::string url;
    uint32_t size = 0;
    uint8_t sha256[32] = {};
    int key_id = 0;
    std::string sig_b64;
    bool installable = false; // this firmware can install it (main component only for now)
    bool downgrade = false;   // version lower than the running one
};

// Numeric compare of the release part ("2.1.13-4-gabc" -> 2.1.13). Returns <0, 0, >0.
int compareVersions(const char *a, const char *b);
// Release part of a version string, e.g. "2.1.13" of "2.1.13-4-gabc1234-dirty"
std::string releasePart(const char *v);
// True for a clean public release "x.EVEN[.y]", odd minor versions never get installed online
bool publicRelease(const char *v);

class Client
{
public:
    static Client &instance();

    void startCheck();      // spawn the worker: connect, report pending, query
    void install(int idx);  // install offers()[idx], only valid in Phase::SELECT

    Phase phase() const { return _phase.load(); }
    int progress() const { return _progress.load(); }
    const char *message() const { return _msg; } // valid in NOTHING / FAILED / DONE
    const std::vector<Offer> &offers() const { return _offers; } // valid from SELECT on
    const char *ssid() const;

private:
    Client() = default;
    static void worker(void *arg);
    void runCheck();
    void runInstall(const Offer &o);
    void fail(const char *msg);
    void setMsg(const char *msg);

    std::atomic<Phase> _phase{Phase::IDLE};
    std::atomic<int> _progress{0};
    std::atomic<int> _install_idx{-1};
    char _msg[64] = "";
    std::vector<Offer> _offers;
    void *_task = nullptr;
};

} // namespace OnlineUpdate
