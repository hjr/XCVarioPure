/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/
 
#include "ft_log.h"

#include <esp_app_desc.h>
#include <esp_chip_info.h>
#include <esp_flash.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_rom_crc.h>
#include <nvs_handle.hpp>
#include <sdkconfig.h>

#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <type_traits>

namespace ft {

namespace {

constexpr const char *TAG = "ft_log";
constexpr const char *NVS_NS = "ft";
constexpr const char *NVS_KEY = "log";
constexpr uint16_t MAGIC = 0x5446; // "FT"
constexpr uint8_t VERSION = 12;
constexpr size_t NOTES = 128; // "key=value;key=value;..."
constexpr uint8_t FLAG_FINAL = 0x01;

// ---- NVS blob, layout version 4 --------------------------------------------
struct __attribute__((packed)) Result {
    uint8_t st; // Status
    int16_t v;
};
struct __attribute__((packed)) Blob {
    uint16_t magic;
    uint8_t ver, n;
    uint32_t ts;    // time of finalize(), unix time, 0 = unknown
    uint8_t boots;  // boots in factory mode, rework shows up here
    uint8_t flags;
    char notes[NOTES];
    Result r[COUNT];
    uint16_t crc;
};
static_assert(std::is_trivially_copyable_v<Blob>);
static_assert(sizeof(Blob) == 10 + NOTES + 3 * COUNT + 2, "blob layout changed, bump VERSION");

Blob s_log;
bool s_active = false;
bool s_dirty = false;

uint16_t crcOf(const Blob &b)
{
    return esp_rom_crc16_le(0, reinterpret_cast<const uint8_t *>(&b), offsetof(Blob, crc));
}

bool load(Blob &b)
{
    auto h = nvs::open_nvs_handle(NVS_NS, NVS_READONLY);
    size_t len = 0;
    if (!h || h->get_item_size(nvs::ItemType::BLOB, NVS_KEY, len) != ESP_OK || len != sizeof(Blob)
        || h->get_blob(NVS_KEY, &b, sizeof(Blob)) != ESP_OK) {
        return false;
    }
    return b.magic == MAGIC && b.ver == VERSION && b.n == COUNT && b.crc == crcOf(b);
}

esp_err_t store()
{
    s_log.crc = crcOf(s_log);
    esp_err_t e = ESP_OK;
    auto h = nvs::open_nvs_handle(NVS_NS, NVS_READWRITE, &e);
    if (!h) return e;
    e = h->set_blob(NVS_KEY, &s_log, sizeof(s_log));
    if (e == ESP_OK) e = h->commit();
    if (e == ESP_OK) s_dirty = false;
    return e;
}

int16_t clamp16(int32_t v)
{
    return v > INT16_MAX ? INT16_MAX : v < INT16_MIN ? INT16_MIN : static_cast<int16_t>(v);
}

void record(Test id, Status st, int32_t v)
{
    if (!s_active || id >= COUNT) return;
    s_log.r[id].st = static_cast<uint8_t>(st);
    s_log.r[id].v = clamp16(v);
    s_dirty = true;
}

} // namespace

// ---- API -------------------------------------------------------------------
bool begin()
{
    if (s_active) return true;
    if (load(s_log)) {
        if (s_log.flags & FLAG_FINAL) {
            ESP_LOGI(TAG, "factory test log is finalized, not recording");
            return false;
        }
    } else {
        s_log = Blob{};
        s_log.magic = MAGIC;
        s_log.ver = VERSION;
        s_log.n = COUNT;
    }
    if (s_log.boots < UINT8_MAX) s_log.boots++;
    s_active = true;
    s_dirty = true;
    return true;
}

bool active() { return s_active; }

bool present()
{
    static Blob b; // keep it off the caller's stack
    return load(b);
}

bool check(Test id, int32_t raw)
{
    if (id >= COUNT) return false;
    bool ok = raw >= catalog[id].lo && raw <= catalog[id].hi;
    record(id, ok ? Status::Pass : Status::Fail, raw);
    return ok;
}

void set(Test id, bool pass, int32_t value) { record(id, pass ? Status::Pass : Status::Fail, value); }

void skip(Test id) { record(id, Status::Skip, 0); }

void note(std::string_view key, std::string_view value)
{
    if (!s_active) return;
    const std::string_view old(s_log.notes, strnlen(s_log.notes, NOTES));

    // keep all other entries, then append key=value;
    std::string out;
    out.reserve(NOTES);
    for (std::string_view rest = old; !rest.empty();) {
        size_t end = rest.find(';');
        std::string_view entry = rest.substr(0, end);
        rest.remove_prefix(end == std::string_view::npos ? rest.size() : end + 1);
        bool same_key = entry.size() > key.size() && entry.compare(0, key.size(), key) == 0 && entry[key.size()] == '=';
        if (!entry.empty() && !same_key) {
            out.append(entry).push_back(';');
        }
    }
    out.append(key).push_back('=');
    for (char c : value) { // separators and JSON specials are blanked
        bool bad = c == ';' || c == '=' || c == '"' || c == '\\' || static_cast<unsigned char>(c) < ' ';
        out.push_back(bad ? ' ' : c);
    }
    out.push_back(';');

    if (out.size() >= NOTES) {
        ESP_LOGW(TAG, "notes full, %.*s dropped", (int)key.size(), key.data());
        return;
    }
    if (out != old) {
        memcpy(s_log.notes, out.c_str(), out.size() + 1);
        s_dirty = true;
    }
}

esp_err_t commit()
{
    if (!s_active || !s_dirty) return ESP_OK;
    esp_err_t e = store();
    if (e != ESP_OK) ESP_LOGE(TAG, "commit failed: %s", esp_err_to_name(e));
    return e;
}

esp_err_t finalize()
{
    if (!s_active) return ESP_ERR_INVALID_STATE;
    time_t now = time(nullptr);
    s_log.ts = now > 1600000000 ? static_cast<uint32_t>(now) : 0;
    s_log.flags |= FLAG_FINAL;
    esp_err_t e = store();
    s_active = false;
    ESP_LOGI(TAG, "factory test log finalized (%s)", esp_err_to_name(e));
    return e;
}

esp_err_t clear()
{
    esp_err_t e = ESP_OK;
    auto h = nvs::open_nvs_handle(NVS_NS, NVS_READWRITE, &e);
    if (!h) return e;
    e = h->erase_item(NVS_KEY);
    if (e == ESP_OK || e == ESP_ERR_NVS_NOT_FOUND) e = h->commit();
    s_active = false;
    return e;
}

// ---- HTTP: template (flash) + JSON (streamed) = one HTML file ----------------
extern "C" const char tpl_start[] asm("_binary_ft_report_html_start");
extern "C" const char tpl_end[] asm("_binary_ft_report_html_end");

namespace {

__attribute__((format(printf, 2, 3)))
esp_err_t sendf(httpd_req_t *req, const char *fmt, ...)
{
    char b[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    if (n < 0) return ESP_FAIL;
    if (n >= (int)sizeof(b)) n = sizeof(b) - 1;
    return httpd_resp_send_chunk(req, b, n);
}

#define TRY(x) do { if ((x) != ESP_OK) return ESP_FAIL; } while (0)

esp_err_t reportGet(httpd_req_t *req)
{
    static Blob b; // keep it off the httpd task stack
    if (!load(b)) return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "No factory test log stored");

    uint8_t m[6];
    esp_efuse_mac_get_default(m);
    char mac[18], disp[64], sha[17];
    snprintf(mac, sizeof(mac), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
    snprintf(disp, sizeof(disp), "attachment; filename=\"ft_%02X%02X%02X%02X%02X%02X.html\"",
             m[0], m[1], m[2], m[3], m[4], m[5]);

    const esp_app_desc_t *a = esp_app_get_description();
    esp_app_get_elf_sha256(sha, sizeof(sha));
    esp_chip_info_t ci;
    esp_chip_info(&ci);
    uint32_t flash = 0;
    esp_flash_get_size(nullptr, &flash);

    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", disp);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    TRY(httpd_resp_send_chunk(req, tpl_start, tpl_end - tpl_start));
    TRY(sendf(req, "<script id=d type=application/json>{\"dev\":{\"mac\":\"%s\",\"chip\":\"%s\","
                   "\"rev\":\"%d.%d\",\"cores\":%d,\"flash\":%lu,",
              mac, CONFIG_IDF_TARGET, ci.revision / 100, ci.revision % 100, ci.cores,
              (unsigned long)(flash >> 20)));
    TRY(sendf(req, "\"proj\":\"%s\",\"ver\":\"%s\",\"built\":\"%s %s\",", a->project_name, a->version, a->date, a->time));
    TRY(sendf(req, "\"idf\":\"%s\",\"sha\":\"%s\"},", a->idf_ver, sha));
    TRY(sendf(req, "\"log\":{\"ts\":%lu,\"boots\":%u,\"final\":%s,\"crc\":\"%04X\"},",
              (unsigned long)b.ts, b.boots, (b.flags & FLAG_FINAL) ? "true" : "false", b.crc));
    TRY(sendf(req, "\"notes\":\"%.*s\",\"t\":[", (int)NOTES, b.notes));
    for (int i = 0; i < COUNT; i++) {
        const Def &d = catalog[i];
        TRY(sendf(req, "%s[\"%s\",\"%s\",%ld,%d,%ld,%ld,%u]", i ? "," : "", d.name, d.unit,
                  (long)d.scale, b.r[i].v, (long)d.lo, (long)d.hi, b.r[i].st));
    }
    TRY(sendf(req, "]}</script></body></html>\n"));
    return httpd_resp_send_chunk(req, nullptr, 0);
}

#undef TRY

esp_err_t clearPost(httpd_req_t *req)
{
    esp_err_t e = clear();
    return httpd_resp_sendstr(req, e == ESP_OK ? "OK" : esp_err_to_name(e));
}

httpd_uri_t uri(const char *path, httpd_method_t method, esp_err_t (*handler)(httpd_req_t *))
{
    httpd_uri_t u{};
    u.uri = path;
    u.method = method;
    u.handler = handler;
    return u;
}

} // namespace

esp_err_t registerHttp(httpd_handle_t srv)
{
    static const httpd_uri_t get = uri("/ft/report", HTTP_GET, reportGet);
    static const httpd_uri_t clr = uri("/ft/clear", HTTP_POST, clearPost);
    esp_err_t e = httpd_register_uri_handler(srv, &get);
    return e == ESP_OK ? httpd_register_uri_handler(srv, &clr) : e;
}

} // namespace ft
