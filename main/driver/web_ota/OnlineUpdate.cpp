/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

// Online firmware update client, protocol in docs/online-update.md

#include "OnlineUpdate.h"

#include "setup/SetupNG.h"
#include "setup/SetupCommon.h"
#include "version.h"
#include "logdef.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/event_groups.h>

#include <esp_wifi.h>
#include <esp_netif.h>
#include <esp_event.h>
#include <esp_mac.h>
#include <esp_chip_info.h>
#include <esp_flash.h>
#include <esp_ota_ops.h>
#include <esp_app_desc.h>
#include <esp_app_format.h>
#include <esp_http_client.h>
#include <esp_crt_bundle.h>
#include <nvs.h>
#include <cJSON.h>

#include <mbedtls/sha256.h>
#include <mbedtls/pk.h>
#include <mbedtls/base64.h>

#include <cstring>
#include <cstdio>
#include <memory>

extern bool netif_initialized; // WifiApSta.cpp

// Public keys of the release signing keys, indexed by key_id (docs/online-update.md §6)
extern const char update_key1_pem_start[] asm("_binary_update_key1_pub_pem_start");

namespace OnlineUpdate {

namespace {

struct UpdateKey {
    int id;
    const char *pem;
};
const UpdateKey KEYS[] = {
    {1, update_key1_pem_start},
};

constexpr const char *USER_AGENT = "XCVario/" FW_VERSION;
constexpr int WIFI_CONNECT_TIMEOUT_MS = 30000;
constexpr int WIFI_MAX_RETRIES = 5;
constexpr int HTTP_TIMEOUT_MS = 15000;
constexpr int DOWNLOAD_TIMEOUT_MS = 20000;
constexpr int MAX_RESPONSE = 4096;
constexpr int DL_CHUNK = 4096;
constexpr int MAX_REDIRECTS = 3;

constexpr const char *NVS_NS = "xcv_upd";
constexpr const char *NVS_REPORT = "report";

//
// WiFi station, independent of the WifiApSta client link to a master XCVario
//
constexpr EventBits_t BIT_GOT_IP = BIT0;
constexpr EventBits_t BIT_FAILED = BIT1;
EventGroupHandle_t s_wifi_evt = nullptr;
int s_retries = 0;
int s_disc_reason = 0;

void sta_event_handler(void *, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_disc_reason = ((wifi_event_sta_disconnected_t *)data)->reason;
        ESP_LOGW(FNAME, "STA disconnected, reason %d", s_disc_reason);
        if (s_retries++ < WIFI_MAX_RETRIES) {
            esp_wifi_connect();
        } else {
            xEventGroupSetBits(s_wifi_evt, BIT_FAILED);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        [[maybe_unused]] ip_event_got_ip_t *evt = (ip_event_got_ip_t *)data;
        ESP_LOGI(FNAME, "STA got ip " IPSTR, IP2STR(&evt->ip_info.ip));
        s_retries = 0;
        xEventGroupSetBits(s_wifi_evt, BIT_GOT_IP);
    }
}

bool wifi_connect(char *err, size_t errlen)
{
    t_tenchar_id ap = ota_ap.get();
    t_tenchar_id pwd = ota_pwd.get();
    const char *ssid = ap.id;
    if (ssid[0] == '\0') {
        snprintf(err, errlen, "No access point set");
        return false;
    }

    if (!netif_initialized) {
        netif_initialized = true;
        ESP_ERROR_CHECK(esp_netif_init());
    }
    esp_err_t e = esp_event_loop_create_default();
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {
        snprintf(err, errlen, "Event loop: %s", esp_err_to_name(e));
        return false;
    }
    s_wifi_evt = xEventGroupCreate();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if ((e = esp_wifi_init(&cfg)) != ESP_OK) {
        snprintf(err, errlen, "WiFi init: %s", esp_err_to_name(e));
        return false;
    }
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, sta_event_handler, nullptr, nullptr);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, sta_event_handler, nullptr, nullptr);

    wifi_config_t wc = {};
    strlcpy((char *)wc.sta.ssid, ssid, sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, ota_wifi_password(pwd.id), sizeof(wc.sta.password));
    wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wc.sta.threshold.authmode = ota_wifi_password(pwd.id)[0] ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
    wc.sta.pmf_cfg.capable = true;
    wc.sta.pmf_cfg.required = false;

    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    if ((e = esp_wifi_start()) != ESP_OK) {
        snprintf(err, errlen, "WiFi start: %s", esp_err_to_name(e));
        return false;
    }
    // On ground and only for the update: full power instead of the configured AP power limit
    esp_wifi_set_max_tx_power(78); // 19.5 dBm

    EventBits_t bits = xEventGroupWaitBits(s_wifi_evt, BIT_GOT_IP | BIT_FAILED, pdFALSE, pdFALSE,
                                           pdMS_TO_TICKS(WIFI_CONNECT_TIMEOUT_MS));
    if (bits & BIT_GOT_IP) {
        return true;
    }
    if (bits & BIT_FAILED) {
        switch (s_disc_reason) {
        case WIFI_REASON_NO_AP_FOUND:
            snprintf(err, errlen, "AP not found");
            break;
        case WIFI_REASON_AUTH_FAIL:
        case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
        case WIFI_REASON_HANDSHAKE_TIMEOUT:
            snprintf(err, errlen, "Wrong password?");
            break;
        default:
            snprintf(err, errlen, "WiFi failed (%d)", s_disc_reason);
        }
    } else {
        snprintf(err, errlen, "WiFi timeout");
    }
    return false;
}

//
// HTTPS POST with a small JSON answer
//
struct RespBuf {
    char *buf;
    int len;
    int cap;
    bool overflow;
};

esp_err_t http_event(esp_http_client_event_t *e)
{
    if (e->event_id == HTTP_EVENT_ON_DATA && e->user_data) {
        RespBuf *r = static_cast<RespBuf *>(e->user_data);
        if (esp_http_client_get_status_code(e->client) != 200) {
            return ESP_OK; // e.g. the body of a redirect
        }
        if (r->len + e->data_len >= r->cap) {
            r->overflow = true;
            return ESP_OK;
        }
        memcpy(r->buf + r->len, e->data, e->data_len);
        r->len += e->data_len;
        r->buf[r->len] = '\0';
    }
    return ESP_OK;
}

// returns the HTTP status, or -1 on a transport error
int http_post(const char *endpoint, const char *body, RespBuf *resp)
{
    std::string url(XCV_UPDATE_BASE_URL);
    url += endpoint;

    esp_http_client_config_t cfg = {};
    cfg.url = url.c_str();
    cfg.method = HTTP_METHOD_POST;
    cfg.timeout_ms = HTTP_TIMEOUT_MS;
    cfg.user_agent = USER_AGENT;
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
    cfg.max_redirection_count = MAX_REDIRECTS;
    cfg.event_handler = http_event;
    cfg.user_data = resp;
    cfg.buffer_size = 2048;
    cfg.buffer_size_tx = 2048;

    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) {
        return -1;
    }
    esp_http_client_set_header(c, "Content-Type", "application/json");
    esp_http_client_set_post_field(c, body, strlen(body));
    esp_err_t err = esp_http_client_perform(c);
    int status = (err == ESP_OK) ? esp_http_client_get_status_code(c) : -1;
    ESP_LOGI(FNAME, "POST %s: %s, status %d", endpoint, esp_err_to_name(err), status);
    esp_http_client_cleanup(c);
    return status;
}

//
// identity
//
void hex(const uint8_t *in, size_t n, char *out)
{
    static const char *digits = "0123456789abcdef";
    for (size_t i = 0; i < n; i++) {
        out[2 * i] = digits[in[i] >> 4];
        out[2 * i + 1] = digits[in[i] & 0xf];
    }
    out[2 * n] = '\0';
}

bool unhex(const char *in, uint8_t *out, size_t n)
{
    if (!in || strlen(in) != 2 * n) {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        unsigned v;
        if (sscanf(in + 2 * i, "%2x", &v) != 1) {
            return false;
        }
        out[i] = (uint8_t)v;
    }
    return true;
}

// first 8 bytes of SHA-256("xcvario-update-v1" + MAC) as hex
void device_id(char out[17])
{
    uint8_t mac[6] = {};
    esp_efuse_mac_get_default(mac);
    const char *salt = "xcvario-update-v1";
    uint8_t digest[32];
    mbedtls_sha256_context ctx;
    mbedtls_sha256_init(&ctx);
    mbedtls_sha256_starts(&ctx, 0);
    mbedtls_sha256_update(&ctx, (const uint8_t *)salt, strlen(salt));
    mbedtls_sha256_update(&ctx, mac, sizeof(mac));
    mbedtls_sha256_finish(&ctx, digest);
    mbedtls_sha256_free(&ctx);
    hex(digest, 8, out);
}

const UpdateKey *find_key(int id)
{
    for (const auto &k : KEYS) {
        if (k.id == id) {
            return &k;
        }
    }
    return nullptr;
}

bool verify_signature(const Offer &o, const uint8_t hash[32])
{
    const UpdateKey *key = find_key(o.key_id);
    if (!key) {
        return false;
    }
    uint8_t sig[MBEDTLS_PK_SIGNATURE_MAX_SIZE];
    size_t siglen = 0;
    if (mbedtls_base64_decode(sig, sizeof(sig), &siglen, (const uint8_t *)o.sig_b64.c_str(), o.sig_b64.size()) != 0) {
        ESP_LOGE(FNAME, "signature not base64");
        return false;
    }
    mbedtls_pk_context pk;
    mbedtls_pk_init(&pk);
    int ret = mbedtls_pk_parse_public_key(&pk, (const uint8_t *)key->pem, strlen(key->pem) + 1);
    if (ret == 0) {
        ret = mbedtls_pk_verify(&pk, MBEDTLS_MD_SHA256, hash, 32, sig, siglen);
    }
    mbedtls_pk_free(&pk);
    ESP_LOGI(FNAME, "signature check key %d: %d", o.key_id, ret);
    return ret == 0;
}

//
// pending result report, kept in NVS over the reboot into the new firmware
//
void store_report(const char *json)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, NVS_REPORT, json);
        nvs_commit(h);
        nvs_close(h);
    }
}

std::string take_report()
{
    std::string ret;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        size_t len = 0;
        if (nvs_get_str(h, NVS_REPORT, nullptr, &len) == ESP_OK && len > 0 && len < 512) {
            ret.resize(len);
            nvs_get_str(h, NVS_REPORT, ret.data(), &len);
            ret.resize(len - 1);
        }
        nvs_erase_key(h, NVS_REPORT);
        nvs_commit(h);
        nvs_close(h);
    }
    return ret;
}

cJSON *report_json(const Offer &o, const char *result)
{
    char id[17];
    device_id(id);
    cJSON *r = cJSON_CreateObject();
    cJSON_AddNumberToObject(r, "proto", PROTO);
    cJSON_AddStringToObject(r, "device_id", id);
    cJSON_AddNumberToObject(r, "offer_id", o.id);
    cJSON_AddStringToObject(r, "product", o.product.c_str());
    cJSON_AddStringToObject(r, "from", releasePart(FW_VERSION).c_str());
    cJSON_AddStringToObject(r, "to", o.version.c_str());
    if (result) {
        cJSON_AddStringToObject(r, "result", result);
    }
    return r;
}

void send_report(cJSON *r)
{
    char *body = cJSON_PrintUnformatted(r);
    if (body) {
        char buf[64];
        RespBuf resp = {buf, 0, sizeof(buf), false};
        http_post("report", body, &resp); // answer is ignored
        cJSON_free(body);
    }
}

// a report stored before the reboot into the new firmware: decide on the result now
void send_pending_report()
{
    std::string pending = take_report();
    if (pending.empty()) {
        return;
    }
    cJSON *r = cJSON_Parse(pending.c_str());
    if (!r) {
        return;
    }
    cJSON *to = cJSON_GetObjectItem(r, "to");
    bool ok = cJSON_IsString(to) && releasePart(FW_VERSION) == to->valuestring;
    cJSON_AddStringToObject(r, "result", ok ? "ok" : "boot_fail");
    send_report(r);
    cJSON_Delete(r);
}

const char *json_str(const cJSON *o, const char *key, const char *dflt = "")
{
    const cJSON *i = cJSON_GetObjectItem(o, key);
    return cJSON_IsString(i) ? i->valuestring : dflt;
}

int json_int(const cJSON *o, const char *key, int dflt = 0)
{
    const cJSON *i = cJSON_GetObjectItem(o, key);
    return cJSON_IsNumber(i) ? (int)i->valuedouble : dflt;
}

std::string build_check_request()
{
    const esp_app_desc_t *app = esp_app_get_description();
    char id[17];
    device_id(id);
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    uint32_t flash = 0;
    esp_flash_get_size(nullptr, &flash);
    const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "proto", PROTO);
    cJSON_AddStringToObject(root, "device_id", id);
    cJSON_AddStringToObject(root, "serial", SetupCommon::getDefaultID());
    cJSON *keys = cJSON_AddArrayToObject(root, "key_ids");
    for (const auto &k : KEYS) {
        cJSON_AddItemToArray(keys, cJSON_CreateNumber(k.id));
    }

    cJSON *comps = cJSON_AddArrayToObject(root, "components");
    cJSON *m = cJSON_CreateObject();
    cJSON_AddStringToObject(m, "product", app->project_name);
    cJSON_AddNumberToObject(m, "hw_rev", hardwareRevision.get());
    cJSON_AddStringToObject(m, "fw", FW_VERSION);
    cJSON_AddNumberToObject(m, "chip_rev", chip.revision);
    cJSON_AddNumberToObject(m, "flash_mb", flash / (1024 * 1024));
    cJSON_AddNumberToObject(m, "max_size", next ? next->size : 0);
#ifdef CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE
    cJSON_AddBoolToObject(m, "rollback", true);
#else
    cJSON_AddBoolToObject(m, "rollback", false);
#endif
    cJSON_AddBoolToObject(m, "install", true);
    cJSON_AddItemToArray(comps, m);

    // MagSens: last release seen on the CAN bus, offers are informational until the CAN transfer exists
    if (magsens_release.get() > 0) {
        cJSON *ms = cJSON_CreateObject();
        cJSON_AddStringToObject(ms, "product", PRODUCT_MAGSENS);
        cJSON_AddNumberToObject(ms, "hw_rev", 1);
        cJSON_AddStringToObject(ms, "fw", std::to_string(magsens_release.get()).c_str());
        cJSON_AddNullToObject(ms, "max_size");
        cJSON_AddBoolToObject(ms, "install", false);
        cJSON_AddItemToArray(comps, ms);
    }

    char *s = cJSON_PrintUnformatted(root);
    std::string ret(s ? s : "");
    cJSON_free(s);
    cJSON_Delete(root);
    return ret;
}

} // anonymous namespace


//
// version helpers
//
std::string releasePart(const char *v)
{
    std::string r;
    for (; v && *v && *v != '-'; ++v) {
        r += *v;
    }
    return r;
}

bool publicRelease(const char *v)
{
    // clean "major.minor[.patch]" with an even minor, odd minors are internal only
    int major, minor, n = 0;
    if (!v || sscanf(v, "%d.%d%n", &major, &minor, &n) != 2) {
        return false;
    }
    for (const char *p = v + n; *p; ++p) {
        if (*p != '.' && (*p < '0' || *p > '9')) {
            return false;
        }
    }
    return major >= 0 && minor >= 0 && minor % 2 == 0;
}

int compareVersions(const char *a, const char *b)
{
    // numeric per dot separated part, missing parts count as 0
    while ((a && *a && *a != '-') || (b && *b && *b != '-')) {
        long na = 0, nb = 0;
        if (a && *a && *a != '-') {
            char *end;
            na = strtol(a, &end, 10);
            a = (*end == '.') ? end + 1 : end;
        }
        if (b && *b && *b != '-') {
            char *end;
            nb = strtol(b, &end, 10);
            b = (*end == '.') ? end + 1 : end;
        }
        if (na != nb) {
            return na < nb ? -1 : 1;
        }
        // guard against garbage that strtol does not consume
        if (a && *a && *a != '-' && *a != '.' && (*a < '0' || *a > '9')) a = "";
        if (b && *b && *b != '-' && *b != '.' && (*b < '0' || *b > '9')) b = "";
    }
    return 0;
}


//
// Client
//
Client &Client::instance()
{
    static Client client;
    return client;
}

const char *Client::ssid() const
{
    static t_tenchar_id ap;
    ap = ota_ap.get();
    return ap.id;
}

void Client::setMsg(const char *msg)
{
    strlcpy(_msg, msg ? msg : "", sizeof(_msg));
}

void Client::fail(const char *msg)
{
    ESP_LOGE(FNAME, "online update failed: %s", msg);
    setMsg(msg);
    _phase = Phase::FAILED;
}

void Client::startCheck()
{
    if (_task) {
        return;
    }
    // TLS handshake and cJSON need some stack
    xTaskCreate(&Client::worker, "onlineupd", 10240, this, 5, (TaskHandle_t *)&_task);
}

void Client::install(int idx)
{
    if (_phase != Phase::SELECT || idx < 0 || idx >= (int)_offers.size() || !_offers[idx].installable) {
        return;
    }
    _install_idx = idx;
    xTaskNotifyGive((TaskHandle_t)_task);
}

void Client::worker(void *arg)
{
    Client *self = static_cast<Client *>(arg);
    self->runCheck();
    if (self->_phase == Phase::SELECT) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int idx = self->_install_idx;
        if (idx >= 0 && idx < (int)self->_offers.size()) {
            self->runInstall(self->_offers[idx]);
        }
    }
    // The screen reboots in every end state, the task just idles until then
    while (true) {
        vTaskDelay(portMAX_DELAY);
    }
}

void Client::runCheck()
{
    char err[48];
    _phase = Phase::CONNECTING;
    if (!wifi_connect(err, sizeof(err))) {
        fail(err);
        return;
    }

    _phase = Phase::QUERYING;
    send_pending_report();

    std::string req = build_check_request();
    ESP_LOGI(FNAME, "check: %s", req.c_str());
    std::unique_ptr<char[]> buf(new char[MAX_RESPONSE + 1]);
    buf[0] = '\0';
    RespBuf resp = {buf.get(), 0, MAX_RESPONSE, false};
    int status = http_post("check", req.c_str(), &resp);
    if (status < 0) {
        fail("xcvario.com unreachable");
        return;
    }
    if (status != 200) {
        snprintf(err, sizeof(err), "Server error %d", status);
        fail(err);
        return;
    }
    if (resp.overflow) {
        fail("Server answer too long");
        return;
    }

    cJSON *root = cJSON_Parse(buf.get());
    if (!root || json_int(root, "proto") != PROTO) {
        cJSON_Delete(root);
        fail("Bad server answer");
        return;
    }
    const std::string st = json_str(root, "status"); // copy, root is deleted before st is used
    setMsg(json_str(root, "message"));

    const esp_app_desc_t *app = esp_app_get_description();
    std::string mags_fw = std::to_string(magsens_release.get());
    const cJSON *offers = cJSON_GetObjectItem(root, "offers");
    const cJSON *it;
    cJSON_ArrayForEach(it, offers)
    {
        if ((int)_offers.size() >= MAX_OFFERS) {
            break;
        }
        Offer o;
        o.id = json_int(it, "id");
        o.product = json_str(it, "product");
        o.kind = json_str(it, "kind");
        o.version = json_str(it, "version");
        o.title = json_str(it, "title");
        o.date = std::string(json_str(it, "date")).substr(0, 10);
        o.url = json_str(it, "url");
        o.size = (uint32_t)json_int(it, "size");
        o.key_id = json_int(it, "key_id");
        o.sig_b64 = json_str(it, "sig");
        bool hash_ok = unhex(json_str(it, "sha256"), o.sha256, sizeof(o.sha256));

        const char *running;
        if (o.product == app->project_name) {
            running = FW_VERSION;
        } else if (o.product == PRODUCT_MAGSENS && magsens_release.get() > 0) {
            running = mags_fw.c_str();
        } else {
            ESP_LOGW(FNAME, "offer %d for unknown product %s", o.id, o.product.c_str());
            continue;
        }
        if (o.version.empty()) {
            continue;
        }
        if (o.product == app->project_name && !publicRelease(o.version.c_str())) {
            ESP_LOGW(FNAME, "drop non public release %s", o.version.c_str());
            continue;
        }
        o.downgrade = compareVersions(o.version.c_str(), running) < 0;
        if (o.downgrade && o.kind != "downgrade") {
            ESP_LOGW(FNAME, "drop undeclared downgrade to %s", o.version.c_str());
            continue;
        }
        o.installable = o.product == app->project_name && hash_ok && o.size > 0
            && o.url.rfind("https://", 0) == 0 && find_key(o.key_id) != nullptr && !o.sig_b64.empty();
        if (o.title.empty()) {
            o.title = o.kind;
        }
        _offers.push_back(std::move(o));
    }
    cJSON_Delete(root);

    if (_offers.empty()) {
        if (_msg[0] == '\0') {
            if (st == "up_to_date" || st == "ok") {
                setMsg("Firmware is up to date");
            } else if (st == "unknown_device") {
                setMsg("Device not known");
            } else {
                setMsg(st.c_str());
            }
        }
        _phase = Phase::NOTHING;
        return;
    }
    _phase = Phase::SELECT;
}

void Client::runInstall(const Offer &o)
{
    _progress = 0;
    _phase = Phase::DOWNLOADING;
    char err[48];

    const esp_partition_t *part = esp_ota_get_next_update_partition(nullptr);
    if (!part) {
        fail("No OTA partition");
        return;
    }
    if (o.size > part->size) {
        fail("Image too large");
        return;
    }

    esp_http_client_config_t cfg = {};
    cfg.url = o.url.c_str();
    cfg.timeout_ms = DOWNLOAD_TIMEOUT_MS;
    cfg.user_agent = USER_AGENT;
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
    cfg.buffer_size = DL_CHUNK;
    cfg.buffer_size_tx = 2048; // GitHub release assets redirect to a ~1 kB signed URL
    cfg.keep_alive_enable = true;
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) {
        fail("HTTP init failed");
        return;
    }

    // open, follow redirects manually (open/read API does not do it)
    int status = 0;
    int64_t clen = 0;
    for (int redirects = 0;; redirects++) {
        esp_err_t e = esp_http_client_open(c, 0);
        if (e != ESP_OK) {
            esp_http_client_cleanup(c);
            fail("Download connect failed");
            return;
        }
        clen = esp_http_client_fetch_headers(c);
        status = esp_http_client_get_status_code(c);
        bool redirect = status == 301 || status == 302 || status == 303 || status == 307 || status == 308;
        if (!redirect || redirects >= MAX_REDIRECTS) {
            break;
        }
        esp_http_client_set_redirection(c);
        char drain[128];
        while (esp_http_client_read(c, drain, sizeof(drain)) > 0) {
        }
        esp_http_client_close(c);
    }
    if (status != 200) {
        esp_http_client_cleanup(c);
        snprintf(err, sizeof(err), "Download error %d", status);
        fail(err);
        return;
    }
    if (clen > 0 && clen != (int64_t)o.size) {
        esp_http_client_cleanup(c);
        fail("Size mismatch");
        return;
    }

    std::unique_ptr<char[]> buf(new char[DL_CHUNK]);
    esp_ota_handle_t ota = 0;
    bool ota_begun = false;
    mbedtls_sha256_context sha;
    mbedtls_sha256_init(&sha);
    mbedtls_sha256_starts(&sha, 0);

    // the app descriptor must be completely in the first chunk
    constexpr int DESC_END = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t) + sizeof(esp_app_desc_t);
    static_assert(DESC_END <= DL_CHUNK);
    uint32_t received = 0;
    int fill = 0;
    const char *problem = nullptr;
    const char *result = "dl_fail";

    while (!problem) {
        int n = esp_http_client_read(c, buf.get() + fill, DL_CHUNK - fill);
        if (n < 0) {
            problem = "Download interrupted";
            break;
        }
        if (n == 0) {
            if (esp_http_client_is_complete_data_received(c) || received + fill >= o.size) {
                // flush the rest below
            } else {
                problem = "Download interrupted";
                break;
            }
        }
        fill += n;
        bool last = (n == 0) || (received + fill >= o.size);
        if (fill < DL_CHUNK && !last) {
            continue; // collect a full chunk
        }

        if (!ota_begun) {
            if (fill < DESC_END) {
                problem = "Image too short";
                break;
            }
            const esp_app_desc_t *desc = (const esp_app_desc_t *)(buf.get() + sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t));
            if (desc->magic_word != ESP_APP_DESC_MAGIC_WORD || strncmp(desc->project_name, o.product.c_str(), sizeof(desc->project_name)) != 0) {
                problem = "Wrong product image";
                result = "verify_fail";
                break;
            }
            if (strncmp(desc->version, o.version.c_str(), sizeof(desc->version)) != 0) {
                ESP_LOGE(FNAME, "image version %.32s, offered %s", desc->version, o.version.c_str());
                problem = "Wrong version image";
                result = "verify_fail";
                break;
            }
            if (esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &ota) != ESP_OK) {
                problem = "Flash erase failed";
                break;
            }
            ota_begun = true;
        }
        if (received + fill > o.size) {
            problem = "Size mismatch";
            break;
        }
        mbedtls_sha256_update(&sha, (const uint8_t *)buf.get(), fill);
        if (fill > 0 && esp_ota_write(ota, buf.get(), fill) != ESP_OK) {
            problem = "Flash write failed";
            break;
        }
        received += fill;
        fill = 0;
        _progress = (int)((uint64_t)received * 100 / o.size);
        if (last) {
            break;
        }
    }
    esp_http_client_cleanup(c);

    uint8_t digest[32];
    mbedtls_sha256_finish(&sha, digest);
    mbedtls_sha256_free(&sha);

    if (!problem && received != o.size) {
        problem = "Size mismatch";
    }
    if (!problem) {
        _phase = Phase::VERIFYING;
        result = "verify_fail";
        if (memcmp(digest, o.sha256, sizeof(digest)) != 0) {
            problem = "Checksum mismatch";
        } else if (!verify_signature(o, digest)) {
            problem = "Signature invalid";
        } else if (esp_ota_end(ota) != ESP_OK) {
            ota_begun = false; // esp_ota_end frees the handle in any case
            problem = "Image invalid";
        } else {
            ota_begun = false;
            if (esp_ota_set_boot_partition(part) != ESP_OK) {
                problem = "Set boot failed";
            }
        }
    }

    if (problem) {
        if (ota_begun) {
            esp_ota_abort(ota);
        }
        cJSON *r = report_json(o, result);
        send_report(r);
        cJSON_Delete(r);
        fail(problem);
        return;
    }

    // the new firmware reports the result on its next check
    cJSON *r = report_json(o, nullptr);
    char *s = cJSON_PrintUnformatted(r);
    if (s) {
        store_report(s);
        cJSON_free(s);
    }
    cJSON_Delete(r);

    _progress = 100;
    setMsg(o.version.c_str());
    _phase = Phase::DONE;
}

} // namespace OnlineUpdate
