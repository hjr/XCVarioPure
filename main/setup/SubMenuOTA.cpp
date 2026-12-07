/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "SubMenuOTA.h"

#include "comm/WifiApSta.h"
#include "comm/BlueTooth.h"
#include "primitive/SetupMenu.h"
#include "primitive/SetupMenuSelect.h"
#include "primitive/SetupMenuChar.h"
#include "SetupNG.h"
#include "Colors.h"
#include "AdaptUGC.h"
#include "logdef.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <cstdint>
#include <cstring>
#include <string>

extern AdaptUGC *MYUCG;

wifi_ap_record_t *wifi_scan_results = nullptr;
constexpr const uint16_t MAX_WIFI_SCAN_RESULTS = 20;

static const char PW_HELP[] = "WiFi network password, stored after a successful login";
static const char PW_PLACEHOLDER[] = "****";
// The menu entries keep only a pointer to their label, so the AP name needs its own storage
static char s_ap_label[33];
static SetupMenu *s_ota_menu = nullptr; // lives as long as the setup menu tree. Be aware that this pointer survives the free of the menu tree
enum { ENTRY_AP, ENTRY_PW, ENTRY_UPDATE, ENTRY_BT_WARNING };
static void update_ota_menu(SetupMenu *top);
constexpr int LOGIN_TEST_TIMEOUT_MS = 20000;

static void ensure_sta()
{
    if ( !WIFI ) {
        WifiApSta::createWifiApSta();
    }
    if ( !WIFI->isSTA() ) {
        ESP_LOGI(FNAME, "Switch to STA mode");
        WIFI->ConfigureIntf(8884);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// The password editor never shows the stored password, only a placeholder when one is set
static void show_password_placeholder(SetupMenuChar* p)
{
    bool stored = ota_pwd.get().id[0] != '\0';
    p->setValue(stored ? PW_PLACEHOLDER : "", stored);
}

static void show_status(MenuEntry* p, const char* msg, int ms)
{
    p->setHelp(msg);
    p->showHelp(true);
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static int action_select_ap(SetupMenuSelect* p) {
    if (p->getValue() == 101) {
        ensure_sta();
        if ( wifi_scan_results == nullptr ) {
            wifi_scan_results = new wifi_ap_record_t[MAX_WIFI_SCAN_RESULTS];
        }
        uint16_t num_aps = 0;
        WIFI->scanAPs(wifi_scan_results, num_aps, MAX_WIFI_SCAN_RESULTS);
        ESP_LOGI(FNAME, "Found %d APs", num_aps);
        p->delAllEntries();
        p->addEntry("Select One", 100);
        for (int i = 0; i < num_aps; ++i) {
            p->addEntry((const char*)wifi_scan_results[i].ssid, i);
            ESP_LOGI(FNAME, "Found AP: %s", wifi_scan_results[i].ssid);
        }
        p->addEntry("Refresh Scan", 101);
    }
    else if (p->getValue() < 100 && wifi_scan_results == nullptr) {
        // the stored AP was confirmed, there is no scan to pick from
        ESP_LOGI(FNAME, "Keep AP: %s", s_ap_label);
    }
    else if (p->getValue() < 100) {
        int idx = p->getValue();
        ESP_LOGI(FNAME, "Selected AP: %s", wifi_scan_results[idx].ssid);
        if ( strcmp(ota_ap.get().id, (const char*)wifi_scan_results[idx].ssid) != 0 ) {
            // another AP, the password belongs to the old one
            ota_pwd.set("");
            ota_pwd.commit();
        }
        ota_ap.set((const char*)wifi_scan_results[idx].ssid);
        ota_ap.commit(); // keep it for all further updates, also across a crash
        strlcpy(s_ap_label, (const char*)wifi_scan_results[idx].ssid, sizeof(s_ap_label));
        p->delAllEntries();
        p->addEntry(s_ap_label, idx);
        p->addEntry("Refresh Scan", 101);
    }
    else if (p->getValue() == 100) {
        ESP_LOGI(FNAME, "Cancel AP selection");
    }
    p->setSelect(0);
    update_ota_menu(s_ota_menu);
    return 0;
}

static int set_password(SetupMenuChar* p) {
    // The editor works on its own copy. An empty entry keeps the stored password and just tests the login again.
    // A password with only white space means "no password" (open network), trailing white space is never part of one.
    // A new password replaces the stored one only after a successful login. An open network is stored as a single space,
    // an empty ota_pwd means there is no tested access.
    bool changed = !p->isPlaceholder() && p->isDirty();
    std::string entered = changed ? std::string(p->value()) : std::string();
    bool keep = !changed || (entered.empty() && !p->wasBlank());
    t_tenchar_id ap = ota_ap.get();
    t_tenchar_id stored = ota_pwd.get();
    if ( ap.id[0] == '\0' ) {
        show_status(p, "Select an access point first", 2000);
    }
    else {
        const char *pwd = keep ? ota_wifi_password(stored.id) : entered.c_str();
        show_status(p, "Testing login ...", 0);
        ensure_sta();
        int reason = 0;
        if ( WIFI->testStaLogin(ap.id, pwd, LOGIN_TEST_TIMEOUT_MS, reason) ) {
            if ( keep ) {
                show_status(p, "Login ok", 1500);
            }
            else {
                ota_pwd.set(pwd[0] ? pwd : " ");
                ota_pwd.commit();
                show_status(p, "Login ok, password stored", 1500);
            }
        }
        else {
            ESP_LOGW(FNAME, "Login test failed, reason %d", reason);
            if ( keep && WifiApSta::isWrongPassword(reason) && stored.id[0] != '\0' ) {
                // the stored password is not valid (any more), only a tested password is kept
                ota_pwd.set("");
                ota_pwd.commit();
                ESP_LOGW(FNAME, "Stored password deleted");
            }
            show_status(p, WifiApSta::reasonText(reason), 2500);
        }
    }
    p->setHelp(PW_HELP);
    update_ota_menu(s_ota_menu);
    return 0;
}

static int action_check_updates(SetupMenuSelect* p) {
    int mode = p->getValue();
    if ( mode == SW_UPDATE_ONLINE && (ota_ap.get().id[0] == '\0' || ota_pwd.get().id[0] == '\0') ) {
        // no internet access configured
        software_update.set(SW_UPDATE_NONE);
        p->setHelp("Select an access point first");
        p->showHelp();
        vTaskDelay(pdMS_TO_TICKS(2000));
        p->setSelect(0);
        return 0;
    }
    if ( mode != SW_UPDATE_NONE ) {
        // re-start into the selected update mode, software_update is already set
        p->reBoot();
    }
    p->setSelect(0);
    return 0;
}

// Adapt the menu to the current state: Bluetooth in use, internet access tested
static void update_ota_menu(SetupMenu *top)
{
    if ( !top || top->getNrChilds() <= ENTRY_UPDATE ) {
        return;
    }
    // WiFi and Bluetooth can't run at the same time, no AP scan or login test while BT is in use
    bool bt = BlueTooth::instance().isActive();
    MenuEntry *ap = top->getEntry(ENTRY_AP);
    MenuEntry *pw = top->getEntry(ENTRY_PW);
    if ( bt ) {
        ap->lock();
        pw->lock();
    }
    else {
        ap->unlock();
        pw->unlock();
    }
    if ( bt && top->getNrChilds() == ENTRY_BT_WARNING ) {
        SetupMenuSelect *warn = new SetupMenuSelect("BT in use, no WiFi", RST_NONE);
        warn->lock();
        top->addEntry(warn);
    }
    else if ( !bt && top->getNrChilds() > ENTRY_BT_WARNING ) {
        top->delEntry(top->getEntry(ENTRY_BT_WARNING));
    }

    show_password_placeholder(static_cast<SetupMenuChar*>(pw));

    // "Check online" only with a stored password, it is stored only after a successful login
    SetupMenuSelect *upd = static_cast<SetupMenuSelect*>(top->getEntry(ENTRY_UPDATE));
    upd->delAllEntries();
    upd->addEntry("Cancel", SW_UPDATE_NONE);
    if ( ota_ap.get().id[0] != '\0' && ota_pwd.get().id[0] != '\0' ) {
        upd->addEntry("Check online", SW_UPDATE_ONLINE);
    }
    upd->addEntry("Start Webserver", SW_UPDATE_WEBSERVER);
    upd->setSelect(0);
}

void software_menu_create_OTA(SetupMenu *top) { // dynamic

    if ( top->getNrChilds() == 0 ) {
        top->setDynContent();
        s_ota_menu = top;

        SetupMenuSelect *ap_list = new SetupMenuSelect("WiFi", RST_NONE, action_select_ap, nullptr);
        ap_list->setHelp("Select WiFi network to connect to");
        strlcpy(s_ap_label, ota_ap.get().id, sizeof(s_ap_label));
        if (s_ap_label[0] != '\0') {
            ap_list->addEntry(s_ap_label, 0);
        }
        else {
            ap_list->addEntry("Cancel", 100);
        }
        ap_list->addEntry("Scan", 101);
        top->addEntry(ap_list); // ENTRY_AP

        SetupMenuChar *ap_pw = new SetupMenuChar("PW", "Aa0+# ", 32, RST_NONE, set_password);
        ap_pw->setHelp(PW_HELP);
        top->addEntry(ap_pw); // ENTRY_PW

        SetupMenuSelect* upd = new SetupMenuSelect("Update", RST_NONE, action_check_updates, &software_update);
        upd->setHelp("Check xcvario.com through the tested access point, or upload a binary using the embedded webserver.");
        top->addEntry(upd); // ENTRY_UPDATE
    }
    update_ota_menu(top);
}


void free_ota_menu()
{
    if ( wifi_scan_results ) {
        delete[] wifi_scan_results;
        wifi_scan_results = nullptr;
    }
}
