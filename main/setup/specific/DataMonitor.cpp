#include "DataMonitor.h"

#include "comm/DeviceMgr.h"
#include "setup/primitive/SetupAction.h"
#include "setup/SetupNG.h"
#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "logdefnone.h"

#include <mutex>

constexpr int SCROLL_TOP = 20;

DataMonitor *DM = nullptr;

DataMonitor::DataMonitor() : MenuEntry(""),
    LINE_WIDTH(Lcd.width()),
    SCROLL_BOTTOM(Lcd.height())
{
    DM = this;
}

void DataMonitor::start(SetupAction *p, ItfTarget ch)
{
    ESP_LOGI(FNAME, "start %x (i%dp%d)", unsigned(ch.raw), ch.iid, ch.port);
    attach();
    _parent = p->getParent();
    tx_total = 0;
    rx_total = 0;
    channel = ch;
    bin_mode = false;
    Lcd.setColor(COLOR_BLACK);
    Lcd.fillRect(0, 0, LINE_WIDTH, SCROLL_BOTTOM);
    Lcd.setColor(COLOR_WHITE);
    Lcd.setFont(Font::Sans17);
    paused = false;
    header();
    if (display_orientation.get() == DISPLAY_TOPDOWN) {
        Lcd.panel().setScrollMargins(0, SCROLL_TOP);
    } else {
        Lcd.panel().setScrollMargins(SCROLL_TOP, 0);
    }
    map_pos = SCROLL_TOP;
    paused = false;  // will resume with press()
    DEVMAN->startMonitoring(channel);
    ESP_LOGI(FNAME, "started");
}

void DataMonitor::monitorString(e_dir_t dir, bool binary, const char *str, int len)
{
    ESP_LOGI(FNAME, "dir %d, len %d", (int)dir, len);
    bin_mode = binary;
    if (paused) {
        // ESP_LOGI(FNAME,"not active, return started:%d paused:%d", mon_started, paused );
        header(len, dir);
        return;
    }
    printString(dir, str, len);
}

void DataMonitor::press(){
	ESP_LOGI(FNAME,"press paused: %d", paused );
	paused = ! paused;
}

void DataMonitor::longPress() {
    ESP_LOGI(FNAME, "stop");
    paused = true;                   // stop scrolled output
    DEVMAN->stopMonitoring();        // stop the feed
    // sync with the display to ensure all scroll operations are completed before resetting
    std::lock_guard<SemaphoreMutex> lock(_mutex);
    Lcd.panel().scrollTo(0);     // then reset scroll lines
    Lcd.panel().setScrollMargins(0, 0);
    DM = nullptr;
    exit();  // pop back to the activating action parent menu
    delete this;
}

////////////////////////////////
// helper functions
////////////////////////////////
int DataMonitor::maxChar( const char *str, int pos, int len ) {
    int N = 0;
    int i = 0;
    char s[4] = {0};
    while (N <= LINE_WIDTH && (i + pos) < len) {
        if (bin_mode) {
            sprintf(s, "%02x ", str[i + pos]);
        } else {
            s[0] = str[i + pos];
        }
        N += Lcd.textWidth(s);
        if (N < (LINE_WIDTH - 20) && (i + pos) < len) {
            i++;
        } else {
            break;
        }
    }
    return i;
}

void DataMonitor::header( int len, e_dir_t dir )
{
    if (dir == DIR_RX) {
        rx_total += len;
    } else {
        tx_total += len;
    }
    // ESP_LOGI(FNAME,"header() %d %d %d ", len, rx_total, tx_total );
    char what[10];
    strncpy(what, DeviceManager::getItfName(channel.iid).data(), 10);
    what[3] = '\0';  // cut after first three chars
    if (channel.port > 0) {
        sprintf(what + 1, "%d", channel.port);
    }
    const char* b;
    if (bin_mode)
        b = "B-";
    else
        b = "";
    Lcd.setColor(COLOR_WHITE);
    Lcd.setFont(Font::Sans17);
    Lcd.printText(0, SCROLL_TOP, "%s%s: RX:%d TX:%d %s  ", b, what, rx_total, tx_total, paused ? "hold" : "bytes");
}

void DataMonitor::printString(e_dir_t dir, const char *str, int len ) {
    // ESP_LOGI(FNAME,"DM ch:%x dir:%d len:%d data:%s", (unsigned)ch.raw, dir, len, str );

    std::unique_lock<SemaphoreMutex> lock(_mutex, std::try_to_lock);
    if (!lock.owns_lock()) {
        return;
    }

    const int16_t scroll_lines = 20;
    const int16_t clear_lines = (display_orientation.get() == DISPLAY_NINETY) ? 2 * scroll_lines : scroll_lines;
    char dirsym = 0;
    if (dir == DIR_RX) {
        dirsym = '>';
    } else {
        dirsym = '<';
    }
    Lcd.setColor(COLOR_WHITE);
    header(len, dir);

    int hunklen = 0;
    int pos = 0;
    do {
        // ESP_LOGI(FNAME,"DM 1 len: %d pos: %d", len, pos );
        hunklen = maxChar(str, pos, len);
        if (hunklen) {
            char hunk[64] = {0};
            memcpy((void*)hunk, (void*)(str + pos), hunklen);
            // ESP_LOGI(FNAME,"DM 2 hunklen: %d pos: %d  h:%s", hunklen, pos, hunk );
            Lcd.setColor(COLOR_BLACK);
            Lcd.fillRect(0, map_pos, LINE_WIDTH, clear_lines);
            Lcd.setColor(COLOR_WHITE);
            Lcd.setFont(Font::Sans17);
            char txt[256];
            int hpos = 0;
            if (bin_mode) {  // format data as readable text
                hpos += sprintf(txt, "%c ", dirsym);
                for (int i = 0; i < hunklen && hpos < 95; i++) {
                    hpos += sprintf(txt + hpos, "%02x ", hunk[i]);
                }
                txt[hpos] = 0;  // zero terminate string
                Lcd.drawText(0, map_pos + scroll_lines, txt);
                ESP_LOGI(FNAME, "DM binary ch:%d dir:%d string:%s", (int)channel.raw, dir, txt);
            } else {
                hpos += sprintf(txt, "%c ", dirsym);
                hpos += sprintf(txt + hpos, "%s", hunk);
                txt[hpos] = 0;
                Lcd.drawText(0, map_pos + scroll_lines, txt);
                // ESP_LOGI(FNAME,"DM ascii ch:%d dir:%d data:%s", ch, dir, txt );
            }
            pos += hunklen;
            // ESP_LOGI(FNAME,"DM 3 pos: %d", pos );
            scroll(scroll_lines);
        }
    } while (hunklen);
}

void DataMonitor::scroll(int scroll) {
    map_pos += scroll;
    if (map_pos >= SCROLL_BOTTOM) {
        map_pos = scroll;
    }
    Lcd.panel().scrollTo(map_pos);  // set frame origin fixme
}
