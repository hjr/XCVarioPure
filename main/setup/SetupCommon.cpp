/*
 * Setup.cpp
 *
 *  Created on: Dec 23, 2017
 *      Author: iltis
 */

#include "setup/SetupCommon.h"

#include "setup/SetupNG.h"
#include "setup/AcroEnvelope.h"
#include "driver/nvs/ESP32NVS.h"
#include "driver/nvs/FlightBook.h"
#include "sensor.h"
#include "comm/DeviceMgr.h"
#include "comm/CanBus.h"
#include "comm/WifiApSta.h"
#include "protocol/nmea/XCVSyncMsg.h"
#include "logdefnone.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_system.h>
#include <esp_http_server.h>
#include <miniz.h>
#include <esp_mac.h>

#include <cstdio>
#include <string>

char SetupCommon::_ID[18] = { 0 };
char SetupCommon::default_id[6] = { 0 };
std::vector<SetupCommon *> SetupCommon::instances;
XCVSyncMsg *SetupCommon::syncProto = nullptr;


SetupCommon::SetupCommon(const char *k) :
	_key(k)
{
	instances.push_back( this );  // add into vector of setup vars
}

SetupCommon::~SetupCommon() {
	for (auto it = instances.begin(); it != instances.end(); ++it) {
		if ( *it == this ) {
			instances.erase(it);
			break;
		}
	}
}

bool SetupCommon::init()
{
	if( flags._volatile != PERSISTENT ){
		// ESP_LOGI(FNAME,"NVS volatile set default");
		setDefault();
		setInvalid(); // volatile black board items need a proper init, so mark them as invalid until set
		return true;
	}
	size_t nvs_size;
	bool ret = NVS.getBlob(_key.data(), nullptr, &nvs_size);
	if ( !ret ){
		ESP_LOGE(FNAME, "%s: NVS nvs_blob_exists error", _key.data() );
		setDefault(); // set to default
		// setDirty();
	}
	else {
		// ESP_LOGI(FNAME,"NVS %s size: %d", _key.data(), required_size );
		if( nvs_size > getSize() ) {
			ESP_LOGE(FNAME,"NVS error: size too big: %d > %d", nvs_size , getSize() );
			erase();
			// setDefault();
			ret = false;
		}
		else {
			// ESP_LOGI(FNAME,"NVS size okay");
			ret = NVS.getBlob(_key.data(), getPtr(), &nvs_size);

			if ( !ret || !inLimits() ){
				ESP_LOGE(FNAME, "NVS nvs_get_blob error");
				// erase();
				setDefault();
				// setDirty();
			}
			else {
				flags._valid = true;
				ESP_LOGD(FNAME,"NVS key %s(%c) len: %d (expected: %d) - %s", _key.data(), typeName(), nvs_size, getSize(), getValueAsStr().c_str());
			}
		}
	}
	return ret;
}

bool SetupCommon::erase() {
    if (flags._volatile != PERSISTENT) {
        return true;
    }
    if (NVS.erase(_key.data())) {
        // ESP_LOGI(FNAME,"NVS erased key  %s", _key.data());
        setDefault();
        return true;
    }
    return false;
}

// do the set blob that actually does not write to the flash either
bool SetupCommon::write()
{
	// ESP_LOGI(FNAME,"NVS write(): ");
	ESP_LOGI(FNAME,"NVS set blob(key:%s, val: %s, len:%d )", _key.data(), getValueAsStr().c_str(), getSize() );
	return NVS.setBlob( _key.data(), getPtr(), getSize() );
}

bool SetupCommon::exists() const {
	if( flags._volatile != PERSISTENT ) {
		return true;
	}
	size_t size;
	return NVS.getBlob(_key.data(), nullptr, &size);
}

bool SetupCommon::commit() {
	if( flags._volatile != PERSISTENT ){
        return true;
	}
	ESP_LOGI(FNAME,"NVS commit(): %s ", _key.data());
	write();
	bool ret = NVS.commit();
	if( !ret ) {
		return false;
	}
	flags._dirty = false;
	return true;
}

bool SetupCommon::sync() {
    if (syncProto && ((!syncProto->isMaster() && flags._sync == SYNC_FROM_CLIENT) ||
                      (syncProto->isMaster() && flags._sync == SYNC_FROM_MASTER) || flags._sync == SYNC_BIDIR)) {
        ESP_LOGI(FNAME, "Now sync %s", _key.data());
        syncProto->sendItem(_key.data(), typeName(), getPtr(), getSize());
        return true;
    }
    return false;
}

SetupCommon *SetupCommon::getMember( const char * key ){
	for(int i = 0; i < instances.size(); i++ ) {
		if( std::string(key) == instances[i]->key() ){
			// ESP_LOGI(FNAME,"found key %s", instances[i]->key() );
			return instances[i];
		}
	}
	return nullptr;
}

// at time of connection establishment
bool SetupCommon::syncEntry( int entry ){
    if( entry < instances.size() ) {
        return instances[entry]->sync();
    }
    return false;
}


void SetupCommon::sendConfigChanges(httpd_req *req) {
    ESP_LOGI(FNAME, "sendConfigChanges");
    for (int i = 0; i < instances.size(); i++) {
        if (!instances[i]->isDefault() && !instances[i]->isHidden()) {
            std::string val = instances[i]->getValueAsStr();
            if (!val.empty()) {
                std::string cfg(instances[i]->key());
                cfg += ',' + val + '\n';
                ESP_LOGI(FNAME, "%s,%s", instances[i]->key(), val.c_str());
                httpd_resp_send_chunk(req, cfg.c_str(), cfg.size());
            }
        }
    }
    std::string cfg;
    httpd_resp_send_chunk(req, cfg.c_str(), 0);  // send a zero length message
}


const char *SetupCommon::_restore_note = "";

int SetupCommon::restoreConfigChanges( int len, char *data ){
	ESP_LOGI(FNAME,"restoreConfigChanges len: %d \n %s", len, data );
	int i=0;
	int valid=0;
	AcroEnvelope::Upload acro;
	_restore_note = "";
    char *line = data;
    char *end  = data + len;
	while( line < end ) {
        char *next = static_cast<char*>(memchr(line, '\n', end - line));
        if (!next) {
            next = end;
        }
        const int line_len = next - line;
        if (memmem(line, line_len, "xcvario-", 8) != nullptr) {
			valid++;
			ESP_LOGI(FNAME,"found xcvario-xxx, valid=%d", valid );
		}
        else if( memmem(line, line_len, "text/comma-separated-values", 27) != nullptr ){
			valid++;
			ESP_LOGI(FNAME,"found text/comma-separated-values, valid=%d", valid );
		}
        else if( memmem(line, line_len, "text/csv", 8) != nullptr ){
			valid++;
			ESP_LOGI(FNAME,"found text/csv, valid=%d", valid );
		}
        else if( (line_len > 1) && (valid >= 2) && memmem(line, line_len, ",", 1) != nullptr ){
            ESP_LOGI(FNAME, "%d, len:%d, %.*s\n", i, line_len, line_len, line );
            const char *comma = static_cast<const char*>(memmem(line, line_len, ",", 1));
            std::string key(line, comma - line);
            std::string value(comma + 1, line + line_len - (comma + 1));
            ESP_LOGI(FNAME, "%d %s ", i, key.c_str()  );
            if ( AcroEnvelope::take(acro, key, value) ) {
                line = (next < end) ? next + 1 : end;
                continue;
            }
            if ( AcroEnvelope::restoreBlocked(key) ) {
                ESP_LOGI(FNAME, "%s locked, dropped", key.c_str());
                line = (next < end) ? next + 1 : end;
                continue;
            }
			SetupCommon * item = getMember( key.c_str() );
			if( item ){
				ESP_LOGI(FNAME, ", typename: %c \n", item->typeName()  );
				item->setValueFromStr( value.c_str() );
				item->commit();  // lets do that lazy later
			}else{
                // It might be a special key not listed in the inventory
                if ( key[0] == '_' ) {
                    SetupCommon *tmpitem = nullptr;
                    if ( key[1] == 'I' ) {
                        int val = std::stoi(value);
                        tmpitem = new SetupNG<int>(key.c_str() + 2, val, false, SYNC_NONE, PERSISTENT);
                    } else if ( key[1] == 'X' ) {
                        NVS.erase(key.c_str() + 2);
                    }
                    if ( tmpitem ) {
                        tmpitem->commit();
                        delete tmpitem;
                    }
                }
				ESP_LOGI(FNAME, ", key not there => dropped\n" );
			}
			i++;
		}
        line = (next < end) ? next + 1 : end;
	}
	if ( acro.any() ) {
		_restore_note = AcroEnvelope::apply(acro);
	}
	ESP_LOGI(FNAME,"return %d", i);
	return i;
}

bool SetupCommon::getOldFloat(const char* key, float& val) {
    size_t size;
    if (NVS.getBlob(key, nullptr, &size)) {
        if (size == sizeof(float)) {
            return NVS.getBlob(key, &val, &size);
        } else {
            ESP_LOGE(FNAME, "Old key %s has wrong size %d", key, size);
        }
        return false;
    } else {
        return false;
    }
}
bool SetupCommon::getOldInt(const char* key, int& val) {
    size_t size;
    if (NVS.getBlob(key, nullptr, &size)) {
        if (size == sizeof(int)) {
            return NVS.getBlob(key, &val, &size);
        } else {
            ESP_LOGE(FNAME, "Old key %s has wrong size %d", key, size);
        }
        return false;
    } else {
        return false;
    }
}
bool SetupCommon::eraseEntry( const char * key ) {
    return NVS.erase(key);
}

bool SetupCommon::commitDirty() {
    bool ret = true;
    for (int i = 0; i < instances.size(); i++) {
        if (instances[i]->getDirty())
            ret &= instances[i]->commit();
    }
    return ret;
}

bool SetupCommon::factoryReset(int resetThershold) {
    ESP_LOGI(FNAME, "\n\n******  FACTORY RESET ******");
    if ( resetThershold <= FACTORY_RST ) {
        flightBook.logFactoryReset(); // it clears the aerobatic envelope's token
    }
    for (int i = 0; i < instances.size(); i++) {
        ESP_LOGI(FNAME, "i=%d %s erase", i, instances[i]->key());
        if (instances[i]->getReset() >= resetThershold
            && ! (resetThershold == USER_RST && AcroEnvelope::resetBlocked(instances[i]->key()))) {
            instances[i]->setDefault();
        }
    }

    bool ret = commitDirty();

    if (ret) {
        ESP_LOGI(FNAME, "Factory reset SUCCESS");
    } else {
        ESP_LOGI(FNAME, "Factory reset FAILED!");
    }
    return ret;
}

bool SetupCommon::initSetup()
{
    bool ret = true;

    for (int i = 0; i < instances.size(); i++) {
        if (!instances[i]->init()) {
            ret = false;
            ESP_LOGE(FNAME, "Error init with default NVS: %s", instances[i]->key());
        } else {
            ESP_LOGI(FNAME,"%s,%s %c", instances[i]->key(), instances[i]->getValueAsStr().c_str(), instances[i]->isDefault() ? ' ' : '*' );
        }
    }

    commitDirty();
    return ret;
};


char * SetupCommon::getID()
{
    strncpy(_ID, getFixedID(), 10);
    _ID[10] = '\0';
    size_t len = strlen(_ID);
    strncpy(_ID + len, custom_wireless_id.get().id, 18 - len);
	_ID[15] = '\0';
	return _ID;
}

// String from crc of MAC address to get a unique ID
char* SetupCommon::getDefaultID() {
    uint8_t mac[6];
    unsigned long crc = 0;
    if (esp_efuse_mac_get_default(mac) == ESP_OK) {
        crc = mz_crc32(0L, mac, 6);
    }
    sprintf(default_id, "%04d", int(crc % 10000));
    return default_id;
}

const char * SetupCommon::getFixedID() {
	if( hardwareRevision.get() >= XCVARIO_21 ){
		return SSID_PREFIX;
	}
	else{
		return "iVario-";
	}
}


bool SetupCommon::isMaster()
{
	return xcv_role.get() == MASTER_ROLE;
}

bool SetupCommon::haveWLAN(){
	return DEVMAN->isIntf(WIFI_APSTA);
}

bool SetupCommon::isClient()
{
	return xcv_role.get() == SECOND_ROLE;
}

bool SetupCommon::isWired()
{
	// is the CAN bus in use
	if ( CAN && CAN->getNrDLinks() > 0 ) {
		return true;
	}
	return false;
}


int SetupCommon::numEntries() {
	return instances.size();
}
