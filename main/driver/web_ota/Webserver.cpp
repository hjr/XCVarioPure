
#include "Webserver.h"
#include "coredump_to_server.h"
#include "setup/SetupCommon.h"
#include "driver/nvs/FlightBook.h"
#include "math/Units.h"
#include "setup/primitive/MenuEntry.h"
#include "comm/DeviceMgr.h"
#include "protocol/NMEA.h"
#include "version.h"
#include "logdef.h"

#include <ft_log.h>

#include <esp_ota_ops.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <new>
#include <ctime>

cWebserver* cWebserver::m_instance = nullptr;

// file assets
extern const uint8_t index_html_gz_start[]          asm("_binary_index_html_gz_start");
extern const uint8_t index_html_gz_end[]            asm("_binary_index_html_gz_end");
extern const uint8_t milligram_min_css_gz_start[]   asm("_binary_milligram_min_css_gz_start");
extern const uint8_t milligram_min_css_gz_end[]     asm("_binary_milligram_min_css_gz_end");

// http handlers
static esp_err_t GET_index_html_handler(httpd_req_t *req);
static esp_err_t GET_milligram_min_css_handler(httpd_req_t *req);
static esp_err_t GET_favicon_handler(httpd_req_t *req);
static esp_err_t GET_status_json_handler(httpd_req_t *req);
static esp_err_t POST_update_handler(httpd_req_t *req);
static esp_err_t GET_backup_handler(httpd_req_t *req);
static esp_err_t POST_restore_handler(httpd_req_t *req);
static esp_err_t DELETE_reset_handler(httpd_req_t *req);
static esp_err_t GET_coredump_handler(httpd_req_t *req);
static esp_err_t GET_flightlog_handler(httpd_req_t *req);

const httpd_uri_t GET_index_html = {
	.uri = "/",
	.method = HTTP_GET,
	.handler = GET_index_html_handler,
	.user_ctx = NULL
};

const httpd_uri_t GET_milligram_min_css = {
	.uri = "/milligram.min.css",
	.method = HTTP_GET,
	.handler = GET_milligram_min_css_handler,
	.user_ctx = NULL
};

const httpd_uri_t GET_favicon_uri = {
    .uri       = "/favicon.ico",
    .method    = HTTP_GET,
    .handler   = GET_favicon_handler,
    .user_ctx  = NULL
};

const httpd_uri_t GET_stats_json = {
	.uri = "/status.json",
	.method = HTTP_GET,
	.handler = GET_status_json_handler,
	.user_ctx = NULL
};

const httpd_uri_t POST_update = {
	.uri = "/update",
	.method = HTTP_POST,
	.handler = POST_update_handler,
	.user_ctx = NULL
};

const httpd_uri_t GET_backup = {
	.uri = "/backup",
	.method = HTTP_GET,
	.handler = GET_backup_handler,
	.user_ctx = NULL
};

const httpd_uri_t POST_restore = {
	.uri = "/restore",
	.method = HTTP_POST,
	.handler = POST_restore_handler,
	.user_ctx = NULL
};

const httpd_uri_t DELETE_reset = {
	.uri = "/reset",
	.method = HTTP_DELETE,
	.handler = DELETE_reset_handler,
	.user_ctx = NULL
};

const httpd_uri_t GET_coredump = {
	.uri = "/coredump",
	.method = HTTP_GET,
	.handler = GET_coredump_handler,
	.user_ctx = NULL
};

const httpd_uri_t GET_flightlog = {
	.uri = "/flightlog",
	.method = HTTP_GET,
	.handler = GET_flightlog_handler,
	.user_ctx = NULL
};

cWebserver& cWebserver::getInstance()
{
    if(m_instance == nullptr)
    {
        m_instance = new cWebserver();
    }
    return *m_instance;
}

void cWebserver::destroy()
{
    if(m_instance != nullptr)
    {
        delete m_instance;
        m_instance = nullptr;
    }
}

void cWebserver::start()
{
    if(m_httpHandle != nullptr)
    {
        // Webserver already active - return
        return;
    }

    ESP_LOGW(FNAME, "heap: %u", (unsigned int)esp_get_free_heap_size());

	httpd_config_t config = HTTPD_DEFAULT_CONFIG();
		
	// Lets bump up the stack size (default was 4096)
	config.stack_size = 8192;
	config.max_uri_handlers = 12;
	
	// Start the httpd server
	ESP_LOGI(FNAME, "Starting http server on port: '%d'", config.server_port);

	if (httpd_start(&m_httpHandle, &config) == ESP_OK) 
	{
		// Set URI handlers
		ESP_LOGI(FNAME, "Registering URI handlers");
		httpd_register_uri_handler(m_httpHandle, &GET_index_html);
		httpd_register_uri_handler(m_httpHandle, &GET_milligram_min_css);
        httpd_register_uri_handler(m_httpHandle, &GET_favicon_uri);
		httpd_register_uri_handler(m_httpHandle, &GET_stats_json);
		httpd_register_uri_handler(m_httpHandle, &POST_update);
		httpd_register_uri_handler(m_httpHandle, &GET_backup);
		httpd_register_uri_handler(m_httpHandle, &POST_restore);
		httpd_register_uri_handler(m_httpHandle, &DELETE_reset);
	    httpd_register_uri_handler(m_httpHandle, &GET_coredump);
		httpd_register_uri_handler(m_httpHandle, &GET_flightlog);
		ft::registerHttp(m_httpHandle); // factory test report
	}
    else
    {
	    ESP_LOGE(FNAME, "Error starting http server!");
    }
}

void cWebserver::stop()
{
    httpd_stop(m_httpHandle);
    m_httpHandle = nullptr;
}

/**
 * @brief HTTP Handlers
 * 
 */

// GET /index.html
esp_err_t GET_index_html_handler(httpd_req_t* req) {
    ESP_LOGI(FNAME, "index.html Requested");

    httpd_resp_set_type(req, "text/html");

    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_send(req, (const char*)index_html_gz_start, index_html_gz_end - index_html_gz_start);

    return ESP_OK;
}

// GET /milligram.min.css
esp_err_t GET_milligram_min_css_handler(httpd_req_t *req)
{
	ESP_LOGI(FNAME, "milligram.min.css Requested");

	httpd_resp_set_type(req, "text/css");

    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
	httpd_resp_send(req, (const char *)milligram_min_css_gz_start, milligram_min_css_gz_end - milligram_min_css_gz_start);

	return ESP_OK;
}

esp_err_t GET_favicon_handler(httpd_req_t *req)
{
    // SVG icon code as string
    const char* favicon_svg = "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 100 100'> <circle cx='50' cy='50' r='48' fill='#0000FF'/> <text x='50' y='45' font-family='Arial, sans-serif' font-size='48' fill='white' text-anchor='middle' font-weight='bold'>X C</text> <text x='50' y='80' font-family='Arial, sans-serif' font-size='32' fill='white' text-anchor='middle' font-weight='bold'>Vario</text></svg>";

    httpd_resp_set_type(req, "image/svg+xml");
    
    return httpd_resp_send(req, favicon_svg, HTTPD_RESP_USE_STRLEN);
}

// GET /status.json
esp_err_t GET_status_json_handler(httpd_req_t *req)
{
  	ESP_LOGI(FNAME, "status.json Requested");

	char jsonBuffer[256];
    const char json[] = R"({"compile_time":"%s","compile_date":"%s","program_version":"%s","ota_status":"%d","coredump_available":"%d","ft_log":"%d"})";
	snprintf(jsonBuffer, sizeof(jsonBuffer), json, __TIME__, __DATE__, FW_VERSION, 0, coredump_available(), ft::present());

	httpd_resp_set_type(req, "application/json ");
	httpd_resp_send(req, jsonBuffer, strlen(jsonBuffer));

	return ESP_OK;
}

bool otaStarted = false;
char *otaBuffer = nullptr;
const esp_partition_t *otaUpdatePartition;
esp_ota_handle_t otaHandle = {0};
size_t otaSize = 0;
size_t otaReceived = 0;

// Receive .Bin file
esp_err_t POST_update_handler(httpd_req_t *req)
{
	constexpr size_t OTA_BUFF_SIZE = 2 * 1024;
	static int updateTarget = 0; // 1  - sensor; 2 - CanMag
	static NmeaPrtcl *magsensp = nullptr;
	static int otaSent = 0;
	static int otaChunkNr = 0;

	size_t content_length = req->content_len;
	int content_received = 0;
	int recv_len;

	if (content_length < 1)
	{
		return ESP_OK;
	}

	// Received first chunk - start OTA procedure
	if (!otaStarted)
	{
		otaStarted = true;
		if (!otaBuffer)
		{
			otaBuffer = (char *)malloc(OTA_BUFF_SIZE);
		}

		// Get total OTA file size
		size_t buf_len = httpd_req_get_hdr_value_len(req, "X-OTA-SIZE") + 1;
		if (buf_len > 1)
		{
			char otaSizeBuffer[32];
			if (httpd_req_get_hdr_value_str(req, "X-OTA-SIZE", otaSizeBuffer, sizeof(otaSizeBuffer)) == ESP_OK)
			{
				otaSize = atoi(otaSizeBuffer);
				ESP_LOGI(FNAME, "Found header => X-OTA-SIZE: %s", otaSizeBuffer);
			}
		}
		ESP_LOGI(FNAME, "Update Request Header");
		ESP_LOG_BUFFER_HEX(FNAME, req->handle, std::min(size_t(100), content_length));

		otaUpdatePartition = esp_ota_get_next_update_partition(NULL);
	}

	do
	{
		// Read the ota data
		if ((recv_len = httpd_req_recv(req, otaBuffer, std::min(content_length, OTA_BUFF_SIZE))) < 0)
		{
			if (recv_len == HTTPD_SOCK_ERR_TIMEOUT)
			{
				ESP_LOGW(FNAME, "Socket Timeout");
				/* Retry receiving if timeout occurred */
				continue;
			}
			ESP_LOGE(FNAME, "OTA Other Error %d", recv_len);
			return ESP_FAIL;
		}
		if (otaReceived == 0)
		{
			ESP_LOGI(FNAME, "First 100 bytes");
			ESP_LOG_BUFFER_HEX(FNAME, otaBuffer, std::min(100, recv_len));
			updateTarget = 0; // reset target
			if (strncmp(&otaBuffer[0x50], "sensor", 6) == 0 
				|| strncmp(&otaBuffer[0x50], "xcvario_pure", 12) == 0) {
				ESP_LOGI(FNAME, "Recognized a sensor update.");
				updateTarget = 1;
				if (ESP_OK != esp_ota_begin(otaUpdatePartition, otaSize, &otaHandle))
				{
					ESP_LOGE(FNAME, "Error With OTA Begin, Cancelling OTA");
					return ESP_FAIL;
				}
				else
				{
					ESP_LOGI(FNAME, "Writing to partition subtype %d at offset 0x%x", otaUpdatePartition->subtype, (unsigned int)otaUpdatePartition->address);
				}
			}
			else if (strncmp(&otaBuffer[0x50], "CanMagSens", 10) == 0)
			{
				ESP_LOGI(FNAME, "Recognized a CanMagSens update.");
				Device *mag = DEVMAN->getDevice(MAGSENS_DEV);
				if ( mag ) {
					ESP_LOGI(FNAME, "CANMAG is there.");
					magsensp = static_cast<NmeaPrtcl*>(mag->getProtocol(MAGSENS_P));
					ESP_LOGI(FNAME, "CANMAG_P is %p", magsensp);
					if ( magsensp && magsensp->killStream() ) {
						ESP_LOGI(FNAME, "Mag stream killed.");
						magsensp->prepareUpdate(otaSize, OTA_BUFF_SIZE);
						updateTarget = 2;
						otaSent = 0;
						otaChunkNr = 1;
						vTaskDelay(pdMS_TO_TICKS(5));
					}
				}
			}
		}

		if (updateTarget == 1)
		{
			// Flash OTA data
			esp_ota_write(otaHandle, otaBuffer, recv_len);
		}
		else if (updateTarget == 2)
		{
			// Check on confirmations to slow down the wifi stream
			if ( otaSent > (otaChunkNr*OTA_BUFF_SIZE) ) {
				int tmp = magsensp->waitConfirmation();
				if ( tmp != otaChunkNr ) {
					updateTarget = 0; // abort
					ESP_LOGI(FNAME, "no confirmation %d", tmp);
				}
				otaChunkNr = (otaReceived/OTA_BUFF_SIZE) + 1;
			}
			// Send OTA data to MagSens
			ESP_LOGI(FNAME, "Send %db", recv_len);
			magsensp->firmwarePacket(otaBuffer, recv_len);
			otaSent += recv_len;
		}
		content_received += recv_len;
		otaReceived += recv_len;
	} while (recv_len > 0 && content_received < content_length);

	Webserver.setOtaProgress((otaReceived * 100.0f) / otaSize);
	ESP_LOGI(FNAME, "Received %d / %d (%.02f)", otaReceived, otaSize, (otaReceived * 100.0) / otaSize);

	if (otaReceived >= otaSize)
	{
		free(otaBuffer);
		otaBuffer = nullptr;
		otaStarted = false;
		otaReceived = 0;
		// End response
		httpd_resp_set_type(req, "application/json");
		httpd_resp_send(req, "OK", strlen("OK"));

		if (updateTarget == 1)
		{
			if (esp_ota_end(otaHandle) == ESP_OK)
			{
				otaHandle = 0;
				// Lets update the partition
				if (esp_ota_set_boot_partition(otaUpdatePartition) == ESP_OK)
				{
					[[maybe_unused]]const esp_partition_t *boot_partition = esp_ota_get_boot_partition();

					ESP_LOGI(FNAME, "Next boot partition subtype %d at offset 0x%x", boot_partition->subtype, (unsigned int)boot_partition->address);
					ESP_LOGI(FNAME, "Rebooting in 3 seconds...");

					Webserver.setOtaStatus(otaStatus::DONE);
				}
				else
				{
					ESP_LOGE(FNAME, "\r\n\r\n !!! Flashed Error !!!\r\n");
				}
			}
		}
		else if (updateTarget == 2)
		{
			ESP_LOGI(FNAME, "Finished Mag Update");
			vTaskDelay(20000 / portTICK_PERIOD_MS);
			Webserver.setOtaStatus(otaStatus::DONE);
		}
		else
		{
			ESP_LOGE(FNAME, "\r\n\r\n !!! OTA End Error !!!\r\n");
		}
		updateTarget = 0;
	}
	else
	{
		httpd_resp_send(req, NULL, 0);
	}

	return ESP_OK;
}

esp_err_t GET_backup_handler(httpd_req_t *req)
{
	ESP_LOGI(FNAME, "Backup Requested");

	httpd_resp_set_type(req, "text/html");
    SetupCommon::sendConfigChanges(req);
	return ESP_OK;
}

static esp_err_t POST_restore_handler(httpd_req_t *req)
{
	const size_t max_len = 8192;
	ESP_LOGI(FNAME, "Restore Requested %d", req->content_len );
	char *buff = (char*)malloc(max_len);
	int recv_len;
	if ((recv_len = httpd_req_recv(req, buff, std::min(req->content_len, max_len ))) < 0){
		return ESP_FAIL;
	}
    ESP_LOGI(FNAME, "Len %d", recv_len );
	httpd_resp_set_type(req, "text/html");
	buff[recv_len] = '\0';
	int items = SetupCommon::restoreConfigChanges( recv_len, buff );
	if( *SetupCommon::restoreNote() ){
		char res[120];
		snprintf(res, sizeof(res), "%s; %d other config items restored", SetupCommon::restoreNote(), items);
		httpd_resp_send(req, res, strlen(res));
	}
	else if( items ){
		char res[80];
		sprintf(res,"%d config items restored successfully", items );
		ESP_LOGI(FNAME, "Config Items %d, strlen: %d", items, strlen(res) );
		httpd_resp_send(req, res, strlen(res) );
	}
	else{
		char res[40] = "Config file format error!";
		ESP_LOGI(FNAME, "%s strlen: %d", res, strlen(res) );
		httpd_resp_send(req,res, strlen(res) );
	}

    free(buff);
	return ESP_OK;
}

// The flight book as CSV, times in UTC: each flight, the oldest first, followed by its overload events, then the
// events without a flight in the book. Date and times stay empty without a GNSS time.
static void utcText(uint32_t utc, char *date, char *time, size_t len)
{
	const time_t t = utc;
	struct tm tm;
	gmtime_r(&t, &tm);
	snprintf(date, len, "%04d-%02d-%02d", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday);
	snprintf(time, len, "%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
}

static void sendEvent(httpd_req_t *req, const OverloadEvent &e, int nr, const FlightRecord *f)
{
	char date[40] = "", time[48] = "", after[16] = "", line[200];
	if ( ! (e.flags & OverloadEvent::TIME_UNKNOWN) ) {
		utcText(e.start_utc, date, time, sizeof(date));
		const size_t l = strlen(time);
		snprintf(time + l, sizeof(time) - l, ".%d", e.start_ds);
		if ( f && ! (f->flags & FlightRecord::TIME_UNKNOWN) ) {
			snprintf(after, sizeof(after), "%ld", (long)e.start_utc - (long)f->takeoff_utc);
		}
	}
	snprintf(line, sizeof(line), "%s,,,,,,,,%d,%s,%s,%lu,%.2f,%.0f,%s\n", f ? "" : date, nr, time, after,
		(unsigned long)e.duration_ms, e.g_peak_cg / 100.f, Units::mps_to_kmh(e.ias_peak_dms / 10.f),
		(e.flags & OverloadEvent::VNE) ? "VNE" : "G");
	httpd_resp_send_chunk(req, line, HTTPD_RESP_USE_STRLEN);
}

esp_err_t GET_flightlog_handler(httpd_req_t *req)
{
	httpd_resp_set_type(req, "text/csv");
	char line[200];
	snprintf(line, sizeof(line), "date,takeoff_utc,landing_utc,duration,events,g_max,g_min,tas_max_kmh,"
		"event,event_start_utc,after_takeoff_s,event_duration_ms,g_peak,ias_peak_kmh,kind\n");
	httpd_resp_send_chunk(req, line, HTTPD_RESP_USE_STRLEN);
	const int ne = flightBook.eventCount();
	OverloadEvent *ev = ne ? new (std::nothrow) OverloadEvent[ne] : nullptr;
	int n_ev = 0;
	for (int i = ne - 1; ev && i >= 0; i--) {
		if ( flightBook.readEvent(i, ev[n_ev]) ) {
			n_ev++;
		}
	}
	bool *sent = n_ev ? new (std::nothrow) bool[n_ev]() : nullptr;
	int nr = 0;
	FlightRecord r;
	for (int i = flightBook.count() - 1; i >= 0; i--) {
		if ( ! flightBook.read(i, r) ) {
			continue;
		}
		char date[40] = "", t0[40] = "", t1[40] = "", d1[40];
		if ( ! (r.flags & FlightRecord::TIME_UNKNOWN) ) {
			utcText(r.takeoff_utc, date, t0, sizeof(date));
			utcText(r.takeoff_utc + r.duration_s, d1, t1, sizeof(d1));
		}
		snprintf(line, sizeof(line), "%s,%s,%s,%d:%02d:%02d,%d,%.2f,%.2f,%.0f,,,,,,,%s\n", date, t0, t1,
			r.duration_s / 3600, r.duration_s / 60 % 60, r.duration_s % 60, r.events, r.g_max_cg / 100.f,
			r.g_min_cg / 100.f, Units::mps_to_kmh(r.tas_max_dms / 10.f),
			(r.flags & FlightRecord::FACTORY_RESET) ? "factory reset" : "");
		httpd_resp_send_chunk(req, line, HTTPD_RESP_USE_STRLEN);
		for (int k = 0; sent && k < n_ev; k++) {
			if ( ev[k].flight_seq != 0 && ev[k].flight_seq == r.seq ) {
				sendEvent(req, ev[k], ++nr, &r);
				sent[k] = true;
			}
		}
	}
	for (int k = 0; k < n_ev; k++) {
		if ( ! sent || ! sent[k] ) {
			sendEvent(req, ev[k], ++nr, nullptr);
		}
	}
	delete[] sent;
	delete[] ev;
	return httpd_resp_send_chunk(req, nullptr, 0);
}

esp_err_t DELETE_reset_handler(httpd_req_t *req)
{
    ESP_LOGI(FNAME, "Clear Settings Requested");

	httpd_resp_set_type(req, "text/html");
	httpd_resp_send(req, "Okay", 5 );
	SetupCommon::factoryReset(FACTORY_RST);
	MenuEntry::reBoot(3);

	return ESP_OK;
}

static esp_err_t _coredump_to_server_begin_cb_OTA(void * priv)
{
	char ver[128];
	sprintf( ver, "Software Version: %s\r\n", FW_VERSION );
	httpd_resp_send_chunk((httpd_req*)priv, ver, strlen( ver ) );
	const char *head="================= CORE DUMP START =================\r\n";
	httpd_resp_send_chunk((httpd_req*)priv, head, strlen( head ) );
    return ESP_OK;
}

static esp_err_t _coredump_to_server_end_cb_OTA(void * priv)
{
	const char *end="================= CORE DUMP END =================\r\n";
	httpd_resp_send_chunk((httpd_req*)priv, end, strlen( end ) );
	httpd_resp_send_chunk((httpd_req*)priv, end, 0 );
	return ESP_OK;
}

static esp_err_t _coredump_to_server_write_cb_OTA(void * priv, char const * const str)
{
	ESP_LOGI("OTA", "coredump_to_server_write_cb, size %d bytes; %s", strlen( str ), str );
	httpd_resp_send_chunk((httpd_req*)priv, str, strlen( str ) );
	httpd_resp_send_chunk((httpd_req*)priv, "\r\n", 2 );
	vTaskDelay(50 / portTICK_PERIOD_MS);
    return ESP_OK;
}

static void send_coredump( httpd_req *req ) {
	 coredump_to_server_config_t coredump_cfg = {
	        .start = _coredump_to_server_begin_cb_OTA,
	        .end = _coredump_to_server_end_cb_OTA,
	        .write = _coredump_to_server_write_cb_OTA,
	        .priv = req,
	    };
	 ESP_LOGI("OTA", "priv %08x", (unsigned int)req );
	 if( coredump_to_server(&coredump_cfg) != ESP_OK ){ // Dump to Webserver
		 httpd_resp_send(req, "", 0 );
	 }
}

esp_err_t GET_coredump_handler(httpd_req_t *req)
{
    ESP_LOGI(FNAME, "Get Core File Requested");

	httpd_resp_set_type(req, "text/html");
	send_coredump( req );

	clear_coredump();
	return ESP_OK;
}
