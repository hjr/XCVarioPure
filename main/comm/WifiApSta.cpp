/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "WifiApSta.h"
#include "setup/SetupNG.h"
#include "setup/SetupCommon.h"
#include "comm/DataLink.h"
#include "driver/gpio/ESPRotary.h"
#include "test/HeapMark.h"
#include "logdefnone.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/event_groups.h>

#include <lwip/sockets.h>
#include <esp_system.h>
#include <esp_random.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include <esp_event.h>

#include <mutex>
#include <algorithm>

bool netif_initialized = false;

WifiApSta *WIFI = nullptr;


// The XCV access point password
const char* AP_PASSPHARSE = "xcvario-21";
// The XCV access point SSID prefix
const char* SSID_PREFIX = "XCVario-";
// The XCV software update access point SSID
const char* OTA_SSID = "XCVario OTA";

enum WifiEventType : uint8_t {
    NO_EVENT,
    STA_STARTED,
    STA_CONNECTED,
    STA_GOT_IP,
    STA_DISCONNECTED,
    AP_STARTED,
    TERMINATE
};

struct WifiEvent {
    WifiEventType type;
    uint32_t      data;
    constexpr WifiEvent() : type(NO_EVENT), data(0) {}
    constexpr WifiEvent(WifiEventType t, uint32_t d = 0) : type(t), data(d) {}
};

static QueueHandle_t wifi_queue = nullptr;
static void wifi_config_sta(const char* staid, const char* appass);

// Sockt control block
sock_ctrl_t::sock_ctrl_t(int p) : port(p) {
    for (int i = 0; i < MAX_CLIENTS; i++) {
        peers[i] = peer_record();
    }
}

int sock_ctrl_t::create_ap_socket()
{
	struct sockaddr_in serverAddress;
	// Create a socket that we will listen upon.
	int mysock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	if (mysock < 0) {
		ESP_LOGE(FNAME, "socket: %d %s", mysock, strerror(errno));
		return -1;
	}
	int opt = 1;
	setsockopt(mysock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

	// Bind our server socket to a port.
	serverAddress.sin_family = AF_INET;
	serverAddress.sin_addr.s_addr = htonl(INADDR_ANY);
	serverAddress.sin_port = htons(port);

	int rc  = bind(mysock, (struct sockaddr *)&serverAddress, sizeof(serverAddress));
	if (rc < 0) {
		ESP_LOGE(FNAME, "bind: %d %s", rc, strerror(errno));
		return -1;
	}
	ESP_LOGV(FNAME, "bind port: %d", port  );

	// Flag the socket as listening for new connections.
	rc = listen(mysock, 5);
	if (rc < 0) {
		ESP_LOGE(FNAME, "listen: %d %s", rc, strerror(errno));
		return -1;
	}
	int flag = 1; // prepare for short telegram transmission
	setsockopt(mysock, IPPROTO_TCP, TCP_NODELAY, (char *) &flag, sizeof(int));

	sock_hndl = mysock;
	ESP_LOGI(FNAME, "socket %d listen successfully!", mysock);

	return mysock;
}

int sock_ctrl_t::connect_sta_socket(esp_ip4_addr* ip_info) {
    state = SocketState::HAVE_IP;
    _nr_peers = 0;

    // Connect to AP, e.g. XCV master
    peer_record new_rec;
    memset(&new_rec, 0, sizeof(new_rec));  // alles nullen
    new_rec.clientAddress.sin_family      = AF_INET;
    new_rec.clientAddress.sin_port        = htons(port);   // port muss gesetzt sein!
    new_rec.clientAddress.sin_addr.s_addr = ip_info->addr;

    if (sock_hndl >= 0) {
        shutdown(sock_hndl, SHUT_RDWR);
        close(sock_hndl);
        sock_hndl = -1;
    }
    sock_hndl = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (sock_hndl < 0) {
        ESP_LOGE(FNAME, "failed to allocate socket: %s, port %d", strerror(errno), port);
        return -1;
    }
    if (connect(sock_hndl, (struct sockaddr*)&new_rec.clientAddress, sizeof(new_rec.clientAddress)) < 0) {
        ESP_LOGE(FNAME, "socket connect failed: %s, port %d", strerror(errno), port);
        close(sock_hndl);
        sock_hndl = -1;
        return -1;
    }
    // vTaskDelay(pdMS_TO_TICKS(5000)); // that seems to avoid the select errno 22
    int flag = 1;  // prepare for short telegram transmission
    setsockopt(sock_hndl, IPPROTO_TCP, TCP_NODELAY, (char*)&flag, sizeof(int));

    state = SocketState::CONNECTED;
    is_ap = false;
    _nr_peers = 1;
    peers[0] = new_rec;  // sta has just one peer, eg the master XCVario

    ESP_LOGI(FNAME, "socket %d connected successfully!", sock_hndl);
    return sock_hndl;
}

int sock_ctrl_t::nextFreePeer()
{
    if ( _nr_peers < MAX_CLIENTS ) {
        _nr_peers++;
        // return the next free index
        for (int i = 0; i < MAX_CLIENTS; i++) {
            if (peers[i].sock_hndl == -1) {
                return i;
            }
        }
    }
    return -1;
}

void sock_ctrl_t::removePeer(int idx) {
    if (peers[idx].sock_hndl >= 0) {
        shutdown(peers[idx].sock_hndl, SHUT_RDWR);
        close(peers[idx].sock_hndl);
        peers[idx].sock_hndl = -1;
        peers[idx].retries = 0;
        if (_nr_peers > 0) _nr_peers--;
    }
}

void sock_ctrl_t::removeAllPeers() {
    for (int i = 0; i < MAX_CLIENTS; i++) {
        removePeer(i);
    }
    alive = false;  // mark as dead
    _nr_peers = 0;
    state = SocketState::DOWN;
}

void sock_ctrl_t::addPeer(int peer_sock, struct sockaddr_in clientAddress) {
    int idx = nextFreePeer();
    if (idx >= 0) {
        peers[idx].sock_hndl = peer_sock;
        peers[idx].retries = 0;
        peers[idx].clientAddress = clientAddress;
        ESP_LOGI(FNAME, "New client: %d, number of clients: %d", peer_sock, _nr_peers);
    }
    else {
        ESP_LOGW(FNAME, "No free peer slot available for new client on port %d, rejecting connection", port);
        shutdown(peer_sock, SHUT_RDWR);
        close(peer_sock);
    }
}

// Net status helper
void NetState::reset() {
    std::lock_guard<SemaphoreMutex> lock(_m); wifi = WIFI_OFF; nrsock = 0;
}
void NetState::operator++(int) {
    std::lock_guard<SemaphoreMutex> lock(_m); ++nrsock;
}
void NetState::operator--(int) {
    std::lock_guard<SemaphoreMutex> lock(_m); if (nrsock > 0) --nrsock;
}
void NetState::setStaState(StaState s) {
    std::lock_guard<SemaphoreMutex> lock(_m); wifi = s;
}


class WIFI_EVENT_HANDLER
{
public:

	// WiFi Task
	static void socket_server(void *arg)
	{
        WifiApSta* wifi = static_cast<WifiApSta*>(arg);
        NetState& state = wifi->state;
        wifi_queue = xQueueCreate(10, sizeof(WifiEvent));
        WifiEvent evt;
        bool run_server = true;

        while (run_server) {
            // The STA state machine is driven by wifi events
            // wait for wifi events, but only if no sockets are open, otherwise directly go to select
            TickType_t wait_time = (state.isSockOpen() || state.isStaUp()) ? 0 : portMAX_DELAY;
            while (xQueueReceive(wifi_queue, &evt, wait_time) == pdTRUE) {
                ESP_LOGI(FNAME, "Received wifi event: %d", evt.type);
                switch (evt.type) {
                case WifiEventType::STA_STARTED: {
                    state.setStaState(NetState::WIFI_STARTED);

                    sock_ctrl_t* xcvcl = wifi->_socks[4];
                    ESP_LOGI(FNAME, "STA started hndl %d ap%d", xcvcl ? xcvcl->sock_hndl : -2, xcvcl ? xcvcl->is_ap : -2);
                    if (xcvcl && xcvcl->sock_hndl < 0 && !xcvcl->is_ap && ota_ap.get().id[0] != '\0' && xcvcl->sta_is_ok) {
                        wifi_config_sta(ota_ap.get().id, ota_wifi_password(ota_pwd.get().id));
                        ESP_LOGI(FNAME, "STA connect to %s", ota_ap.get().id);
                        esp_err_t err = esp_wifi_connect();
                        if (err != ESP_OK) {
                            ESP_LOGW(FNAME, "STA connect: %s", esp_err_to_name(err));
                        }
                    }
                    break;
                }
                case WifiEventType::STA_CONNECTED: {
                    state.setStaState(NetState::WIFI_CONNECTED);
                    ESP_LOGI(FNAME, "STA connected");
                    break;
                }
                case WifiEventType::STA_GOT_IP: {
                    state.setStaState(NetState::WIFI_GOT_IP);
                    esp_ip4_addr* evt_ip = (esp_ip4_addr*)&evt.data;
                    ESP_LOGI(FNAME, "STA got ip gateway:" IPSTR, IP2STR(evt_ip));

                    // only from here on sockets are allowed
                    sock_ctrl_t* xcvcl = wifi->_socks[4];
                    if (xcvcl && xcvcl->connect_sta_socket(evt_ip) >= 0) {
                        ESP_LOGI(FNAME, "STA socket connected to master XCVario");
                        state.setStaState(NetState::WIFI_STA_UP);
                        wait_time = 0;
                    }

                    break;
                }
                case WifiEventType::STA_DISCONNECTED: {
                    state.setStaState(NetState::WIFI_STARTED);  // bump state back to started

                    ESP_LOGI(FNAME, "STA disconnected, reason=%d", (int)evt.data);
                    sock_ctrl_t* xcvcl = wifi->_socks[4];
                    if (xcvcl) {
                        if (evt.data != WIFI_REASON_BEACON_TIMEOUT) {
                            // fatal, do not try to reconnect, just mark the connection as failed
                            xcvcl->sta_is_ok = false;
                            break;
                        }

                        if (xcvcl->sock_hndl >= 0) {
                            xcvcl->removeAllPeers();
                        }
                        vTaskDelay(pdMS_TO_TICKS(1000));
                        if (!xcvcl->is_ap) {
                            // not fatal, e.g. while a scan or a login test is running
                            esp_err_t err = esp_wifi_connect();
                            if (err != ESP_OK) {
                                ESP_LOGW(FNAME, "STA reconnect: %s", esp_err_to_name(err));
                            }
                        }
                    }
                    break;
                }
                case WifiEventType::AP_STARTED: {
                    ESP_LOGI(FNAME, "AP started");
                    wait_time = 0;
                    break;
                }
                case WifiEventType::TERMINATE: {
                    run_server = false;
                    state.setStaState(NetState::WIFI_OFF);
                    ESP_LOGI(FNAME, "socket_server: received terminate signal");

                    vTaskDelay(pdMS_TO_TICKS(500));
                    esp_wifi_disconnect();
                    vTaskDelay(pdMS_TO_TICKS(500));
                    wait_time = 0;
                    break;
                }
                default:
                    break;
                }
            }

            /////////////////////////////////////////////////////////////////////
            // prepare the fd_set for select
            sock_ctrl_t* config;
            int max_fd = 0;
            fd_set read_fds;
            FD_ZERO(&read_fds);

            // prepare select condition
            for (int n = 0; n < NUM_TCP_PORTS; n++) {
                config = wifi->_socks[n];
                if (config && config->sock_hndl >= 0) {
                    ESP_LOGI(FNAME, "sock server, port: %d, clients: %d", 8880 + n, config->_nr_peers);

                    FD_SET(config->sock_hndl, &read_fds);
                    max_fd = std::max(max_fd, config->sock_hndl);

                    if (config->is_ap) {
                        for (int i = 0; i < MAX_CLIENTS; i++) {
                            peer_record& client_rec = config->peers[i];
                            if (client_rec.sock_hndl >= 0) {
                                FD_SET(client_rec.sock_hndl, &read_fds);
                                max_fd = std::max(max_fd, client_rec.sock_hndl);
                            }
                        }
                    }
                }
            }
            if (max_fd == 0) {
                ESP_LOGW(FNAME, "No sockets to monitor, sleeping for 1s");
                vTaskDelay(pdMS_TO_TICKS(1000));  // No sockets to monitor, sleep for a while
                continue;
            }
            // ESP_LOGI(FNAME, "Waiting for socket activity, max_fd: %d", max_fd);

            //////////////////////////////////////////////////////////////////////
            // block max 1sec to allow controlling of this task, incl. termination
            struct timeval timeout = {.tv_sec = 1, .tv_usec = 0};
            ;
            int select_result = select(max_fd + 1, &read_fds, nullptr, nullptr, &timeout);
            if (select_result <= 0) {
                // Timeout occurred, or an error occurred
                if (select_result < 0 && errno != EINTR) {
                    vTaskDelay(pdMS_TO_TICKS(1000));
                    ESP_LOGW(FNAME, "select result: %d (errno %d)", select_result, errno);
                }
                continue;
            }

            for (int n = 0; n < NUM_TCP_PORTS; n++) {
                if (wifi->_socks[n] == nullptr) {
                    continue;
                }
                config = wifi->_socks[n];
                bool tmp_alive = false;

                if (FD_ISSET(config->sock_hndl, &read_fds)) {
                    ESP_LOGI(FNAME, "FD_ISSET socket: %d num clients %d, port %d", config->sock_hndl, config->_nr_peers, config->port);
                    if (config->is_ap) {
                        // handle incoming connection on the server socket
                        if (config->_nr_peers < MAX_CLIENTS) {
                            struct sockaddr_in clientAddress;
                            socklen_t clientAddressLength = sizeof(clientAddress);
                            int new_client = accept(config->sock_hndl, (struct sockaddr*)&clientAddress, &clientAddressLength);
                            if (new_client >= 0) {
                                int free_peer_idx = config->nextFreePeer();
                                if (free_peer_idx < 0) {
                                    ESP_LOGW(FNAME, "No free peer slot available for new client on port %d, rejecting connection",
                                             config->port);
                                    close(new_client);
                                    continue;
                                }
                                peer_record& new_rec = config->peers[free_peer_idx];
                                new_rec.sock_hndl = new_client;
                                new_rec.retries = 0;
                                new_rec.clientAddress = clientAddress;
                                ESP_LOGI(FNAME, "New client: %d, number of clients: %d", new_client, config->_nr_peers);
                            }
                        } else {
                            ESP_LOGW(FNAME, "Max clients reached for port %d, cannot accept new client", config->port);
                        }
                    } else {
                        // This is a client socket, we can read from it
                        ESP_LOGI(FNAME, "FD_ISSET client socket: %d, port %d", config->sock_hndl, config->port);
                        char r[ProtocolItf::MAX_LEN + 1];
                        ssize_t sizeRead = recv(config->sock_hndl, r, ProtocolItf::MAX_LEN - 1, MSG_DONTWAIT);
                        if (sizeRead > 0) {
                            ESP_LOGI(FNAME, "FD socket recv: connection %d, port %d, read:%d bytes", config->sock_hndl, config->port, sizeRead);
                            tmp_alive = true;
                            DataLink* dltarget = wifi->_dlink.findDL(config->port);
                            if (dltarget) {
                                dltarget->process(r, sizeRead);
                            }
                        } else if (sizeRead <= 0) {
                            // Server closed the connection, or error occurred
                            ESP_LOGI(FNAME, "Client %d error", config->sock_hndl);
                            config->removeAllPeers();
                            WifiEvent disconnect_evt(WifiEventType::STA_DISCONNECTED);
                            xQueueSend(wifi_queue, &disconnect_evt, 0);
                        }
                    }
                }
                if (n == 4) {
                    continue;  // skip the STA socket aöready handled
                }

                for (int i = 0; i < MAX_CLIENTS; i++) {
                    peer_record& client_rec = config->peers[i];
                    if (client_rec.sock_hndl >= 0 && FD_ISSET(client_rec.sock_hndl, &read_fds)) {
                        ESP_LOGI(FNAME, "FD_ISSET socket: connection %d, port %d", client_rec.sock_hndl, config->port);
                        char r[ProtocolItf::MAX_LEN + 1];
                        ssize_t sizeRead = recv(client_rec.sock_hndl, r, ProtocolItf::MAX_LEN - 1, MSG_DONTWAIT);
                        if (sizeRead > 0) {
                            ESP_LOGI(FNAME, "FD socket recv: connection %d, port %d, read:%d bytes", client_rec.sock_hndl, config->port,
                                     sizeRead);
                            tmp_alive = true;
                            DataLink* dltarget = wifi->_dlink.findDL(config->port);
                            if (dltarget) {
                                dltarget->process(r, sizeRead);
                            }
                            client_rec.retries = 0;
                        } else if (sizeRead <= 0) {
                            // Client closed the connection, or error occurred
                            ESP_LOGI(FNAME, "Client %d disconnected", client_rec.sock_hndl);
                            config->removePeer(i);
                            continue;
                        }
                    } else {
                        client_rec.retries++;
                    }
                    if (client_rec.retries > 100) {
                        ESP_LOGW(FNAME, "tcp client %d (port %d) 100retries: %s!", client_rec.sock_hndl, config->port, strerror(errno));
                        // 	close(client_rec.peer);
                        //     client_rec.peer = -1; // mark as disconnected
                        //     config->_nr_peers--; // decrement the number of peers
                        // 	continue; // Skip to the next iteration
                    }
                }
                config->alive = tmp_alive;  // mark as alive if we got some data

                if (uxTaskGetStackHighWaterMark(wifi->socket_server_task_pid) < 128) {
                    ESP_LOGW(FNAME, "Warning wifi task stack low: %d bytes, port %d",
                             uxTaskGetStackHighWaterMark(wifi->socket_server_task_pid), config->port);
                }
            }
        }
        vTaskDelete(NULL);
        wifi->socket_server_task_pid = nullptr;
    }

    static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
        WifiEvent evt;
        if (event_base == WIFI_EVENT) {
            switch (event_id) {
            case WIFI_EVENT_STA_START: {
                evt.type = WifiEventType::STA_STARTED;
                ESP_LOGI(FNAME, "SYSTEM_EVENT_STA_START");
                break;
            }
            case WIFI_EVENT_STA_CONNECTED: {
                evt.type = WifiEventType::STA_CONNECTED;
                ESP_LOGI(FNAME, "STA connected to AP");
                break;
            }
            case WIFI_EVENT_STA_DISCONNECTED: {
                evt.type = WifiEventType::STA_DISCONNECTED;
                evt.data = ((wifi_event_sta_disconnected_t*)event_data)->reason;
                break;
            }
            case WIFI_EVENT_AP_STACONNECTED: {
                [[maybe_unused]] wifi_event_ap_staconnected_t* event = (wifi_event_ap_staconnected_t*)event_data;
                ESP_LOGI(FNAME, "station %x:%x:%x:%x:%x:%x joined, AID=%d", MAC2STR(event->mac), event->aid);
                break;
            }
            case WIFI_EVENT_AP_STADISCONNECTED: {
                [[maybe_unused]] wifi_event_ap_stadisconnected_t* event = (wifi_event_ap_stadisconnected_t*)event_data;
                ESP_LOGI(FNAME, "station %x:%x:%x:%x:%x:%x left, AID=%d", MAC2STR(event->mac), event->aid);
                break;
            }
            default:
                break;
            }
        } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
            evt.type = WifiEventType::STA_GOT_IP;
            ip_event_got_ip_t* event = (ip_event_got_ip_t*)event_data;
            ESP_LOGI(FNAME, "SYSTEM_EVENT_STA_GOT_IP ip:" IPSTR, IP2STR(&event->ip_info.ip));
            evt.data = event->ip_info.gw.addr;  // pass the gateway address as data, that is the XCVario master IP in station mode
        }
        if (wifi_queue && evt.type != NO_EVENT) {  // only send if event is set, otherwise we might block the queue with empty events
            xQueueSend(wifi_queue, &evt, 0);
        }
    }

}; // WIFI_EVENT_HANDLER


WifiApSta::WifiApSta() :
	InterfaceCtrl()
{
	// todo create sockets as needed and for other ports
	for(int i=0; i<NUM_TCP_PORTS; i++) {
		_socks[i] = nullptr;
	}

    // create the one and only task for STA and AP and socket management
    xTaskCreate(&WIFI_EVENT_HANDLER::socket_server, "wifitask", 4096, this, 8, &socket_server_task_pid);
    ESP_LOGI(FNAME, "SocketServerTask started: %p", socket_server_task_pid );
}

WifiApSta *WifiApSta::createWifiApSta()
{
	if ( ! WIFI ) {
		WIFI = new WifiApSta();
	}
	return WIFI;
}

WifiApSta::~WifiApSta()
{
    // fixme still needs work to reliably restart WiFi, 
    // currently no crash, but a disfunctional WiFi after restart.
    
    // stop the server task
    WifiEvent evt(TERMINATE);
    xQueueSend(wifi_queue, &evt, 0);
    int16_t wait_counter = 22;
    do {
        vTaskDelay(pdMS_TO_TICKS(100));
        wait_counter--;
    } while (socket_server_task_pid != nullptr && wait_counter > 0); // wait for the server task to terminate

	for (int i=0; i < NUM_TCP_PORTS; i++) {
		if (_socks[i]) {
			for (int c=0; c < MAX_CLIENTS; c++) {
				peer_record &client_rec = _socks[i]->peers[c];
				if (client_rec.sock_hndl >= 0) {
					shutdown(client_rec.sock_hndl, SHUT_RDWR);
					close(client_rec.sock_hndl);
				}
			}

			// Close the server socket
			shutdown(_socks[i]->sock_hndl, SHUT_RDWR);
			vTaskDelay(pdMS_TO_TICKS(100)); // let the server do the clean up work
			close(_socks[i]->sock_hndl);
			_socks[i] = nullptr;
		}
	}

    if (_wifi_evnt_handler) {
        esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, _wifi_evnt_handler);
        _wifi_evnt_handler = nullptr;
    }
    if (_ip_evnt_handler) {
        esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, _ip_evnt_handler);
        _ip_evnt_handler = nullptr;
    }
    if (_ap_netif) {
        ESP_LOGV(FNAME, "now esp_netif_destroy_default_wifi ap");
        esp_netif_destroy_default_wifi(_ap_netif);
        _ap_netif = nullptr;
    } else if (_sta_netif) {
        ESP_LOGV(FNAME,"now esp_netif_destroy_default_wifi sta");
        esp_netif_destroy_default_wifi(_sta_netif);
        _sta_netif = nullptr;
    }
    esp_wifi_stop();
    esp_wifi_deinit();
}

bool  WifiApSta::isAlive(){
	int ret = 0;
	for ( int i=0; i<NUM_TCP_PORTS; i++ ) {
		if( _socks[i] && _socks[i]->alive ) {
			// ESP_LOGI(FNAME, "WQF: %d is full", 8880+i );
			ret = true;
			break;
		}
	}
	
	return ret;
}

// bool WifiApSta::isConnected(int port) const
// {
// 	if (port >= 8880 && port <= 8884) {
// 		int std::clamp(port - 8880, 0, NUM_TCP_PORTS - 1);
// 		if (_socks[socket_num]) {
// 			return _socks[socket_num]->alive;
// 		}
// 	}
// 	return false;
// }

// bool WifiApSta::scanMaster(int master_xcv_num)
// {
// 	ESP_LOGI(FNAME,"wifi scan");

// 	const int DEFAULT_SCAN_LIST_SIZE = 20;
// 	uint16_t number = DEFAULT_SCAN_LIST_SIZE;
// 	wifi_ap_record_t ap_info[DEFAULT_SCAN_LIST_SIZE];
// 	uint16_t ap_count = 0;
// 	memset(ap_info, 0, sizeof(ap_info));

// 	// search for this AP
// 	char mxcv[14];
//     strcpy(mxcv, SSID_PREFIX);
// 	if( master_xcv_num != 0 ) {
// 		sprintf( mxcv+strlen(mxcv),"%d", master_xcv_num );
// 	}

// 	bool found = false;
// 	while( !found ) {
// 		ESP_ERROR_CHECK(esp_wifi_scan_start(NULL, true));
// 		ESP_ERROR_CHECK(esp_wifi_scan_get_ap_num(&ap_count));
// 		ESP_LOGI(FNAME, "Total APs scanned = %u", ap_count);
// 		if( Rotary->readSwitch() ) {
// 			break;
// 		}
// 		ESP_ERROR_CHECK(esp_wifi_scan_get_ap_records(&number, ap_info));
// 		for (int i = 0; (i < DEFAULT_SCAN_LIST_SIZE) && (i < ap_count); i++) {
// 			ESP_LOGI(FNAME, "SSID \t%s", ap_info[i].ssid);
// 			ESP_LOGI(FNAME, "LEVEL: \t%d SSID: \t%s", ap_info[i].rssi, ap_info[i].ssid);
// 			ESP_LOGI(FNAME, "Hunt for %s", mxcv );
// 			if( strncmp( (char*)ap_info[i].ssid, mxcv, strlen(mxcv) ) == 0 ) {
// 				found = true;
// 				int master_xcvario_scanned;
// 				sscanf((char*)ap_info[i].ssid, "XCVario-%d", &master_xcvario_scanned);
// 				master_xcvario.set(master_xcvario_scanned);
// 				ESP_LOGI(FNAME, "SCAN found master XCVario: %s", (char*)ap_info[i].ssid);
// 				break;
// 			}
// 		}
// 	}
// 	return found;
// }

// Credential test of an internet access point, independent of the master XCVario link
static EventGroupHandle_t s_login_evt = nullptr;
static volatile int s_login_reason = 0;
static int s_login_retries = 0;
constexpr EventBits_t LOGIN_OK = BIT0;
constexpr EventBits_t LOGIN_FAILED = BIT1;
constexpr int LOGIN_MAX_RETRIES = 2;

static void login_event_handler(void*, esp_event_base_t base, int32_t id, void* data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_login_reason = ((wifi_event_sta_disconnected_t*)data)->reason;
        if (s_login_retries++ < LOGIN_MAX_RETRIES) {
            esp_wifi_connect();
        } else {
            xEventGroupSetBits(s_login_evt, LOGIN_FAILED);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_login_evt, LOGIN_OK);
    }
}

bool WifiApSta::testStaLogin(const char* ssid, const char* pwd, int timeout_ms, int& reason)
{
    reason = 0;
    if (!_sta_netif || !ssid || ssid[0] == '\0') {
        return false;
    }
    // drop a running connection attempt with the stored credentials first
    esp_wifi_disconnect();
    vTaskDelay(pdMS_TO_TICKS(300));

    s_login_evt = xEventGroupCreate();
    s_login_reason = 0;
    s_login_retries = 0;
    esp_event_handler_instance_t wifi_h = nullptr, ip_h = nullptr;
    esp_event_handler_instance_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, login_event_handler, nullptr, &wifi_h);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, login_event_handler, nullptr, &ip_h);

    wifi_config_t wc = {};
    strlcpy((char*)wc.sta.ssid, ssid, sizeof(wc.sta.ssid));
    strlcpy((char*)wc.sta.password, pwd ? pwd : "", sizeof(wc.sta.password));
    wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wc.sta.threshold.authmode = (pwd && pwd[0]) ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
    wc.sta.pmf_cfg.capable = true;
    wc.sta.pmf_cfg.required = false;
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    esp_wifi_connect();

    EventBits_t bits = xEventGroupWaitBits(s_login_evt, LOGIN_OK | LOGIN_FAILED, pdFALSE, pdFALSE, pdMS_TO_TICKS(timeout_ms));

    esp_event_handler_instance_unregister(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, wifi_h);
    esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, ip_h);
    esp_wifi_disconnect(); // it was only a test
    vEventGroupDelete(s_login_evt);
    s_login_evt = nullptr;

    if (bits & LOGIN_OK) {
        return true;
    }
    reason = (bits & LOGIN_FAILED) ? s_login_reason : 0;
    return false;
}

bool WifiApSta::isWrongPassword(int reason)
{
    return reason == WIFI_REASON_AUTH_FAIL || reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT
        || reason == WIFI_REASON_HANDSHAKE_TIMEOUT || reason == WIFI_REASON_MIC_FAILURE;
}

const char* WifiApSta::reasonText(int reason)
{
    if ( isWrongPassword(reason) ) {
        return "Wrong password";
    }
    switch (reason) {
    case 0:
        return "Timeout, no answer";
    case WIFI_REASON_NO_AP_FOUND:
        return "Access point not found";
    default:
        return "Login failed";
    }
}

bool WifiApSta::scanAPs(wifi_ap_record_t *ap_info, uint16_t &ap_count, uint16_t max_ap)
{
    ESP_ERROR_CHECK(esp_wifi_scan_start(NULL, true));
    ESP_ERROR_CHECK(esp_wifi_scan_get_ap_num(&ap_count));
    ESP_LOGI(FNAME, "Total APs scanned = %u", ap_count);
    ESP_ERROR_CHECK(esp_wifi_scan_get_ap_records(&max_ap, ap_info));
    return ap_count > 0;
}


///////////////////////////
// the Interface Config API
//
// it's mostly static IP a cfg depending of port
void WifiApSta::ConfigureIntf(int port) {
    // client -- master connection is the only STA connection
    // or for the OTA internet connection, all other ports are AP
    bool isAP = port != 8884;
    if (port >= 8880 && port <= 8884) {
        int pidx = std::clamp(port - 8880, 0, NUM_TCP_PORTS - 1);
        sock_ctrl_t* sock = _socks[pidx]; // particular pointer to socket ctl record for this port
        if (_sta_netif && sock && sock->sock_hndl >= 0) {
            ESP_LOGI(FNAME, "STA already configured, try to reconnect");
            // client_reconnect();
            ESP_ERROR_CHECK(esp_wifi_connect());
            return;  // STA already configured
        }
        if (sock == nullptr) {
            // its a one-way train, we can only create those ATM
            _socks[pidx] = sock = new sock_ctrl_t(port);
            sock->is_ap = isAP;

            initialize_wifi(isAP, MAX_CLIENTS, isAP ? SetupCommon::getID() : nullptr);
            if (isAP) {
                // Create already the socket for this port structure as interface to the server task
                int sock_err = sock->create_ap_socket();
                if (sock_err < 0) {
                    ESP_LOGE(FNAME, "Socket creation port %d FAILED with (%d), wifi config aborted", port, sock_err);
                    return;
                }
                state++;
                WifiEvent evt(AP_STARTED);
                xQueueSend(wifi_queue, &evt, 0);
            }
            ESP_LOGI(FNAME, "Sock creation successful port: %d socket: %d", port, sock->sock_hndl);
        }
    } else if (port == 80) {
        initialize_wifi(true, 2, OTA_SSID); // socket server not needed for the OTA webserver
    } else {
        ESP_LOGE(FNAME, "Invalid cfg: %d, should be between 8880 and 8884, or 80", port);
    }
}

int WifiApSta::Send(const char* msg, int& len, int port) {
    if (port < 8880 || port > 8884 || !socket_server_task_pid) {
        ESP_LOGE(FNAME, "Invalid port: %d, should be between 8880 and 8884", port);
        return -1;
    }
    // ESP_LOGI(FNAME, "port %d to sent %d: bytes, %s", port, len, msg );
    int socket_num = std::clamp(port - 8880, 0, NUM_TCP_PORTS - 1);
    sock_ctrl_t* socks = _socks[socket_num];
    if (socks == nullptr) {
        ESP_LOGI(FNAME, "no such sock avail");
        return -1;  // erratic port, socket unavail -> return, do not try ever again
    }

    bool sendOK = false;
    if (!socks->is_ap) {
        // a STA socket
        if (socks->sock_hndl >= 0 && socks->_nr_peers == 1) {
            int num = send(socks->sock_hndl, msg, len, MSG_DONTWAIT);
            // ESP_LOGI(FNAME, "sta %d, num send %d", socks->port, num );
            if (num == len) {  // at least once we needed to sent the rest in one step for okay status
                sendOK = true;
                // ESP_LOGI(FNAME, "tcp send to client %d (port: %d), bytes %d/%d success", socks->sock_hndl, port, num, len );
            } else {
                ESP_LOGE(FNAME, "Send failed, socket %d", socks->sock_hndl);
                close(socks->sock_hndl);
                socks->sock_hndl = -1;
                socks->state = SocketState::DOWN;
                WifiEvent disconnect_evt(WifiEventType::STA_DISCONNECTED);
                xQueueSend(wifi_queue, &disconnect_evt, 0);
            }
        }
    } else {
        for (int c = 0; c < MAX_CLIENTS; c++)  // iterate through all clients
        {
            peer_record& p_rec = socks->peers[c];
            if (p_rec.sock_hndl >= 0) {
                int num = send(p_rec.sock_hndl, msg, len, MSG_DONTWAIT);
                // ESP_LOGI(FNAME, "client %d, num send %d", rec.client, num );
                if (num == len) {
                    sendOK = true;
                    p_rec.retries = 0;
                } else {
                    p_rec.retries++;
                    ESP_LOGW(FNAME, "tcp send to %d (port: %d) failed: %s, retries: %d", p_rec.sock_hndl, port, strerror(errno), p_rec.retries);
                    if (errno == ECONNRESET || errno == EPIPE || errno == ENOTCONN || p_rec.retries > 3) {
                        ESP_LOGW(FNAME, "Client %d on port %d %s, removing", p_rec.sock_hndl, port, strerror(errno));
                        socks->removePeer(c);
                    }
                }
            }
        }
    }
    socks->alive = sendOK;  // if at least one client works, we say wifi is okay -> blue symbol
    return 0;               // we do not want to trigger retries for WiFi
}

static void wifi_config_sta(const char* staid, const char* appass) {

    if (staid != nullptr && staid[0] != '\0') {
        ESP_LOGI(FNAME, "Configuring WiFi in STA mode with SSID: %s", staid);

        wifi_config_t wifi_sta_config;
        memset(&wifi_sta_config, 0, sizeof(wifi_sta_config));
        wifi_sta_config.sta.scan_method = WIFI_FAST_SCAN;  // stops scan after finding the SSID
        wifi_sta_config.sta.channel = 6;                   // a hint
        wifi_sta_config.sta.threshold.authmode = appass[0] ? WIFI_AUTH_WPA_WPA2_PSK : WIFI_AUTH_OPEN;
        wifi_sta_config.sta.bssid_set = false; // do not set bssid
        wifi_sta_config.sta.pmf_cfg = {
            .capable  = true,   // PMF supported, we will use it if the AP also supports it
            .required = false,  // but not required
        },
        strcpy((char*)wifi_sta_config.sta.ssid, staid);
        strcpy((char*)wifi_sta_config.sta.password, appass);

        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_sta_config));
    }
}

static esp_netif_t* wifi_config_ap(uint8_t maxcon, const char* ssid) {
    ESP_LOGV(FNAME, "now esp_netif_create_default_wifi_ap");
    esp_netif_t* esp_netif_ap = esp_netif_create_default_wifi_ap();

    wifi_config_t wifi_ap_config;
    memset(&wifi_ap_config, 0, sizeof(wifi_ap_config));
    strcpy((char*)wifi_ap_config.ap.ssid, ssid);
    wifi_ap_config.ap.ssid_len = strlen((char*)wifi_ap_config.ap.ssid);
    strcpy((char*)wifi_ap_config.ap.password, AP_PASSPHARSE);
    wifi_ap_config.ap.pmf_cfg.required = false;
    wifi_ap_config.ap.pmf_cfg.capable  = false;
    wifi_ap_config.ap.channel = 6;
    wifi_ap_config.ap.max_connection = maxcon;
    wifi_ap_config.ap.authmode = WIFI_AUTH_WPA_WPA2_PSK;
    wifi_ap_config.ap.ssid_hidden = 0;
    wifi_ap_config.ap.beacon_interval = 100;

    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_ap_config));
    ESP_LOGI(FNAME, "wifi config SUCCESS. SSID:%s password:%s channel:%d", (char*)wifi_ap_config.ap.ssid, (char*)wifi_ap_config.ap.password,
             wifi_ap_config.ap.channel);

    return esp_netif_ap;
}

bool WifiApSta::initialize_wifi(bool ap_mode, int maxcon, const char* ssid) {
    heapMark("before WiFi");
    bool ret = false;
    if (!netif_initialized) {
        netif_initialized = true;
        ESP_ERROR_CHECK(esp_netif_init());  // can only be called once
    }
    if (!_sta_netif && !_ap_netif) {
        // create both modes the very first time
        ESP_ERROR_CHECK(esp_event_loop_create_default());

        ESP_LOGV(FNAME, "now esp_wifi_init");
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(esp_wifi_init(&cfg));

        ESP_LOGV(FNAME, "now esp_event_handler_instance_register");
        ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, 
            WIFI_EVENT_HANDLER::wifi_event_handler, NULL, &_wifi_evnt_handler));
        ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, 
            WIFI_EVENT_HANDLER::wifi_event_handler, NULL, &_ip_evnt_handler));

        if (!ap_mode) {
            // station config
            ESP_LOGV(FNAME, "now esp_netif_create_default_wifi_sta");
            _sta_netif = esp_netif_create_default_wifi_sta();
            ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
            ret = true; // some thing new
        }
        else {
            // access point config
            _ap_netif = wifi_config_ap(maxcon, ssid);
            ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
            ret = true; // some thing new
        }

        // ESP_LOGV(FNAME,"now esp_wifi_set_storage");
        // ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
        // For further testing, may improve wifi range
        // ESP_ERROR_CHECK(esp_wifi_set_protocol(ESP_IF_WIFI_STA, WIFI_PROTOCOL_LR ));

        ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(int(wifi_max_power.get() * 80.0 / 100.0)));
        // start only once, even if we add the other mode later
        ESP_ERROR_CHECK(esp_wifi_start());
        heapMark("WiFi");
    }
    else {
        // we are already configured in one mode, now add the other mode if needed
        ESP_LOGI(FNAME, "WiFi already initialized, now add %s mode if needed", ap_mode ? "AP" : "STA");
    
        if (!ap_mode && !_sta_netif) {
            ESP_LOGV(FNAME, "now esp_netif_create_default_wifi_sta");
            _sta_netif = esp_netif_create_default_wifi_sta();
            ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
        }
        else if (ap_mode && !_ap_netif) {
            _ap_netif = wifi_config_ap(maxcon, ssid);
            ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
        }
    }

    return ret; // s.th. new configured
}

// void WifiApSta::client_reconnect()
// {
// 	ESP_LOGI(FNAME,"wifi_reconnect()");
// 	wifi_config_t cfg;
// 	memset(&cfg, 0, sizeof(cfg));
// 	cfg.sta.channel = 6; // a hint
// 	sprintf( (char *)cfg.sta.ssid, "%s%d", SSID_PREFIX, (int)master_xcvario.get() );
// 	strcpy((char *)cfg.sta.password, AP_PASSPHARSE);

// 	ESP_ERROR_CHECK(esp_wifi_disconnect());
// 	ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
// 	ESP_ERROR_CHECK(esp_wifi_connect());
// 	// this will trigger the IP_EVENT_STA_GOT_IP event
// }
