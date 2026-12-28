
#include "sensor.h"

#include "driver/nvs/ESP32NVS.h"
#include "imu/ImuSensor.h"
#include "sensor/SensorTypes.h"
#include "sensor/adc/BatteryVoltage.h"
#include "sensor/adc/FlapSens.h"
#include "sensor/adc/GearSens.h"
#include "sensor/pressure/PressureSensor.h"
#include "sensor/pressure/PSclient.h"
#include "sensor/press_diff/AirspeedSensor.h"
#include "sensor/press_diff/ASclient.h"
#include "sensor/imu/Accelerometer.h"
#include "sensor/imu/Gyroscope.h"
#include "sensor/imu/FlightAHRS.h"
#include "sensor/imu/MountAPI.h"
#include "sensor/SensorMgr.h"
#include "core/VarioFilter.h"
#include "core/ClimbStats.h"
#include "core/FlightPhaseSensor.h"
#include "core/AutoMC.h"
#include "sensor/gps/GpsVSensor.h"
#include "sensor/mag/MagVSensor.h"
#include "comm/OneWireBus.h"
#include "setup/SetupNG.h"
#include "setup/CruiseMode.h"
#include "driver/audio/ESPAudio.h"
#include "driver/audio/Poti.h"
#include "driver/gpio/ESPRotary.h"
#include "driver/display/IpsDisplay.h"
#include "S2F.h"
#include "version.h"
#include "glider/Polars.h"
#include "Flarm.h"
#include "driver/time/Clock.h"
#include "protocol/MagSensBin.h"
#include "protocol/NMEA.h"
#include "protocol/nmea/XCVSyncMsg.h"
#include "setup/Capability.h"
#include "screen/ScreenRoot.h"
#include "screen/BootUpScreen.h"
#include "screen/MessageBox.h"
#include "screen/DrawDisplay.h"
#include "screen/UiEvents.h"
#include "math/Trigonometry.h"
#include "math/Units.h"

// #include "math/Quaternion.h"
#include "math/Floats.h"
// #include "wmm/geomag.h"
#include "driver/web_ota/OTA.h"
#include "driver/web_ota/OnlineUpdateScreen.h"
#include "driver/gpio/S2fSwitch.h"

#include "Flap.h"
#include "core/BackgroundTask.h"
#include "comm/SerialLine.h"
#include "comm/OneWireBus.h"
#include "comm/CanBus.h"
#include "comm/DeviceMgr.h"
// #include "protocol/TestQuery.h"
#include "driver/display/Lcd.h"
#include "test/HeapMark.h"
#include "logdef.h"
#include "comm/Messages.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <coredump_to_server.h>
#include <driver/spi_master.h>
#include <driver/i2c_master.h>
#include <esp_task_wdt.h>
#include <esp_task.h>
#include <soc/sens_reg.h> // needed for adc pin reset
#include <esp_system.h>
#include <esp_ota_ops.h>
#include <esp_wifi.h>
#include <esp_flash.h>
#include <esp_chip_info.h>
#include <driver/gpio.h>

#include "setup/MainMenu.h"
#include <ft_log.h>

#include <string>
#include <cstdio>
#include <cstring>


TaskHandle_t ReadSensorsLoop = nullptr;
SemaphoreHandle_t spiMutex = nullptr;

WatchDog_C *uiMonitor = nullptr;

// the i2c bus resource
i2c_master_bus_handle_t i2c_bus;

// Magnetic sensor / compass
SerialLine *S1 = nullptr;
SerialLine *S2 = nullptr;
MountAPI *mountEstimator = nullptr;

// boot log
SharedString logged_tests;

uint8_t gyro_flash_savings=0;

global_flags gflags = {};

const constexpr char passed_text[] = "PASSED\n";
const constexpr char failed_text[] = "FAILED\n";

// worst IMU self-test axis as percent of the factory reference (0 if the chip has no reference)
static int ft_worst_ratio(const float r[3]) {
    float worst = 1.f;
    for (int i = 0; i < 3; i++) {
        if (r[i] > 0.f && fabsf(r[i] - 1.f) > fabsf(worst - 1.f)) worst = r[i];
    }
    return (r[0] > 0.f || r[1] > 0.f || r[2] > 0.f) ? fast_iroundf(worst * 100.f) : 0;
}
const constexpr char notfound_text[] = "NOT FOUND\n";

// 5 Hz call
static void checkWarnings()
{
    static int16_t stall_warning_active = 0;
    static int16_t gload_warning_active = 0;
    static bool gear_warning_active = false;

    if (stall_warning.get() && screen_gmeter.get() != SCREEN_PRIMARY && airborne.get()) {
        // In aerobatics stall warning is contra productive, we concentrate on G-Load Display if permanent enabled
        float acceleration = S2F::getLoadFactor();

        // accelerated and ballast(ed) stall speed
        mps_t acc_stall = Speed2Fly.getStallSpeed() * std::sqrt(acceleration);
        if (ias.get() < acc_stall && ias.get() > acc_stall * 0.7f && airborne.get()) {
            if (!stall_warning_active) {
                MBOX->pushMessage(4, "! STALL !", 20); // 20 sec
            }
            if (stall_warning_active % 10 == 0) { // repeaat sound after 5 sec
                AUDIO->startSound(AUDIO_ALARM_STALL);
            }
            stall_warning_active++;
        }
        else if ( stall_warning_active ) {
            stall_warning_active = 0;
            MBOX->popMessage();
        }
    }
    // Gear Warning, from the S2 pin 6 gear sensor device, or an external command
    {
        static uint8_t mbox_id = 0;
        bool gw = gflags.gear_warn_external || (gearSensor && gearSensor->isAlarm());
        if (gw) {
            if (!gear_warning_active && !stall_warning_active) {
                // never repeat sound, only show message until condition is gone
                ESP_LOGI(FNAME, "Gear warning active");
                AUDIO->startSound(AUDIO_ALARM_GEAR);
                mbox_id = MBOX->pushMessage(4, "! GEAR !", 30);
                gear_warning_active = true;
            }
        } else {
            if( gear_warning_active ) {
                MBOX->popMessage(mbox_id);
                gear_warning_active = false;
            }
        }
    }

    // G-Load alarm when limits reached
    if (screen_gmeter.get() != SCREEN_OFF && accSensor) {
        float currg = accSensor->getGload();
        if (currg > gload_pos_limit.get() || currg < gload_neg_limit.get()) {
            if (gload_warning_active % 10 == 0) {
                AUDIO->startSound(AUDIO_ALARM_GLOAD);
                gload_warning_active++;
            }
        }
        else if (gload_warning_active) {
            gload_warning_active = 0;
        }
    }
}

static int client_sync_dataIdx = 10000;
void startClientSync() {
    if (SetupCommon::isMaster()) {
        // Start the client sync in a moment
        client_sync_dataIdx = 0;
    }
}

void readSensors(void *pvParameters)
{
    esp_task_wdt_add(NULL);
    int count = 0;
    uint32_t sparse_time;
#ifdef DEBUG_AND_TEST
    int max_time = 0;
    int max_time_to = 0;
    float avg_delta = 0;
#endif

    // create the sensor change queue
    // before this moment changes are effective directly, but this would race with the sensor loop
    SensorRegistry::createQueue();

    while (1) {
        TickType_t xLastWakeTime = xTaskGetTickCount();
        count++;  // 10x per second

        CRMOD.promoteChange(); // sync CRMOD change

        // pick the time
        sparse_time = Clock::getMillis();

        // read all sensors
        // ESP_LOGI(FNAME, "readSensors: sparse_time=%u", sparse_time);
        for (SensorEntry *e = SensorRegistry::begin(); e != SensorRegistry::end(); ++e)
        {
            if ( e->id.isLocalSensor() && !(count%e->dutycycle) ) {
                e->sensor->update(sparse_time);
            }
        }

        // post process all sensors
        for (SensorEntry *e = SensorRegistry::begin(); e != SensorRegistry::end(); ++e)
        {
            if ( e->postproccycle && !(count%e->postproccycle) ) {
                e->sensor->postProcess();
            }
        }

        // feed the client device
        XCVSyncMsg *syncProto = SetupCommon::getSyncProto();
        if (SetupCommon::isMaster() && syncProto) {
            syncProto->sendSensors();
        }

        // logging && toy feed
        if (ToyNmeaPrtcl) {
            // with the 10Hz sensor readings, not twice each
            if (!(count % 2) && logging.get() == LOGG_RAW_SENSOR_DATA && SetupCommon::isMaster()) {
                CalkTaskJob job(CalkTaskJob::CALK_TASK_SEND_SENS);
                xQueueSend(BackgroundTaskQueue, &job, 0);
            }
            // 5Hz events
            if ( !(count % 4) ) {
                CalkTaskJob job(CalkTaskJob::CALK_TASK_TOY_FEED);
                xQueueSend(BackgroundTaskQueue, &job, 0);
            }
        }

        // 2Hz tasks
        if ( !(count % 10) ) {
            // Check on warnings
            checkWarnings();
        }

        // Check on new clients connecting
        if (client_sync_dataIdx < SetupCommon::numEntries()) {
            while (client_sync_dataIdx < SetupCommon::numEntries()) {
                if (SetupCommon::syncEntry(client_sync_dataIdx++)) {
                    break;  // Hit entry to actually sync and send data
                }
            }
            if (client_sync_dataIdx >= SetupCommon::numEntries()) {
                ESP_LOGI(FNAME, "Client sync complete");
            }
        }

        // MinMax tracking
        if ( !(count%2) ) {
            if (accSensor) {
                float g = accSensor->getGload();
                if (g > gload_pos_max.get()) {
                    gload_pos_max.set(g);
                }
                else if (g < gload_neg_max.get()) {
                    gload_neg_max.set(g);
                }
            }
            if( ias.get() > airspeed_max.get() ){
                airspeed_max.set( ias.get() );
            }


            if (OneWIRE) {
                // the one wire sensors: the results in, and the next bus transactions to the background
                OneWIRE->collect();
                if ( !(count % 4) ) {
                    CalkTaskJob job(CalkTaskJob::CALK_TASK_ONEWIRE);
                    xQueueSend(BackgroundTaskQueue, &job, 0);
                }
            }

            // NVS lazy commit
            if ( !(count % 50) ) { // all 5 seconds
                SetupCommon::commitDirty(); // flash NVS settings permanently
            }
        }

        // audio update
        AUDIO->updateTone(varioSensor->gotPositive());

        // UI update, to not flood the UI queue with a binary hand shake
        if ( ui_update_done ) {
            const int screenEvent = ScreenEvent(ScreenEvent::MAIN_SCREEN).raw;
            ui_update_done = false;
            xQueueSend(uiEventQueue, &screenEvent, 0);
        }

        // check on sensor loop changes
        SensorRegistry::applyChange();

#ifdef DEBUG_AND_TEST
        if ( !(count % 600) ) {
            std::printf("%s: Free Heap: %d bytes, lowest %d, largest block %d\n", FNAME, heap_caps_get_free_size(MALLOC_CAP_8BIT),
                heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT), heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
            if (uxTaskGetStackHighWaterMark(NULL) < 512)
            {
                std::printf("Warning %s task stack low: %d bytes\n", pcTaskGetName(NULL), uxTaskGetStackHighWaterMark(NULL));
            }
            if (heap_caps_get_free_size(MALLOC_CAP_8BIT) < 20000)
            {
                std::printf("Warning heap_caps_get_free_size getting low: %d\n", heap_caps_get_free_size(MALLOC_CAP_8BIT));
            }
            extern MessagePool MP;
            ESP_LOGI(FNAME, "MPool in-use:%d, acq-fails: %d", MP.nrUsed(), MP.nrAcqFails());
            std::printf("Sensor loop avg: %0.f, max %d\n", avg_delta, max_time);

            // struct timeval tv;
            // gettimeofday(&tv, NULL);
            // ESP_LOGI(FNAME, "TofDay %d.%03ds", (int)(tv.tv_sec % (60 * 60 * 24)), (int)(tv.tv_usec / 1000));

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
            static char buf[2048];
            vTaskGetRunTimeStats(buf);
            std::printf("Task runtime stats:\n%s\n", buf);
#endif
#if CONFIG_FREERTOS_USE_STATS_FORMATTING_FUNCTIONS
            static char tl[1536];
            vTaskList(tl);
            std::printf("Task  state  prio  stack free (bytes)  num\n%s\n", tl);
#endif

            // DeviceManager* dm = DeviceManager::Instance();
            // static_cast<TestQuery*>(dm->getProtocol( TEST_DEV2, TEST_P ))->sendTestQuery();  // all 5 seconds on burst
        }
        int delta = Clock::getMillis() - sparse_time;
        if (delta > max_time)
        {
            max_time = delta;
            max_time_to = sparse_time + 30000;
        }
        else if ( max_time_to < sparse_time ) {
            max_time = 0; // reset max time measurement every 5 seconds, to not catch single spikes from the past
        }
        avg_delta = avg_delta + (delta - avg_delta) * 0.1;
#endif

        esp_task_wdt_reset();
        if (SetupCommon::isMaster() && !gflags.inSimulationMode) {
            xTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(SENSOR_LOOP_ATOMIC_CYCLE));
        } else {
            ulTaskNotifyTake(pdTRUE, 0);  // delete pending notifications
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(150)); // get in synch with the master loop, or sim
        }
    }
}

static esp_err_t _coredump_to_server_begin_cb(void * priv)
{
	std::printf("================= CORE DUMP START =================\r\n");
	return ESP_OK;
}

static esp_err_t _coredump_to_server_end_cb(void * priv)
{
	std::printf("================= CORE DUMP END ===================\r\n");
	return ESP_OK;
}

static esp_err_t _coredump_to_server_write_cb(void * priv, char const * const str)
{
	std::printf("%s\r\n", str);
	return ESP_OK;
}

void register_coredump() {
	coredump_to_server_config_t coredump_cfg = {
			.start = _coredump_to_server_begin_cb,
			.end = _coredump_to_server_end_cb,
			.write = _coredump_to_server_write_cb,
			.priv = NULL,
	};
	if( coredump_to_server(&coredump_cfg) != ESP_OK ){  // Dump to console and do not clear (will done after fetched from Webserver)
		ESP_LOGI( FNAME, "+++ All green, no coredump found in FLASH +++");
	}
}


////////////////////////////////////////////////////////////////////////////////////////////////
// Sensor board init method. Herein all functions that make the XCVario are launched and tested.
////////////////////////////////////////////////////////////////////////////////////////////////
void system_startup(void *args){

	bool selftestPassed=true;
	ESP_LOGI(FNAME, "startup on core %d", xPortGetCoreID());
	heapMark("startup");

	esp_wifi_set_mode(WIFI_MODE_NULL);
	spiMutex = xSemaphoreCreateMutex();
	ESP_LOGI( FNAME, "Log level set globally to INFO %d; Max Prio: %d Wifi: %d",  ESP_LOG_INFO, configMAX_PRIORITIES, ESP_TASKD_EVENT_PRIO-5 );
	esp_chip_info_t chip_info;
	esp_chip_info(&chip_info);
	ESP_LOGI( FNAME,"This is ESP32 chip with %d CPU cores, WiFi%s%s, ",
			chip_info.cores,
			(chip_info.features & CHIP_FEATURE_BT) ? "/BT" : "",
					(chip_info.features & CHIP_FEATURE_BLE) ? "/BLE" : "");
	ESP_LOGI( FNAME,"Silicon revision %d, ", chip_info.revision);
	uint32_t flash_size = 0;
	ESP_ERROR_CHECK(esp_flash_get_size(NULL, &flash_size));
	ESP_LOGI( FNAME,"%dMB %s flash\n", (int)flash_size / (1024 * 1024),
			(chip_info.features & CHIP_FEATURE_EMB_FLASH) ? "embedded" : "external");
	ESP_LOGI(FNAME, "QNH.get() %.1f hPa", QNH.get() );
	// register_coredump();

    // Initialize the glider polar data and Speed2Fly calculation
    Speed2Fly.begin();

    // Design the pure
    gflags.isPro = false;

    // For an release build: Set inaccessible but used debug setup variable set to their default
#ifndef DEBUG_AND_TEST
    rot_default.set(rot_default.getDefault(), false, false);
    imu_leverarm.set(0.f, false, false);
    imu_reference.set(imu_reference.getDefault(), false, false);
    core_climb_period.set(core_climb_period.getDefault(), false, false);
#else
    gflags.expert = true;
#endif

    // Check on sensorless Vario
    {
        int tmp;
        if ( SetupCommon::getOldInt("CLIENTONLY", tmp) ) {
            // Restrict sensorless Vario to function as client
            xcv_role.set(SECOND_ROLE);
            xcv_role.setReadOnly();
        }
    }

    spi_bus_config_t buscfg = {
		.mosi_io_num = SPI_MOSI,
		.miso_io_num = SPI_MISO,
		.sclk_io_num = SPI_SCLK,
		.quadwp_io_num = -1,
		.quadhd_io_num = -1,
		.data4_io_num = -1,
		.data5_io_num = -1,
		.data6_io_num = -1,
		.data7_io_num = -1,
		.data_io_default_level = false,
		.max_transfer_sz = 16 * 1024,
		.flags = 0,
		.isr_cpu_id = ESP_INTR_CPU_AFFINITY_AUTO,
		.intr_flags = ESP_INTR_FLAG_IRAM
	};
    battery_voltage.set(12.0); // set initial value, to not have 0V or a nan somewhere.
	ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));

	beginLcd();
	Display = new IpsDisplay();
	Display->setupDisplay();
	heapMark("display");

    // MBOX instance, used from everywher and depends on the display
    BootUpScreen *boot_screen = BootUpScreen::create();
    MessageBox::createMessageBox();

    MenuRoot = new ScreenRoot(Display); // the root setup menu, screens still disabled
    {
        // print the firmware and hardware revision first
        std::string ver("XCV-");
        char hw[24];
        sprintf( hw,"%d/", hardwareRevision.get()+18);  // plus 18, e.g. 2 = XCV-20
        ver += hw;
        ver += FW_VERSION;
        logged_tests.assign(ver);
        logged_tests += "\n";
    }

    // Start UI task responsible to manage screens and display. Needed to habe the boot screen and message box working
    xTaskCreate(&UiEventLoop, "UIloop", 6144, Rotary, 4, NULL);
    heapMark("message box, root menu, UI task");

    if (gflags.schedule_reboot) {
        MBOX->pushMessage(3, "Detecting XCV hardware");
    }

    // Check if we shall enter OTA update mode
    if (software_update.get() || Rotary->readBootupStatus()) {

        int choice = software_update.get();
        if ( choice ) {
            software_update.set(0); // only one shot, then boot normal
            software_update.commit(); // be prepare for a power cut and not loop back in here
        }

        // todo later .. update the magsens over CAN
        // if (hardwareRevision.get() >= XCVARIO_22) {
        //     // Give CAN MagSens a chance for an update
        //     CANbus::createCAN();
        //     CAN->begin();
        //     DEVMAN->addDevice(CANREGISTRAR_DEV, REGISTRATION_P, CAN_REG_PORT, CAN_REG_PORT, CAN_BUS);
        //     DEVMAN->addDevice(MAGSENS_DEV, MAGSENSBIN_P, MagSensBin::LEGACY_MAGSTREAM_ID, 0, CAN_BUS); // fixme
        // }

        delete boot_screen; // screen now belongs to OTA
        MBOX->resume();
        Rotary->begin(); // Start rotary to allow aborting by user input.
        if ( choice == SW_UPDATE_ONLINE ) {
            MenuRoot->begin(new OnlineUpdateScreen());
        }
        else {
            MenuRoot->begin(new OTA(false));
        }
        return; // do not continue with normal boot, OTA menu will take over;
    }

    // Factory mode: record the assembly assessment into the factory test log
    if (normal_setup.get() == 0 && ft::begin()) {
        char hw[20];
        snprintf(hw, sizeof(hw), "XCV-%d", hardwareRevision.get() + 18);
        ft::note("ID", SetupCommon::getDefaultID());
        ft::note("HW", hw);
        ft::note("FW", FW_VERSION);
    }

    // Show configured glider polar
    bool glider_polar_configured = glider_type.get() != glider_type.getDefault() 
            || ! S2F::isPolarEqualTo(Speed2Fly.getMyGliderIdx());
    if (glider_polar_configured) {
        std::string polnam("  >> ");
        polnam += Polars::getPolarName(Speed2Fly.getMyGliderIdx());
        MBOX->pushMessage(1, polnam.c_str());
    }

    // Create serial interfaces
    S1 = new SerialLine((uart_port_t)1, GPIO_NUM_16, GPIO_NUM_17);
    logged_tests += "Serial Interface: ";
    bool ser_test = true;
    static_assert(ft::catalog[ft::SERIAL_S1].lo == SerialLine::TEST_LEN && ft::catalog[ft::SERIAL_S1].hi == SerialLine::TEST_LEN
                  && ft::catalog[ft::SERIAL_S2].lo == SerialLine::TEST_LEN && ft::catalog[ft::SERIAL_S2].hi == SerialLine::TEST_LEN,
                  "ft catalog: serial loopback limits must match SerialLine::TEST_LEN");
    int rx_bytes = 0;
    if ( S1->selfTest(&rx_bytes) ) {
        ft::check(ft::SERIAL_S1, rx_bytes);
    } else {
        ft::set(ft::SERIAL_S1, false, rx_bytes);
        ser_test = false;
        logged_tests += "S1 ";
    }
    if (hardwareRevision.get() >= XCVARIO_21) {
        S2 = new SerialLine((uart_port_t)2, GPIO_NUM_18, GPIO_NUM_4);
        if ( S2->selfTest(&rx_bytes) ) {
            ft::check(ft::SERIAL_S2, rx_bytes);
        } else {
            ft::set(ft::SERIAL_S2, false, rx_bytes);
            ser_test = false;
            logged_tests += "S2 ";
        }
    } else {
        ft::skip(ft::SERIAL_S2); // no S2 on this hardware revision
    }
    if ( ser_test ) {
        logged_tests += passed_text;
    } else {
        MBOX->pushMessage(1, "Serial port: Fail");
        logged_tests += failed_text;
        selftestPassed = false;
        ESP_LOGE(FNAME, "Error: Serial Interface failed");
    }

    // Create CAN based on known HW revision (not the very first boot)
    // this is why we need a second boot for the very first time
    if (hardwareRevision.get() >= XCVARIO_22) {
        ESP_LOGI(FNAME, "NOW add/test CAN");
        CANbus::createCAN();
        logged_tests += "CAN Interface: ";
        bool can_ok = CAN->selfTest(&rx_bytes);
        static_assert(ft::catalog[ft::CAN].lo == CANbus::TEST_LEN && ft::catalog[ft::CAN].hi == CANbus::TEST_LEN,
                      "ft catalog: CAN loopback limits must match CANbus::TEST_LEN");
        if (can_ok) {
            ft::check(ft::CAN, rx_bytes);
        } else {
            ft::set(ft::CAN, false, rx_bytes);
        }
        if (can_ok) {
            logged_tests += passed_text;
        } else {
            MBOX->pushMessage(1, "CAN bus: Fail");
            logged_tests += failed_text;
            ESP_LOGE(FNAME, "Error: CAN Interface failed");
        }
    } else {
        ft::skip(ft::CAN); // no CAN on this hardware revision
    }

    heapMark("before the devices");
    // DEVMAN serialization, read in all configured devices.
    DEVMAN->reserectFromNvs();
    heapMark("devices");
    if (gflags.first_pure_run) {
        DEVMAN->introduceDevices(); // create a flarm etc.
    }
    {
        // Check on abandonned FLAP_SENS nvs variable (remove in 2028)
        int fval;
        if (SetupCommon::getOldInt("FLAP_SENS", fval)) {
            ESP_LOGI(FNAME, "Found old FLAP_SENS var: %d", fval);
            SetupCommon::eraseEntry("FLAP_SENS");
            if (fval != 0) {
                DEVMAN->addDevice(FLAP_SENS_DEV, NO_ONE, FlapSens::UNIT1_CHANNEL6, 0, S2_PIN6, true);
            }
        }
        // Check on abandonned GEARWA nvs variable (remove in 2028)
        // old enum: GW_OFF, GW_FLAP_SENSOR, GW_S2_RS232_RX, GW_FLAP_SENSOR_INV, GW_S2_RS232_RX_INV, GW_EXTERNAL
        if (SetupCommon::getOldInt("GEARWA", fval)) {
            ESP_LOGI(FNAME, "Found old GEARWA var: %d", fval);
            SetupCommon::eraseEntry("GEARWA");
            if ((fval == 1 || fval == 3) && !DEVMAN->isIntf(S2_PIN6)) {
                DEVMAN->addDevice(GEAR_SENS_DEV, NO_ONE, (fval == 3) ? 1 : 0, 0, S2_PIN6, true);
            }
        }
    }
    if (CAN) {
        // just always, it respects the XCV role setting
        DEVMAN->addDevice(CANREGISTRAR_DEV, REGISTRATION_P, CAN_REG_PORT, CAN_REG_PORT, CAN_BUS);
    }

    // Always check on one wire temp sensor, if not yet configured
    Device *dev = DEVMAN->getDevice(TEMPSENS_DEV);
    if ( ! dev ) {
        ESP_LOGI(FNAME, "OneWire temp sensor not yet configured, try to find one");
        dev = DEVMAN->addDevice(TEMPSENS_DEV, NO_ONE, 0, 0, OW_BUS, true);
        if (!dev->_sensor) {
            // no sensor found, remove the device again
            DEVMAN->removeDevice(TEMPSENS_DEV);
        }
        // do not register the temp sensor, because it is not part of the sensor loop
        // reading one wire sensors is done outside the hard real-time sensor loop
    }
    // The once permanently configured temp sensor is used as indication to infinitely trying to reconnect to it.
    if (dev) {
        // publish this cabability
        XcvCaps::addToMine(XcvCaps::TEMP_CAP);
    }

    ESP_LOGI(FNAME, "Wirelss-ID: %s", SetupCommon::getID());
    std::string wireless_id;
    if (DEVMAN->isIntf(BT_SPP) || DEVMAN->isIntf(BT_LE))
    {
        ESP_LOGI(FNAME, "Use BT");
        wireless_id.assign("BT Id: ");
    }
    else if (DEVMAN->isIntf(WIFI_APSTA))
    {
        ESP_LOGI(FNAME, "Use WiFi");
        wireless_id.assign("WLAN: ");
    }
    if (custom_wireless_id.get().id[0] == '\0')
    {
        custom_wireless_id.set(SetupCommon::getDefaultID()); // Default ID created from MAC address CRC
    }
    if (wireless_id.length() > 0)
    {
        wireless_id += SetupCommon::getID();
        MBOX->pushMessage(1, wireless_id.c_str());
    }

    // create IMU sensor in any case
    accSensor = new Accelerometer();
    gyroSensor = new Gyroscope();

    // created in paused mode, allow messages now
    MBOX->resume();


    // Configure imu only on master XCVario
    if (SetupCommon::isMaster() ) {
        if (imuSensor) {
            // ok a MPU got probed already (after CAN bus self test we know the HW rev)
            // add AHRS to my caps
            XcvCaps::addToMine(XcvCaps::AHRS_CAP);
            vTaskDelay(pdMS_TO_TICKS(20));
            ESP_LOGI(FNAME, "MPU setup");
            // hardware self-test with internal stimulus, independent of attitude and motion
            mpud::selftest_report_t imu_rep{};
            std::string imu_fail = imuSensor->setup() ? imuSensor->selfTest(&imu_rep) : std::string("setup");
            ft::note("IMU", imuSensor->name());
            ft::set(ft::IMU_ACC, imu_fail.empty() || imu_fail == "gyro", ft_worst_ratio(imu_rep.accel_ratio));
            ft::set(ft::IMU_GYRO, imu_fail.empty() || imu_fail == "accel", ft_worst_ratio(imu_rep.gyro_ratio));
            logged_tests += "IMU " + std::string(imuSensor->name()) + ": ";
            if (imu_fail.empty()) {
                logged_tests += passed_text;
            } else {
                logged_tests += "FAILED (" + imu_fail + ")\n";
                ESP_LOGE(FNAME, "IMU self-test failed: %s", imu_fail.c_str());
                selftestPassed = false;
            }
        } else {
            ft::skip(ft::IMU_ACC); // assembled without IMU
            ft::skip(ft::IMU_GYRO);
            ft::skip(ft::ACC_RES);
            ft::skip(ft::ACC_BIAS);
            ft::skip(ft::ACC_REF);
        }

        // Configure airspeed sensor
        asSensor = AirspeedSensor::probeAll(); // -> sets airspeed_sensor
        logged_tests += "AS ";
        if (asSensor)
        {
            logged_tests += std::string(asSensor->name()) +  " offset: ";
            printf("AS Speed sensor type %s\n", asSensor->name());
            bool as_ok = asSensor->setup();

            // Initialize the airborne status
            int16_t try_count = 3;
            pascal_t p;
            bool as_read = false;
            while (try_count-- > 0 ) {
                if ( asSensor->doRead(p) ) {
                    asSensor->pushToHistory(p, Clock::getMillis());
                    ias.set(Units::pascal_to_mps(p)); // init. ias
                    as_read = true;
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            celsius_t as_t;
            bool as_temp = asSensor->readTemperature(as_t);
            if (as_temp) {
                printf("Airspeed sensor T=%.1f°C\n", as_t);
                ft::check(ft::AS_TEMP, fast_iroundf(as_t)); // whole °C, see catalog
            } else {
                ft::skip(ft::AS_TEMP); // no reading, or sensor type without temperature
            }
            airborne.set(ias.get() > Speed2Fly.getStallSpeed());

            printf("Aispeed sensor current speed=%fkm/h stall speed=%fkm/h (%d)\n", Units::mps_to_kmh(ias.get()), Units::mps_to_kmh(Speed2Fly.getStallSpeed()), airborne.get());
            ft::note("Airspeed", asSensor->name());
            if (as_read && (as_ok || ias.get() >= Units::kmh_to_mps(35))) {
                ft::check(ft::AS_SENSOR, fast_iroundf(p * 10.f)); // 1/10 Pa, at rest the corrected reading must be ~0
            } else {
                ft::set(ft::AS_SENSOR, false, as_read ? fast_iroundf(p * 10.f) : 0);
            }
            if (!as_ok && (ias.get() < Units::kmh_to_mps(35)))
            {
                MBOX->pushMessage(2, "AS Sensor: NEED ZERO");
                logged_tests += failed_text;
                selftestPassed = false;
            }
            else
            {
                logged_tests += passed_text;
            }
        }
        else
        {
            ESP_LOGE(FNAME, "Error initializing air speed pressure sensor, no working sensor found!");
            MBOX->pushMessage(2, "AS Sensor: NOT FOUND");
            ft::skip(ft::AS_SENSOR); // slave unit, built without airspeed sensor
            ft::skip(ft::AS_TEMP);
            logged_tests += notfound_text;
            selftestPassed = false;
        }


        // Configure pressure sensors
        ESP_LOGI(FNAME, "Absolute pressure sensors init, detect type of sensor type..");
        logged_tests += "Baro ";
        baroSensor = PressureSensor::probeAll(SensorType::STATIC_PRESSURE);
        bool batest = false;
        celsius_t ba_t, te_t;
        pascal_t ba_p, te_p;
        if (baroSensor) {
            logged_tests += std::string(baroSensor->name()) + ": ";
            ft::note("Static", baroSensor->name());
            batest = baroSensor->selfTest(ba_t, ba_p);
            if (batest) {
                ft::check(ft::BARO, fast_iroundf(ba_p / 10.f)); // 1/10 hPa, judged against the ambient pressure window
                ft::check(ft::BARO_TEMP, fast_iroundf(ba_t));
            } else {
                ft::set(ft::BARO, false);
                ft::skip(ft::BARO_TEMP);
            }
            if (!batest) {
                ESP_LOGE(FNAME, "HW Error: Self test Barometric Pressure Sensor failed!");
                MBOX->pushMessage(2, "Baro Sensor: NOT FOUND");
                selftestPassed = false;
                logged_tests += failed_text;
            } else {
                printf("Baro Sensor test: T=%f P=%f\n", ba_t, ba_p);
                logged_tests += passed_text;
                batest = true;
            }
        }
        else {
            ESP_LOGE(FNAME, "Error with barometric pressure sensor, no working sensor found!");
            MBOX->pushMessage(2, "Baro Sensor: NOT FOUND");
            ft::set(ft::BARO, false);
            ft::skip(ft::BARO_TEMP);
            logged_tests += notfound_text;
            selftestPassed = false;
        }

        logged_tests += "TE ";
        teSensor = PressureSensor::probeAll(SensorType::TE_PRESSURE);
        bool tetest = false;
        if (teSensor) {
            logged_tests += std::string(teSensor->name()) + ": ";
            ft::note("TE", teSensor->name());
            tetest = teSensor->selfTest(te_t, te_p);
            if (tetest) {
                ft::check(ft::TE, fast_iroundf(te_p / 10.f)); // 1/10 hPa, judged against the ambient pressure window
                ft::check(ft::TE_TEMP, fast_iroundf(te_t));
            } else {
                ft::set(ft::TE, false);
                ft::skip(ft::TE_TEMP);
            }
            if (!tetest) {
                ESP_LOGE(FNAME, "HW Error: Self test TE Pressure Sensor failed!");
                MBOX->pushMessage(2, "TE Sensor: NOT FOUND");
                selftestPassed = false;
                logged_tests += failed_text;
            } else {
                logged_tests += passed_text;
                tetest = true;
            }
            printf("TE Sensor test: T=%f P=%f\n", te_t, te_p);
        }
        else {
            ESP_LOGE(FNAME, "Error with TE pressure sensor, no working sensor found!");
            MBOX->pushMessage(2, "TE Sensor: NOT FOUND");
            ft::set(ft::TE, false);
            ft::skip(ft::TE_TEMP);
            logged_tests += notfound_text;
            selftestPassed = false;
        }
        if (tetest && batest) {

            ESP_LOGI(FNAME, "Both absolute pressure sensor TESTs SUCCEEDED, now test deltas");
            logged_tests += "TE/Baro TempD. <4'C: ";
            float tmp = abs(ba_t - te_t);
            bool temp_ok = !((tmp > 4.0) && !airborne.get());  // each sensor has deviations, and new PCB has more heat sources
            ft::set(ft::P_TEMP_D, temp_ok, fast_iroundf(tmp * 10.f));
            if (!temp_ok) {
                selftestPassed = false;
                MBOX->pushMessage(1, "TE/Baro Temp: Unequal");
                logged_tests += failed_text;
            } else {
                logged_tests += passed_text;
            }
            printf("AbsP sensors temp. delta test delta: %f °C\n", tmp);
            pascal_t delta = Units::hpa_to_pa(2.5); // in factory we test at normal temperature, so temperature change is ignored.
            if (abs(factory_volt_adjust.get() - 0.00815) < 0.00001) {
                delta += Units::hpa_to_pa(1.8);    // plus 1.5 Pa per Kelvin, for 60K T range = 90 Pa or 0.9 hPa per Sensor, 
                                                        // for both there is 2.5 plus 1.8 hPa to consider
            }
            logged_tests += "TE/Baro PressD. <2hPa: ";
            tmp = abs(ba_p - te_p);
            printf("AbsP sensor data test D: %f hPa\n", Units::pa_to_hpa(tmp));
            bool p_ok = !((tmp > delta) && !airborne.get());
            ft::set(ft::P_DELTA, p_ok, fast_iroundf(tmp)); // Pa = 1/100 hPa
            if (!p_ok) {
                selftestPassed = false;
                ESP_LOGE(FNAME, "Abs p sensors deviation delta > 2.5 hPa between Baro and TE sensor: %f", Units::pa_to_hpa(tmp));
                MBOX->pushMessage(1, "TE/Baro P: Unequal");
                logged_tests += failed_text;
            } else {
                logged_tests += passed_text;
            }
        } else {
            ESP_LOGE(FNAME, "Absolute pressure sensor TESTs failed");
        }

        // Create the battery volt meter
        batSensor = new BatteryVoltage(); // created always, but only used on master XCV
        if ( batSensor ) {
            logged_tests += "Battery Voltage Sensor: ";
            bool bat_ok = batSensor->setup();
            // setup() did the self-test, with the voltmeter adjustment applied
            if (bat_ok) {
                ft::check(ft::BAT_METER, fast_iroundf(batSensor->get() * 100.f)); // 1/100 V, bench supply window
            } else {
                ft::set(ft::BAT_METER, false, fast_iroundf(batSensor->get() * 100.f));
            }
            if (bat_ok) {
                logged_tests += passed_text;
                SensorRegistry::registerSensor(batSensor);
            }
            else {
                ESP_LOGE(FNAME, "Error: Battery voltage metering out of bounds");
                MBOX->pushMessage(1, "Bat Meter: Fail");
                logged_tests += failed_text;
                selftestPassed = false;
            }
            printf("Battery voltage metering value=%f\n", batSensor->get());
        }
    }
    else {
        // client setup
        asSensor = new ASclient();
        baroSensor = new PSclient(SensorType::STATIC_PRESSURE);
        teSensor = new PSclient(SensorType::TE_PRESSURE);
    }

    // register IMU sensors, also on the client XCVario
    if (accSensor && gyroSensor && (imuSensor || SetupCommon::isClient())) {
        SensorRegistry::registerSensor(gyroSensor);
        SensorRegistry::registerSensor(accSensor);
        // register the AHRS as postprocess only virtual sensor
        ahrsSensor = new FlightAHRS();
        ahrsSensor->setup(); // needs airborne status
        SensorRegistry::registerSensor(ahrsSensor);
        if ( imuSensor ) {
            // it adjusts the IMU reference, so only where the IMU is
            mountEstimator = MountAPI::create();
        }
    }
    else {
        // Prepare for missing IMU sensors
        screen_gmeter.set(SCREEN_OFF);
        screen_horizon.set(SCREEN_OFF);
        delete accSensor;
        delete gyroSensor;
    }
    if (asSensor) {
        SensorRegistry::registerSensor(asSensor);
    }
    if (baroSensor) {
        SensorRegistry::registerSensor(baroSensor);
    }
    if (teSensor) {
        SensorRegistry::registerSensor(teSensor);
    }


    AUDIO->applySetup();
    if (audio_mute_gen.get() != AUDIO_OFF) {
        ESP_LOGI(FNAME, "Audio begin");
        logged_tests += "Audio & Poti test: ";
        ft::note("Poti", AUDIO->potiName());
        if (ft::active()) {
            int readback = ft::catalog[ft::DIGI_POTI].lo; // -1: no poti
            if (AUDIO->potiSelfTest(&readback)) {
                ft::check(ft::DIGI_POTI, readback);
            } else {
                ft::set(ft::DIGI_POTI, false, readback);
            }
        }
        if (AUDIO->isUp() && AUDIO->isPotiUp()) {
            logged_tests += passed_text;
        } else {
            if ( !AUDIO->isUp() ) {
                ESP_LOGE(FNAME, "Error: Audio initialization failed");
                MBOX->pushMessage(1, "Audio init.: Failure");
            } else {
                ESP_LOGE(FNAME, "Error: Digital potentiomenter selftest failed");
                MBOX->pushMessage(1, "Digital Poti: Failure");
            }
            selftestPassed = false;
            logged_tests += failed_text;
        }
    }

    // 2021 series 3, or 2022 model with new digital poti CAT5171 also features CAN bus
    // do not move the check unless you know the sequence of HW detection
    if (!CAN && AUDIO->haveCAT5171() && gflags.schedule_reboot) {
        // first check on CAN available, if 100% reliable this would only be a one shot need.
        ESP_LOGI(FNAME, "probing CAN");
        CANbus::createCAN();
        // the self test kills the IMU temp control, so we neet ro reboot
        if (CAN->selfTest()) {
            // series 2023 has fixed slope control, use gpio for AHRS temperature control
            if (CAN->hasSlopeSupport()) {
                if (hardwareRevision.get() < XCVARIO_22) {
                    hardwareRevision.set(XCVARIO_22);  // XCV-22, CAN but no AHRS temperature control
                }
            } else {
                ESP_LOGI(FNAME, "CAN Bus selftest without RS control OK: set hardwareRevision (XCV-23)");
                if (hardwareRevision.get() < XCVARIO_23) {
                    hardwareRevision.set(XCVARIO_23);  // XCV-23, including AHRS temperature control
                }
            }
        }
    }

    // hardware components now got all detected
    if (gflags.schedule_reboot) {
        MenuEntry::reBoot(3);
    }


#ifdef S2F_Test
    Speed2Fly.test();
#endif

    ft_record_factory_settings(); // and commit the boot results of the factory test, if recording

    ESP_LOGI(FNAME, "Firmware Version %s", FW_VERSION);
    printf("\n\n%s", logged_tests.str().c_str());
    if (!selftestPassed) {
        printf("\nSelftest failed, see above LOG for Problems\n\n");
        MBOX->pushMessage(2, "Selftest FAILED", ScreenMsg::CONFIRM);
    } else {
        printf("\n*****  Selftest PASSED  ********\n\n");
    }

    // Booted up far enough, confirm this firmware image (no-op w/o bootloader rollback support)
    esp_ota_mark_app_valid_cancel_rollback();

    // present the boot logo vor a sec and go on
    vTaskDelay(pdMS_TO_TICKS(1000));
    delete boot_screen;
    logged_tests.shrink_to_fit();


    // Check if the factory procedure is completed, otherwise anoi with the factory menu
    if ( normal_setup.get() == 0 ) {
        // factory boot: schedule the factory menu as a very first thing todo
        const int screenEvent = ScreenEvent(ScreenEvent::FACTORY_CONFIG).raw;
        xQueueSend(uiEventQueue, &screenEvent, 0);
    }

    // Set QNH from setup Airfiled elevation, when ! Second && ! airborn
    if (!SetupCommon::isClient() && !airborne.get()) {

        // Some more checks on vario configuration
        int screenEvent;
        // airfield use case
        // Glider polar set?
        ESP_LOGI(FNAME, "Check glider type: %d, default %d, unchanged %d, configured: %d", glider_type.get(), glider_type.getDefault(), S2F::isPolarEqualTo(Speed2Fly.getMyGliderIdx()), glider_polar_configured);
        if (!glider_polar_configured) {
            screenEvent = ScreenEvent(ScreenEvent::POLAR_CONFIG).raw;
            xQueueSend(uiEventQueue, &screenEvent, 0);
        }

        // QNH setup
        ESP_LOGI(FNAME, "Master Mode: QNH Autosetup, IAS=%3f (<50 km/h)", ias.get());
        if (airfield_elevation.get() > NO_ELEVATION) {
            // QNH autosetup
            meter_t airfield_elev = airfield_elevation.get();
            ESP_LOGI(FNAME, "Airfield Elevation = %4.1f m (Hist Level = %d)", airfield_elev, baroSensor ? baroSensor->getLevel() : 0);
            if (airfield_elev > NO_ELEVATION && alt_select.get() == ALT_BARO_SENSOR && baroSensor) {
                pascal_t qnh_auto = Units::calcQNH(baroSensor->getAVG(300), airfield_elev);
                QNH.set(qnh_auto);
                ESP_LOGI(FNAME, "Auto QNH (direkt) = %4.2f hPa", Units::pa_to_hpa(qnh_auto));
            }
        }
        else {
            // QNH adjust screen
            screenEvent = ScreenEvent(ScreenEvent::QNH_ADJUST).raw;
            xQueueSend(uiEventQueue, &screenEvent, 0);
        }

        // Ballast in use
        if (ballast_kg.get() > 0) {
            // ballast set when boot-up, get a user confirmation
            screenEvent = ScreenEvent(ScreenEvent::BALLAST_CONFIRM).raw;
            xQueueSend(uiEventQueue, &screenEvent, 0);
        }
    } else {
        if (SetupCommon::isClient()) {
            bool already_connected = false;
            Device* dev = DEVMAN->getDevice(XCVARIOFIRST_DEV);
            if (dev) {
                // device exists
                NmeaPlugin* plg = dev->_link->getNmeaPlugin(XCVSYNC_P);
                if (plg) {
                    // and initial sync got kicked
                    already_connected = static_cast<XCVSyncMsg*>(plg)->syncStarted();
                }
            }
            if (!already_connected) {
                // just sit, wait, show a little message
                MBOX->pushMessage(1, "Waiting for XCV Master");
                ESP_LOGI(FNAME, "Client Mode: Wait for Master XCVario %p", dev);
            }
        }

    }

    // Finally setup the vario filter. It needs a first valid altimeter reading to not "freak-out"
    // This is provided from the baro sensor, or from the master XCVario via CAN bus
    if ( baroSensor && teSensor && asSensor ) {
        // enforce a first reading cycle
        baroSensor->update(Clock::getMillis());
        teSensor->update(Clock::getMillis());
        asSensor->update(Clock::getMillis());
    }
    
    // TE vario "sensor" always needed, but last in line
    varioSensor = new VarioFilter();
    if ( (baroSensor && teSensor && asSensor) || SetupCommon::isClient() ) {
        varioSensor->setup();
        SensorRegistry::registerSensor(varioSensor);

        // long term thermal statistics on top of the vario history
        climbStats = new ClimbStats();
        climbStats->setup();
        SensorRegistry::registerSensor(climbStats);

        // the flight phase from the own sensors; a client has none
        if ( ! SetupCommon::isClient() ) {
            flightPhaseSensor = new FlightPhaseSensor();
            flightPhaseSensor->setup();
            SensorRegistry::registerSensor(flightPhaseSensor);
            AutoMC::setup();
        }
    }

    // apply a none default alt_select
    if ( alt_select.get() != ALT_BARO_SENSOR ) {
        SetupMenu::switch_alt_source(nullptr);
    }

    Rotary->begin();  // now accept regular user input

    // Wind calculation
    BackgroundTask::createWindResources();

    heapMark("before the vario screens");
    // Init the vario screens
    MenuRoot->initScreens();
    heapMark("vario screens");

    if (Speed2Fly.hasFlaps()) {
        Flap::theFlap();  // check on FLAP pointer further on
    }

    // enter normal operation
    xTaskCreate(&readSensors, "readSensors", 5120, NULL, 12, &ReadSensorsLoop);
    heapMark("sensor task");

    CRMOD.updateCache();  // correct initialization
    AUDIO->initVarioVoice();

    // a final check if the IMU got calibrated
#ifdef DEBUG_AND_TEST
    if ( imuSensor && (imu_reference.get() == Quaternion()) ) {
        MBOX->pushMessage(2, "Pls. calibrate AHRS for best variometer performance");
    }
#endif
}

// #include <xtensa/core-macros.h>  // for XTHAL_GET_CCOUNT

// uint32_t IRAM_ATTR cycle_count() {
//     float b = rand() % 400 - 200;
//     float a = 10.f;
//     b += My_PIf;
//     uint32_t start = XTHAL_GET_CCOUNT();
//     // asm volatile("add a4, a1, a2");
//     b = fast_roundf(b);
//     uint32_t end = XTHAL_GET_CCOUNT();
//     ESP_LOGI(FNAME, "CMP fff %f %u", b, (unsigned)(end - start));
//     b += My_PIf;
//     start = XTHAL_GET_CCOUNT();
//     b = std::roundf(b * a) / a;
//     end = XTHAL_GET_CCOUNT();
//     ESP_LOGI(FNAME, "CMP _ff %f %u", b, (unsigned)(end - start));
//     return end - start;
// }

extern "C" void  app_main(void)
{
	// global log level
	esp_log_level_set("*", ESP_LOG_INFO);

	ESP_LOGI(FNAME, "app main on core %d", xPortGetCoreID());

	// Mute audio
	AUDIO = new Audio();

	// Access to the non volatile setup
	DeviceManager::Instance(); // Create a blank DM, because on a cleard flash initSetup starts to access it.
	ESP32NVS::CreateInstance(); // NVS is needed for the SetupCommon::initSetup() to work, and to query nvs var existance
    // check on legacy nvs variables to detect a XCV pure update, before initialize the setup module.
    if (!flarm_devsetup.exists()) {
        ESP_LOGI(FNAME, "Init devices");
        gflags.first_pure_run = true;
    }
    ESP_LOGI(FNAME, "Init all NVS Setup items");
    SetupCommon::initSetup();
    Units::setAll();  // set all units according to setup

    if ( gflags.first_pure_run ) {
        ESP_LOGI(FNAME, "First pur run, do some migration work");
        int tmp;
        if ( SetupCommon::getOldInt("CANMOD", tmp) ) {
            if (tmp == 1) {
                ESP_LOGI(FNAME, "Migrate CANMOD role second");
                xcv_role.set(SECOND_ROLE);
            }
        }
    }

    // for ( int i = 0; i<3; i++) {
    //    ESP_LOGI(FNAME,"Measure add %ucount", (unsigned int)cycle_count());
    // }

    // Instance to a simple esp timer based clock
    [[maybe_unused]] Clock* MY_CLOCK = new Clock();  // no need for delete, lives all time, only static methods used

    // Figure HW revision first
    if (hardwareRevision.get() == HW_UNKNOWN) {  // per default we assume there is XCV-20
        ESP_LOGI(FNAME, "Hardware Revision unknown, set revision 2 (XCV-20)");
        hardwareRevision.set(XCVARIO_20);
        // Schedule a reboot after hardware revision got clarified
        gflags.schedule_reboot = true;
    }

    // start i2c bus 1
    i2c_master_bus_config_t config = {
        .i2c_port = I2C_NUM_1,
        .sda_io_num = GPIO_NUM_21,
        .scl_io_num = GPIO_NUM_22,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags = {
            .enable_internal_pullup = true,
            .allow_pd = false,
        },
    };
    ESP_LOGI(FNAME, "Now setup I2C bus GPIO 21/22");
    ESP_ERROR_CHECK(i2c_new_master_bus(&config, &i2c_bus));

    // probe on IMU
    imuSensor = new MpuImu();
    if (imuSensor->probe(i2c_bus)) {
        if (imuSensor->getImuType() == ImuType::MPU6050) {
            if (hardwareRevision.get() < XCVARIO_21) {
                hardwareRevision.set(XCVARIO_21);  // there is MPU6050 gyro and acceleration sensor, at least we got an XCV-21
                ESP_LOGI(FNAME, "MPU6050 detected -> hardwareRevision (XCV-21)");
            }
        } else if (imuSensor->getImuType() == ImuType::ICM20602) {
            if (hardwareRevision.get() < XCVARIO_25) {
                hardwareRevision.set(XCVARIO_25);  // there is ICM20602 gyro and acceleration sensor, at least we got an XCV-25
                ESP_LOGI(FNAME, "ICM20602 detected -> hardwareRevision (XCV-25)");
            }
        }
        if ( gflags.first_pure_run ) {
            // Set the IMU reference to default, because Pure is now on "NED"
            imuSensor->resetImuReference();
        }
        if (SetupCommon::isClient()) {
            delete imuSensor;
        }
    } else {
        ESP_LOGI(FNAME, "No MPU6050/ICM20602 detected");
        delete imuSensor;
    }

    // Init ui and screen UiEventLoop task recources
    uiEventQueue = xQueueCreate(10, sizeof(int));

    // Init of rotary
    if (hardwareRevision.get() == XCVARIO_20) {
        Rotary = new ESPRotary(GPIO_NUM_4, GPIO_NUM_2, GPIO_NUM_0);  // XCV-20 uses GPIO_2 for Rotary
    } else {
        Rotary = new ESPRotary(GPIO_NUM_39, GPIO_NUM_36, GPIO_NUM_0);
    }

#ifdef Math_Test // Todo need more unit test code
    for (float v = 1.1; v>0.9; ) {
        if ( floatEqualFast(v, 1.0f) ) {
            ESP_LOGI(FNAME,"equal test %f == 1.0f", v);
            break;
        }
        v -= 0.000001;
    }
#endif
#ifdef Quaternionen_Test
    Quaternion::quaternionen_test();
#endif
#ifdef WMM_Test
    WMM_Model::geomag_test();
#endif
    system_startup(0);

    Rotary->updateRotDir();  // Update Rotary direction after XCVario hardware has been detected
    vTaskDelete(NULL);
}
