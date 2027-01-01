/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "SubMenuDevices.h"

#include "InterfaceCtrl.h"
#include "primitive/SetupMenu.h"
#include "primitive/SetupMenuSelect.h"
#include "primitive/SetupMenuChar.h"
#include "primitive/SetupMenuValFloat.h"
#include "primitive/SetupAction.h"
#include "primitive/SetupMenuDisplay.h"
#include "specific/DataMonitor.h"
#include "SubMenuCompassWind.h"
#include "SubMenuFlap.h"
#include "Capability.h"
#include "comm/DeviceMgr.h"
#include "comm/CanBus.h"
#include "comm/SerialLine.h"
#include "comm/WifiApSta.h"
#include "protocol/NMEA.h"
#include "sensor/SensorBase.h"
#include "sensor/adc/GearSens.h"
#include "sensor.h"
#include "logdefnone.h"

#include <esp_wifi.h>

#include <string_view>

static DeviceId new_device;
static InterfaceId new_interface;
static ProtocolType new_flavor = XCVARIO_P;
static std::string device_details;

//
// Navi flavors
//
static constexpr std::array<ProtocolType, 5> all_flavors = { XCVARIO_P, OPENVARIO_P, BORGELT_P, CAMBRIDGE_P, SEEYOU_P };
static int getFlvEnumFromProto(ProtocolType ptyp)
{
    for (int i=0; i<all_flavors.size(); i++) {
        if ( all_flavors[i] == ptyp ) {
            return i;
        }
    }
    return 0; // default to XCVARIO_P
}

//
// Device special menus
//
static int gear_logic_act(SetupMenuSelect *p)
{
    bool inv = p->getSelect() != 0;
    ESP_LOGI(FNAME, "Gear signal inverted: %d", inv);
    Device *geardev = DEVMAN->getDevice(GEAR_SENS_DEV);
    if ( gearSensor && geardev ) {
        gearSensor->setInverted(inv);
        geardev->_protos = {(uint8_t)inv};
        const DeviceAttributes &da = DEVMAN->getDevAttr(GEAR_SENS_DEV);
        if ( da.nvsetup ) {
            da.nvsetup->set(geardev->getNvsData(), false, false);
        }
    }
    return 0;
}
static void create_menu_gear_dev(SetupMenu *top)
{
    SetupMenuSelect *logic = new SetupMenuSelect("Signal Logic", RST_NONE, gear_logic_act);
    logic->addEntry("Active high"); // a high signal (> 2V) starts the alarm
    logic->addEntry("Active low");  // a low signal (< 1V) starts the alarm
    logic->setHelp("Signal level on S2 pin 6 that raises the gear alarm");
    logic->setSelect((gearSensor && gearSensor->isInverted()) ? 1 : 0);
    top->addEntry(logic);
}

// Navi: optional AHRS sentences, only sent to the navi, only with an AHRS on board
static bool isNavi(DeviceId did)
{
    return did == NAVI_DEV || did == NAVI2_DEV;
}
// each navi gets the Flarm data through its own Flarm consumer on the same interface
static DeviceId pairedFlarmHost(DeviceId did)
{
    return did == NAVI2_DEV ? FLARM_HOST2_DEV : FLARM_HOST_DEV;
}

static void create_menu_navi_dev(SetupMenu *top)
{
    if ( ! XcvCaps::haveCap(XcvCaps::AHRS_CAP) ) {
        return;
    }
    SetupMenuSelect *rpyl = new SetupMenuSelect("AHRS RPYL", RST_NONE, nullptr, &ahrs_rpyl_nmea);
    top->addEntry(rpyl);
    rpyl->setHelp("Send LEVIL AHRS like $RPYL sentence for artifical horizon");
    rpyl->mkEnable();

    SetupMenuSelect *araw = new SetupMenuSelect("AHRS RAW", RST_NONE, nullptr, &ahrs_raw_data);
    top->addEntry(araw);
    araw->setHelp("Send RAW AHRS gyro and accelerator data in XCV,G..,A.. format");
    araw->mkEnable();
}

static SetupMenu::SetupMenuCreator_t get_dev_menu_creator(DeviceId did)
{
    if ( did == MAGLEG_DEV ) {
        return create_menu_compass_dev;
    }
    else if ( did == FLAP_SENS_DEV ) {
        return create_menu_flap_dev;
    }
    else if ( did == GEAR_SENS_DEV ) {
        return create_menu_gear_dev;
    }
    else if ( isNavi(did) ) {
        return create_menu_navi_dev;
    }
    return nullptr;
}


//
// Interfaces
//
static void connected_devices_menu_create_wifi(SetupMenu *top);
static void connected_devices_menu_create_bluetooth(SetupMenu *top);
static void connected_devices_menu_create_interfaceSX(SetupMenu *top);
static void connected_devices_menu_create_interfaceCAN(SetupMenu *top);
static void connected_devices_menu_create_empty_conf(SetupMenu *top);

static SetupMenu::SetupMenuCreator_t get_itf_menu_creator(InterfaceId iid)
{
    if ( iid == WIFI_APSTA ) {
        return connected_devices_menu_create_wifi;
    }
    else if ( iid == BT_SPP || iid == BT_LE ) {
        return connected_devices_menu_create_bluetooth;
    }
    else if ( iid == S1_RS232 ) {
        return connected_devices_menu_create_interfaceSX;
    }
    else if ( iid == S2_RS232 ) {
        return connected_devices_menu_create_interfaceSX;
    }
    else if ( iid == CAN_BUS ) {
        return connected_devices_menu_create_interfaceCAN;
    }
    else if ( iid == OW_BUS ) {
        return connected_devices_menu_create_empty_conf;
    }
    else if ( iid == S2_PIN6 ) {
        return connected_devices_menu_create_empty_conf;
    }
    return nullptr;
}

static const char* baudLbl[] = {"2400 baud", "4800 baud", "9600 baud", "19200 baud", "38400 baud", "57600 baud", "115200 baud" };
static const char* varBaudLbl[] = {"Var 2400", "Var 4800", "Var 9600", "Var 19200", "Var 38400", "Var 57600", "Var 115200" };
static const char* detectOnceLbl = "Detect Once";
static const char* variableLbl = "Variable";
static const char* canLbl[] = {"", "250 kbit", "500 kbit", "1000 kbit" };
const char* get_itf_buzz(InterfaceId iid)
{
    if ( iid == WIFI_APSTA || iid == BT_SPP || iid == BT_LE ) {
        ESP_LOGI(FNAME, "Custom ID buzz: %s", custom_wireless_id.get().id);
        t_tenchar_id *ptr = (t_tenchar_id *)custom_wireless_id.getPtr();
        return (char *)(ptr->id);
    }
    else if ( iid == S1_RS232 || iid == S2_RS232 ) {
        SerialLine *sx = (iid == S1_RS232) ? S1 : S2;
        SetupNG<int> &speed = (iid == S1_RS232) ? serial1_speed : serial2_speed;
        if ( sx && sx->baudDetecting() ) {
            return sx->getBaudMode() == BAUD_MODE_VARIABLE ? varBaudLbl[sx->getBaud()] : detectOnceLbl;
        }
        return baudLbl[ speed.get() ];
    }
    else if ( iid == CAN_BUS ) {
        return canLbl[can_speed.get()];
    }
    return nullptr;
}


//
// menu actions
//
static int update_wifi_power(SetupMenuValFloat *p)
{
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(int(p->get() * 80.0 / 100.0)));
    return 0;
}

static int update_id(SetupMenuChar *p) {
	ESP_LOGI(FNAME,"New id %s", p->value());
	char id[10] = { 0 };
	strncpy(id, p->value(), 10);
	id[9] = '\0'; // ensure null termination
	custom_wireless_id.set(id);
    custom_wireless_id.setDirty();
	return 0;
}

static void options_menu_custom_id(SetupMenu *top)
{
    SetupMenuChar *cusid = new SetupMenuChar("My Id -", "0A#", 6, RST_NONE, update_id, custom_wireless_id.get().id);
    cusid->setHelp("Select custom ID (SSID) for wireless BT (or WIFI) interface, e.g. D-1234. Restart device to activate");
    top->addEntry(cusid);
}

static void connected_devices_menu_create_wifi(SetupMenu *top)
{
    SetupMenuValFloat *wifip = new SetupMenuValFloat("WIFI Power", "%", update_wifi_power, &wifi_max_power);
    wifip->setPrecision(0);
    wifip->setHelp("Maximum Wifi Power to be used 10..100% or 2..20dBm");
    top->addEntry(wifip);

    options_menu_custom_id(top);
}

static void connected_devices_menu_create_bluetooth(SetupMenu *top)
{
    options_menu_custom_id(top);
}

static int update_sX_baud(SetupMenuSelect *p)
{
    ESP_LOGI(FNAME, "Select baudrate: %d", p->getSelect());
    int sx = p->getParent()->getContId();
    SerialLine *line = (sx==S1_RS232) ? S1 : S2;
    int sel = p->getSelect();
    if ( sel <= BAUD_115200 ) {
        line->setBaud((e_baud)sel); // 0: 2400, 1:4800, etc
    } else {
        line->setBaudMode((e_baud_mode)(sel - BAUD_115200));
    }
    p->getParent()->setBuzzword(get_itf_buzz(InterfaceId(sx)));
    return 0;
}

static int update_sX_pol(SetupMenuSelect *p)
{
    ESP_LOGI(FNAME, "Select RX/TX polarity: %d", p->getSelect());
    int sx = p->getParent()->getContId();
    ((sx==S1_RS232) ? S1 : S2)->setLineInverse(p->getSelect()); // 0 off, 1 invers or TTL (always both, RX/TX)
    return 0;
}

static int update_sX_pin(SetupMenuSelect *p)
{
    ESP_LOGI(FNAME, "Select Pin Swap: %d", p->getSelect());
    int sx = p->getParent()->getContId();
    ((sx==S1_RS232) ? S1 : S2)->setPinSwap(p->getSelect()); // 0 normal (3:TX 4:RX), 1 swapped (3:RX 4:TX)
    return 0;
}

static int update_sX_txena(SetupMenuSelect *p)
{
    ESP_LOGI(FNAME, "Select TX Enable: %d", p->getSelect());
    int sx = p->getParent()->getContId();
    ((sx==S1_RS232) ? S1 : S2)->setTxOn(p->getSelect()); // 0 RO Listener, 1 TX enabled
    return 0;
}


static void connected_devices_menu_create_interfaceSX(SetupMenu *top)
{
    int sx = top->getContId();

    if ( top->getNrChilds() == 0 ) {
        top->setDynContent();

        SetupMenuSelect *sXspeed = new SetupMenuSelect("Baudrate", RST_NONE, update_sX_baud);
        sXspeed->setHelp("Detect Once finds the rate from valid NMEA and keeps it, Variable follows later changes. NMEA only");
        sXspeed->addEntry(baudLbl[0]);
        sXspeed->addEntry(baudLbl[1]);
        sXspeed->addEntry(baudLbl[2]);
        sXspeed->addEntry(baudLbl[3]);
        sXspeed->addEntry(baudLbl[4]);
        sXspeed->addEntry(baudLbl[5]);
        sXspeed->addEntry(baudLbl[6]);
        top->addEntry(sXspeed);

        SetupMenuSelect *stxi2 = new SetupMenuSelect("Signaling", RST_NONE, update_sX_pol, &serial1_ttl_signals);
        stxi2->setHelp("Logical '1' is a negative voltage in RS232 Standard, a positive voltage in RS232 TTL");
        stxi2->addEntry("RS232 Standard");
        stxi2->addEntry("RS232 TTL");
        top->addEntry(stxi2);

        SetupMenuSelect *srxtw2 = new SetupMenuSelect("Swap RX/TX", RST_NONE, update_sX_pin, &serial1_pin_swap);
        srxtw2->setHelp("Option to swap RX and TX line, a Flarm needs Normal, a Navi usually swapped.");
        srxtw2->addEntry("Normal");
        srxtw2->addEntry("Swapped");
        top->addEntry(srxtw2);

        SetupMenuSelect *stxdis1 = new SetupMenuSelect("TX line", RST_NONE, update_sX_txena, &serial1_tx_enable);
        stxdis1->setHelp("Option to listen only on the RX line, disables TX line to receive only data");
        stxdis1->mkEnable();
        top->addEntry(stxdis1);
    }
    SerialLine *line = (sx==S1_RS232) ? S1 : S2;
    SetupMenuSelect *speed = static_cast<SetupMenuSelect*>(top->getEntry(0));
    speed->delEntry(detectOnceLbl);
    speed->delEntry(variableLbl);
    if ( line->baudDetectApplicable() ) {
        speed->addEntry(detectOnceLbl);
        speed->addEntry(variableLbl);
    }
    speed->setSelect( line->baudDetecting() ? BAUD_115200 + line->getBaudMode()
                                             : ((sx==S1_RS232) ? serial1_speed : serial2_speed).get() );
    static_cast<SetupMenuSelect*>(top->getEntry(1))->setNvsVar( (sx==S1_RS232) ? &serial1_ttl_signals : &serial2_ttl_signals );
    static_cast<SetupMenuSelect*>(top->getEntry(2))->setNvsVar( (sx==S1_RS232) ? &serial1_pin_swap : &serial2_pin_swap );
    static_cast<SetupMenuSelect*>(top->getEntry(3))->setNvsVar( (sx==S1_RS232) ? &serial1_tx_enable : &serial2_tx_enable );
}


static int update_can_datarate(SetupMenuSelect *p)
{
    ESP_LOGI(FNAME, "New CAN data rate: %d", p->getSelect());
    CAN->ConfigureIntf(1);
    p->getParent()->setBuzzword(canLbl[can_speed.get()]);
    return 0;
}

void connected_devices_menu_create_interfaceCAN(SetupMenu *top)
{
    SetupMenuSelect *canmode = new SetupMenuSelect("Datarate", RST_NONE, update_can_datarate, &can_speed);
    top->addEntry(canmode);
    canmode->setHelp("Datarate on high speed serial CAN interace in kbit per second");
    canmode->addEntry("250 kbit", CAN_SPEED_250KBIT);
    canmode->addEntry("500 kbit", CAN_SPEED_500KBIT);
    canmode->addEntry("1000 kbit (default)", CAN_SPEED_1MBIT);
}

void connected_devices_menu_create_empty_conf(SetupMenu *top)
{
    top->lock();
    top->setHelp("This interface has no config");
}


//
// Devices
//

// return value != 0 if restart is needed
static uint8_t remove_dev(DeviceId did)
{
    uint8_t ret = 0;
    InterfaceId iid = NO_PHY;
    Device *rmdev = DEVMAN->getDevice(did);
    if ( rmdev ) {
        iid = rmdev->_itf->getId();
    }
    ESP_LOGI(FNAME, "remove %d", did);
    ret = DEVMAN->removeDevice(did, true);
    XcvCaps::updateCapsFromDev(did, false);
    if ( isNavi(did) ) {
        // remove a flarm host on the same itf
        const DeviceId fhid = pairedFlarmHost(did);
        Device *fhdev = DEVMAN->getDevice(fhid);
        if ( fhdev && fhdev->_itf->getId() == iid ) {
            ESP_LOGI(FNAME,"Remove Flarm Host %d", fhid);
            // remove the flarm host
            ret |= remove_dev(fhid);
        }
    }
    return ret;
}

static int remove_device(SetupMenuSelect *p)
{
    if ( p->getSelect() == 1 ) {
        DeviceId did = (DeviceId)p->getParent()->getContId(); // dev id to remove
        uint8_t ret = remove_dev(did);
        if ( ret ) {
            // restart needed
            p->scheduleReboot(ret);
        }
        p->getParent()->getParent()->setDirty();
    }

    p->setTerminateMenu();
    p->setSelect(0);
    return 0;
}

///////////////////////////
// Add Devices
static int select_interface_action(SetupMenuSelect *p);

static int select_device_action(SetupMenuSelect *p)
{
    ESP_LOGI(FNAME,"action did %d", p->getValue());
    SetupMenu *top = p->getParent();
    // memorize and lock the device selector
    new_device = (DeviceId)p->getValue();
    if ( new_device == NO_DEVICE ) {
        return 0;
    }
    p->lock();

    if ( isNavi(new_device) ) {
        // need the navi flavor input, default to current nvs setup
        SetupMenuSelect *flavor = static_cast<SetupMenuSelect*>(top->getEntry(1));
        flavor->delAllEntries();
        for ( ProtocolType p : all_flavors ) {
            flavor->addEntry(DeviceManager::getPrtclName(p).data(), p);
        }
        flavor->unlock();
        flavor->setSelect(getFlvEnumFromProto(new_flavor));
        top->setHighlight(1);
    }
    else {
        top->setHighlight(3);
    }

    SetupMenuSelect *interface = static_cast<SetupMenuSelect*>(top->getEntry(3));
    const DeviceAttributes &dattr = DeviceManager::getDevAttr(new_device);
    interface->delAllEntries();
    interface->addEntry("select one", NO_PHY);
    const PackedInt5Array &tmp = dattr.itfs;
    ESP_LOGI(FNAME,"List Itfs raw %x", (unsigned)tmp.data);
    bool radio_pending = false; // the other radio is unused, but still running until the restart
    // the two navis on different interfaces: on a shared one they would get the same stream twice
    InterfaceId other_navi_itf = NO_PHY;
    if ( isNavi(new_device) ) {
        const Device *other = DEVMAN->getDevice(new_device == NAVI_DEV ? NAVI2_DEV : NAVI_DEV);
        if ( other && other->_itf ) {
            other_navi_itf = other->_itf->getId();
        }
    }
    for (int i=0; i<tmp.maxSize; ++i) {
        InterfaceId iid = tmp.itf(i);
        ESP_LOGI(FNAME,"Itf id %d", iid);
        if ( iid != NO_PHY && iid == other_navi_itf ) {
            continue;
        }
        if ( iid != NO_PHY && DEVMAN->isAvail(iid) ) {
            interface->addEntry(DeviceManager::getItfName(iid).data(), iid);
        }
        else if ( (iid == BT_SPP || iid == BT_LE) && !DEVMAN->isIntf(WIFI_APSTA) ) {
            radio_pending = true;
        }
        else if ( iid == WIFI_APSTA && !DEVMAN->isIntf(BT_SPP) && !DEVMAN->isIntf(BT_LE) ) {
            radio_pending = true;
        }
    }
    interface->setHelp(radio_pending ? "WiFi and BT exclude each other, restart to offer the other one" : nullptr);
    if ( interface->numEntries() == 1 ) {
        interface->delAllEntries();
        interface->addEntry("---", NO_PHY);
    }
    else if ( interface->numEntries() == 2 ) {
        interface->setSelect(1); // there is no actual choice to be made
        return select_interface_action(interface);
    }
    interface->unlock();
    return 0;
}
static int select_flavor_action(SetupMenuSelect *p)
{
    SetupMenu *top = p->getParent();
    new_flavor = (ProtocolType)p->getValue();
    top->setHighlight(3);
    return 0;
}
int select_interface_action(SetupMenuSelect *p)
{
    SetupMenu *top = p->getParent();
    // memorize interface
    new_interface = (InterfaceId)p->getValue();
    ESP_LOGI(FNAME, "nr childs %s: %d", top->getTitle(), top->getNrChilds());
    SetupMenuSelect *confirm = static_cast<SetupMenuSelect*>(top->getEntry(4));
    if ( new_device > 0 && new_interface > 0) {
        confirm->unlock();
        top->highlightLast();
    }
    else {
        confirm->lock();
    }
    return 0;
}
static uint8_t create_dev(DeviceId did, InterfaceId iid)
{
    ESP_LOGI(FNAME,"create dev id %d interface id %d", did, iid);

    // get default protocols and port
    const DeviceAttributes &da = DeviceManager::getDevAttr(did, iid);
    ESP_LOGI(FNAME,"dev attr name %s", da.name.data());
    ESP_LOGI(FNAME,"dev attr nr of protos %d nr of itfs %d", da.prcols.getExtra(), da.itfs.getExtra());

    Device* dev = nullptr;
    if ( da.prcols.getExtra() > 0 ) {
        for (int i=0; i<da.prcols.getExtra(); ++i) {
            ProtocolType pid = da.prcols.proto(i);
            if ( isNavi(did) ) {
                // this does only work for one protocol (!)
                pid = new_flavor; // navi flavor, override protocol table
            }
            if ( pid != NO_ONE ) {
                ESP_LOGI(FNAME,"add protocol %d for device id %d", pid, did);
                dev = DEVMAN->addDevice(did, pid, da.port, da.port, iid, true);
            }
        }
    }
    else {
        // no protocol, just add device (eg OW temp sensor)
        dev = DEVMAN->addDevice(did, NO_ONE, da.port, da.port, iid, true);
    }
    if ( dev ) {
        ESP_LOGI(FNAME, "Created device %d on itf %d", did, iid);
        XcvCaps::updateCapsFromDev(did, true);
        if ( iid == BT_SPP || iid == BT_LE ) return RESTART_BT_CHANGE;
        if ( iid == WIFI_APSTA ) return RESTART_WIFI_CHANGE;
    }
    return 0;
}
static int create_device_action(SetupMenuSelect *p)
{
    if ( p->getSelect() == 1 ) {
        // Confirmed
        if ( ! DEVMAN->isIntf(new_interface) ) { // check if interface is not yet created
            // Enforce the proper interface configuration then
            DeviceManager::EnforceIntfConfig(new_interface, new_device);
        }
        uint8_t ret = create_dev(new_device, new_interface);
        // make sure there is a flarm host for any navi 
        if ( isNavi(new_device) ) {
            ret |= create_dev(pairedFlarmHost(new_device), new_interface);
        }
        if ( ret == RESTART_SCHEDULED ) {
            p->scheduleReboot();
        } else {
            p->unscheduleReboot(ret); // option to clear a previous scheduled reboot
        }
        p->getParent()->getParent()->setDirty();
    }
    p->setTerminateMenu();
    p->setSelect(0); // reset to cancel
    return 0;
}
static void connected_devices_menu_add_device(SetupMenu *top) // dynamic!
{
    ESP_LOGI(FNAME,"Create new device menu");
    SetupMenuSelect *ndev = static_cast<SetupMenuSelect*>(top->getEntry(0));
    SetupMenuSelect *flavor = static_cast<SetupMenuSelect*>(top->getEntry(1));
    if ( ! ndev ) {
        top->setDynContent();
        ndev = new SetupMenuSelect("Device", RST_NONE, select_device_action);
        top->addEntry(ndev);
        // flavor
        flavor = new SetupMenuSelect("Flavor", RST_NONE, select_flavor_action);
        top->addEntry(flavor);
        // section header
        top->addEntry(new SetupMenuHeader("connected to:"));
    }
    else {
        ndev->delAllEntries();
        flavor->delAllEntries();
    }
    // navi flavor always a locked and empty select menu
    flavor->addEntry("---", 0);
    flavor->lock();

    // list all available devices for configuration
    ndev->addEntry("select one", NO_DEVICE);
    for ( auto did : DeviceManager::allKnownDevs() ) {
        ESP_LOGI(FNAME,"Dev %d", did);
        const DeviceAttributes &da = DeviceManager::getDevAttr(did);
        ESP_LOGI(FNAME,"Itf %lx Prot %lx Flags %x", (unsigned long)(da.itfs.data), (unsigned long)(da.prcols.data), (unsigned int)(da.flags));
        // ESP_LOGI(FNAME,"Criteria: Sel %d Role %d rDep %d DEV %d multi %d", da.isSelectable(), xcv_role.get(), da.getRoleDep(), DEVMAN->getDevice(did)!=nullptr, da.multipleConf);
        if ( da.isSelectable() && da.roleFit(xcv_role.get()) && (!DEVMAN->getDevice(did) || da.multipleConf) ) {
            // ESP_LOGI(FNAME,"Add device %d", did);
            ndev->addEntry(da.name.data(), did);
        }
    }
    if ( ndev->numEntries() == 1 ) {
        ndev->delAllEntries();
        ndev->addEntry("---", NO_DEVICE);
    }
    ndev->unlock();

    // create/get&empty interfaces list
    SetupMenuSelect *interface = static_cast<SetupMenuSelect*>(top->getEntry(3));
    SetupMenuSelect *confirm = static_cast<SetupMenuSelect*>(top->getEntry(4));
    if ( ! interface ) {
        interface = new SetupMenuSelect("Interface", RST_NONE, select_interface_action);
        top->addEntry(interface);
        confirm = new SetupMenuSelect("Create it", RST_NONE, create_device_action);
        confirm->mkConfirm();
        top->addEntry(confirm);
    }
    else {
        interface->delAllEntries();
    }
    interface->addEntry("---", NO_PHY);
    interface->lock();
    // confirmation
    confirm->lock();
    new_device = NO_DEVICE;
    new_interface = NO_PHY;
    top->highlightFirst();
}

/////////////////////////////////
// Device Details
static int start_dm_action(SetupAction* p)
{
    DataMonitor *dm = new DataMonitor();
    dm->start(p, (ItfTarget)p->getCode());
    return 1;
}
static void connected_devices_menu_device(SetupMenu *top) // dynamic!
{
    DeviceId did = (DeviceId)top->getContId();
    Device *dev = DEVMAN->getDevice(did);
    if ( top->getNrChilds() == 0 ) {
        top->setDynContent();

        // the device special
        SetupMenu::SetupMenuCreator_t smc = get_dev_menu_creator(did);
        if ( smc ) {
            // add it straight into this menu
            (*smc)(top);
        }

        // the interface
        smc = get_itf_menu_creator(dev->_itf->getId());
        if ( smc ) {
            SetupMenu *itf = new SetupMenu(DEVMAN->getItfName(dev->_itf->getId()).data(), smc, dev->_itf->getId());
            itf->setBuzzword(get_itf_buzz(dev->_itf->getId()));
            top->addEntry(itf);
        }

        // all the data links to monitor
        if ( dev->_link ) {
            std::string tmp;
            int lport = dev->_link->getPort();
            tmp = "Data Monitor";
            if ( ! dev->_itf->isOneToOne() ) {
                tmp += " port: " + std::to_string(lport);
            }
            SetupAction *monitor = new SetupAction(tmp.c_str(), start_dm_action, (int)dev->_link->getTarget().raw);
            top->addEntry(monitor);
#ifndef DEBUG_AND_TEST
            if ( airborne.get() && !gflags.expert ) {
                monitor->setHelp("Disabled while flying");
                monitor->lock();
            }
#endif
            for ( int sp : dev->_link->getAllSendPorts() ) {
                if ( sp != lport ) {
                    tmp = "Data Monitor port: " + std::to_string(sp);
                    SetupAction *monitor = new SetupAction(tmp.c_str(), start_dm_action, (int)ItfTarget(dev->_itf->getId(), sp).raw);
                    top->addEntry(monitor);
#ifndef DEBUG_AND_TEST
                    if ( airborne.get() && !gflags.expert ) {
                        monitor->setHelp("Disabled while flying");
                        monitor->lock();
                    }
#endif
                }
            }
        }

        // remove device
        SetupMenuSelect *remove = new SetupMenuSelect("Remove device", RST_NONE, remove_device);
        remove->mkConfirm();
        top->addEntry(remove);
    }

    // auto baud locks while the menu exists
    std::string_view itfname = DEVMAN->getItfName(dev->_itf->getId());
    for ( int i = 0; i < top->getNrChilds(); i++ ) {
        MenuEntry *e = top->getEntry(i);
        if ( !e->isLeaf() && itfname == e->getTitle() ) {
            static_cast<SetupMenu*>(e)->setBuzzword(get_itf_buzz(dev->_itf->getId()));
        }
    }

    // list protocols
    if ( dev->_link ) {
        device_details.assign("Protocols on ");
        device_details += dev->_itf->getStringId();
        device_details += ": ";
        NmeaPrtcl *nmea = dev->_link->getNmea();
        if ( nmea ) {
            const std::vector<NmeaPlugin *> plglist = nmea->getAllPlugs();
            for (auto it : plglist) {
                if ( it != *plglist.begin() ) {
                    device_details += ", ";
                }
                std::string_view tmp = DeviceManager::getPrtclName(it->getPtyp());
                device_details += tmp.data();
            }
        }
        ProtocolItf *binary = dev->_link->getBinary();
        if ( binary ) {
            device_details += "; ";
            std::string_view tmp = DeviceManager::getPrtclName(binary->getProtocolId());
            device_details += tmp.data();
        }
    }
    else if ( dev->_sensor ) {
        // no link, maybe a sensor only bus/devices
        device_details.assign("Sensors on ");
        device_details += dev->_itf->getStringId();
        device_details += ": ";
        device_details += dev->_sensor->name();
    }
    else {
        device_details.clear();
    }
    top->setHelp(device_details.c_str());
    top->setNeverInline();
}

///////////////////////////////////
// Connected Devices
void system_menu_connected_devices(SetupMenu *top) // dynamic!
{
    SetupMenu *adddev = static_cast<SetupMenu*>(top->getEntry(0));
    if ( ! adddev ) {
        top->setDynContent();
        adddev = new SetupMenu("Add Device", connected_devices_menu_add_device);
        adddev->setHelp("Get XCVario to know about your devices, it will handle data routing automatically");
        top->addEntry(adddev);
    }

    MenuEntry *ent = top->getEntry(1);
    while ( ent ) {
        top->delEntry(ent);
        ent = top->getEntry(1);
    }
    // List all configured devices
    for ( auto dev : DEVMAN->allDevs() ) {
        std::string_view dnam = DeviceManager::getDevName(dev->_id);
        if ( ! dnam.empty() ) {
            SetupMenu *devmenu = new SetupMenu(dnam.data(), connected_devices_menu_device, dev->_id);
            devmenu->setBuzzword(dev->_itf->getStringId());
            top->addEntry(devmenu);
        }
    }
}

void free_connected_devices_menu()
{
    device_details.clear();
    device_details.shrink_to_fit();
}
