/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "FlarmMsg.h"
#include "protocol/FlarmBin.h"
#include "protocol/nmea/XCVSimMsg.h"
#include "driver/time/Clock.h"
#include "Flarm.h"
#include "screen/UiEvents.h"
#include "screen/DrawDisplay.h"
#include "sensor.h"
#include "sensor/SensorMgr.h"
#include "sensor/mag/MagVSensor.h"
#include "sensor/temp/TempVSensor.h"
#include "core/VarioFilter.h"
#include "sensor/adc/FlapSens.h"
#include "sensor/imu/FlightAHRS.h"
#include "screen/MessageBox.h"
#include "comm/DeviceMgr.h"
#include "comm/OneWireBus.h"
#include "setup/SetupNG.h"
#include "protocol/nmea_util.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "logdefnone.h"


static uint8_t status_ok = false;


// FLARM gives the bearing from the own ground track, a display at the end of the chain gets it from the nose
void FlarmMsg::patchDisplayFrame(std::string &f)
{
    if ( f.compare(0, 7, "$PFLAU,") != 0 ) {
        return;
    }
    const float wca_deg = Units::rad_to_deg(heading_wca.get());
    if ( ! (std::fabs(wca_deg) >= 1.f) ) {
        return;
    }
    // the sixth field, <RelativeBearing>, is empty without a target
    size_t b = 0;
    for ( int i = 0; i < 6; i++ ) {
        b = f.find(',', b);
        if ( b == std::string::npos ) {
            return;
        }
        b++;
    }
    const size_t e = f.find_first_of(",*", b);
    if ( e == std::string::npos || e == b ) {
        return;
    }
    int bearing = (int)std::lround(atoi(f.c_str() + b) - wca_deg);
    bearing = ((bearing + 180) % 360 + 360) % 360 - 180;
    char num[8];
    snprintf(num, sizeof(num), "%d", bearing);
    f.replace(b, e - b, num);

    const size_t star = f.find('*');
    if ( star == std::string::npos || star + 3 > f.size() ) {
        return;
    }
    f.replace(star + 1, 2, NMEA::CheckSum(f.c_str()));
}


// The FLARM protocol parser.
//
// Supported messages:
// PFLAA,<AlarmLevel>,<RelativeNorth>,<RelativeEast>,<RelativeVertical>,<IDType>,<ID>,<Track>,<TurnRate>,<GroundSpeed>,<ClimbRate>,<AcftType>[,<NoTrack>[,<Source>,<RSSI>]]
// PFLAE,<QueryType>,<Severity>,<ErrorCode>[,<Message>]
// PFLAU,<RX>,<TX>,<GPS>,<Power>,<AlarmLevel>,<RelativeBearing>,<AlarmType>,<RelativeVertical>,<RelativeDistance>[,<ID>]
// PFLAX,A*2E

FlarmMsg::FlarmMsg(NmeaPrtcl &nr) :
    NmeaPlugin(nr, FLARM_P, false)
{
    _nmeaRef.setDefaultAction(DO_ROUTING);
}

// PFLAA,<AlarmLevel>,<RelativeNorth>,<RelativeEast>,<RelativeVertical>,<IDType>,<ID>,<Track>,<TurnRate>,<GroundSpeed>,<ClimbRate>,<AcftType>
// e.g.
// $PFLAA,0,-1234,1234,220,2,DD8F12,180,,30,-1.4,1*
dl_action_t FlarmMsg::parsePFLAA(NmeaPlugin *plg)
{
    ESP_LOGD(FNAME, "parsePFLAA");
    return DO_ROUTING;
}


// PFLAE,<QueryType>,<Severity>,<ErrorCode>[,<Message>]
//
// <QueryType> R = request FLARM to send status and error codes; other parameters should then be omitted
//         A = FLARM sends status (requested and spontaneous)
// <Severity> Decimal integer value. Range: from 0 to 3.
//         0 = no error, i.e. normal operation. Disregard other parameters.
//         1 = information only, i.e. normal operation
//         2 = functionality may be reduced
//         3 = fatal problem, device will not work
// <ErrorCode> Hexadecimal value. Range: from 0 to FFF. Error codes:
//         11 = Firmware expired (requires valid GPS information, i.e. will not be available in the first minute or so after power-on)
//         12 = Firmware update error
//         21 = Power (e.g. voltage < 8V)
//         22 = UI error
//         23 = Audio error
//         24 = ADC error
//         25 = SD card error
//         26 = USB error
//         27 = LED error
//         28 = EEPROM error
//         29 = General hardware error
//         2A = Transponder receiver Mode-C/S/ADS-B unserviceable
//         2B = EEPROM error
//         2C = GPIO error
//         31 = GPS communication
//         32 = Configuration of GPS module
//         33 = GPS antenna
//         41 = RF communication
//         42 = Another FLARM device with the same radio ID is being received. Alarms are suppressed for the relevant device.
//         43 = Wrong ICAO 24-bit address or radio ID
//         51 = Communication
//         61 = Flash memory
//         71 = Pressure sensor
//         81 = Obstacle database (e.g. incorrect file type)
//         82 = Obstacle database expired.
//         91 = Flight recorder
//         93 = Engine-noise recording not possible
//         94 = Range analyzer
//         A1 = Configuration error, e.g. while reading
//         flarmcfg.txt from SD/USB.
//         B1 = Invalid obstacle database license (e.g. wrong
//         serial number)
//         B2 = Invalid IGC feature license
//         B3 = Invalid AUD feature license
//         B4 = Invalid ENL feature license
//         B5 = Invalid RFB feature license
//         B6 = Invalid TIS feature license
//         100 = Generic error
//         101 = Flash File System error
//         110 = Failure updating firmware of external display
//         120 = Device is operated outside the designated region. The device does not work.
//         F1 = Other
// <Message> Field is omitted if data port version <7 or if DEVTYPE = Flarm04.
//         String. Maximum 40 ASCII characters. Textual description of the error in English. The field may be empty.

dl_action_t FlarmMsg::parsePFLAE(NmeaPlugin *plg)
{
    ESP_LOGD(FNAME, "parsePFLAE");
    ProtocolState *sm = plg->getNMEA().getSM();
    const std::vector<int> *word = &sm->_word_start;

    if ( word->size() >= 3
        && sm->_frame.at(word->at(0)) == 'A'
        && sm->_frame.at(word->at(1)) == '0'
        && sm->_frame.at(word->at(2)) == '0' )
    {
        ESP_LOGI(FNAME, "got PFLAE");
    }
    return DO_ROUTING;
}


// PFLAU,<RX>,<TX>,<GPS>,<Power>,<AlarmLevel>,<RelativeBearing>,<AlarmType>,<RelativeVertical>,<HorizontalDistance>,<ID>
//  $PFLAU,3,1,2,1,2,-30,2,-32,755*FLARM is working properly and currently receives 3 other aircraft.
//  The most dangerous of these aircraft is at 11 o’clock, position 32m below and 755m away. It is a level 2 alarm
//
// <AcftType>
// 0 = unknown
// 1 = glider / motor glider
// 2 = tow / tug plane
// 3 = helicopter / rotorcraft
// 4 = skydiver
// 5 = drop plane for skydivers
// 6 = hang glider (hard)
// 7 = paraglider (soft)
// 8 = aircraft with reciprocating engine(s)
// 9 = aircraft with jet/turboprop engine(s)
// A = unknown
// B = balloon
// C = airship
// D = unmanned aerial vehicle (UAV)
// E = unknown
// F = static object
//
dl_action_t FlarmMsg::parsePFLAU(NmeaPlugin *plg)
{
    ESP_LOGI(FNAME,"parsePFLAU");
    ProtocolState *sm = plg->getNMEA().getSM();
    const std::vector<int> *word = &sm->_word_start;
    if ( word->size() < 9 ) {
        return NOACTION;
    }

    const char *s = sm->_frame.c_str();
    Flarm::RX          = atoi(s + word->at(0));
    Flarm::TX          = atoi(s + word->at(1));
    Flarm::GPS         = atoi(s + word->at(2));
    Flarm::Power       = atoi(s + word->at(3));
    Flarm::AlarmLevel  = atoi(s + word->at(4));
    int tmp = atoi(s + word->at(5));
    Flarm::RelativeBearing = Units::deg_to_rad(tmp);
    Flarm::RelativeVertical = atoi(s + word->at(7));
    Flarm::HorizontalDistance = atoi(s + word->at(8));
    Flarm::IcaoId = 0;
    if ( word->size() >= 10 ) {
        Flarm::IcaoId = atoi(s + word->at(9));
    }
    ESP_LOGI(FNAME,"RB: %f ALT:%d  DIST %d", Flarm::RelativeBearing, Flarm::RelativeVertical, Flarm::HorizontalDistance);

    if ( Flarm::AlarmLevel >= flarm_warning.get() && ! Flarm::isConfirmed() ) {
        ESP_LOGI(FNAME,"FLARM ALARM LEVEL %d", Flarm::AlarmLevel);
        // Send a flarm event to update display
        int evt = ScreenEvent(ScreenEvent::FLARM_ALARM).raw;
        xQueueSend(uiEventQueue, &evt, 0);
    }

    if ( !status_ok && Flarm::GPS > 0 && Flarm::TX > 0 ) {
        ESP_LOGI(FNAME, "FLARM status OK %d,%d,%d,%d", Flarm::RX, Flarm::TX, Flarm::GPS, Flarm::Power);
        status_ok = true;
        MBOX->pushMessage(1, "FLARM status Okay");
    }
    return DO_ROUTING;
}


// $PFLAX,A*2E
//
// Note, if the Flarm switch to binary mode was accepted, Flarm will answer
// with $PFLAX,A*2E. In error case you will get as answer $PFLAX,A,<error>*
// and the Flarm stays in text mode.
dl_action_t FlarmMsg::parsePFLAX(NmeaPlugin *plg)
{
    ESP_LOGI(FNAME,"parsePFLAX A ----------------> switch to binary");
    NmeaPrtcl &nmea = plg->getNMEA();
    ProtocolState *sm = nmea.getSM();
    const std::vector<int> *word = &sm->_word_start;
    dl_action_t ret = DO_ROUTING;
    int fields = word->size();

    if ( fields == 1 || fields == 2 ) {
        const char cmd = sm->_frame[word->at(0)];
        if ( cmd == 'A' && fields == 1 ) {
            // this is the confirmation from flarm to go binary
            ESP_LOGI(FNAME,"confirmed");
            DataLink *host = DEVMAN->getFlarmBPInitiator();
            if ( host && host->getProtocol(FLARMBIN_P) && nmea.getDL()->getProtocol(FLARMBIN_P)) {
                // Host side
                FlarmBinary *hostfb = static_cast<FlarmBinary*>(host->getBinary());
                ESP_LOGI(FNAME, "Host side %d", hostfb->getDeviceId());
                // Device side
                FlarmBinary *devfb = static_cast<FlarmBinary*>(nmea.getDL()->goBIN());
                ESP_LOGI(FNAME, "Device side %d", devfb->getDeviceId());
                // Cross link them
                devfb->setPeer(hostfb);
                hostfb->setPeer(devfb);
            }
        }
        else if ( cmd == 'S' ) {
            ret = NOACTION;
            if ( SetupCommon::isMaster() && !gflags.inSimulationMode ) {
                // XCV extension to switch to simulation mode
                ESP_LOGI(FNAME,"enter SIMULATION MODE");
                // pretend being deleted, dissociate from the read loop
                OneWIRE->notifySensorDelete(oatSensor);
                // a flap sensor as a plain buffer
                if (flapSensor) {
                    flapSensor->enterSimMode();
                    SensorRegistry::updateCycleTimes(flapSensor);
                }
                // disable all the local sensor reads
                SensorRegistry::enterSimMode();
                // add the XCVSimMsg NMEA plugin to the same data link / protocol instance
                nmea.addPlugin(new XCVSimMsg(nmea));
                gflags.inSimulationMode = true;
                MBOX->pushMessage(1, "Simulation Mode");
            }
            if ( gflags.inSimulationMode && fields == 2 ) {
                // time jump, reset clock
                int speed = atoi(sm->_frame.c_str() + word->at(1));
                ESP_LOGI(FNAME,"Set SIM speed %d", speed);
                Clock::setSimSpeed(speed);
            }
            // always prepare vario for disruptive jump
            varioSensor->prepareForSimJump();
            // as well the AHRS filter
            if (ahrsSensor) {
                ahrsSensor->setup();
            }
        }
    }

    return ret;
}


const ParserEntry FlarmMsg::_pt[] = {
    { Key("FLAA"), ParserInfo(FlarmMsg::parsePFLAA) },
    { Key("FLAE"), ParserInfo(FlarmMsg::parsePFLAE) },
    { Key("FLAU"), ParserInfo(FlarmMsg::parsePFLAU) },
    { Key("FLAX"), ParserInfo(FlarmMsg::parsePFLAX) },
    {}
};
