/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "ProtocolItf.h"
#include "math/Units.h"

#include <cstdint>
#include <string>
#include <vector>
#include <map>


// Assuming that all seen NMEA message id's last 4 chars are different,
// this key builds up a hash table to retrieve the proper message parser.
union Key {
    char str[4];
    uint32_t value;

    static inline constexpr bool isNotAsciiLetter(char c) {
        return (unsigned)(c - 'A') > ('Z' - 'A') && (unsigned)(c - 'a') > ('z' - 'a');
    }

    Key() = default;
    constexpr Key(const uint32_t v) : value(v) {}
    // Initialize and truncate to the right most four chars
    constexpr Key(const char* s) : value(0) {
        for (int i=0; i<4; i++) {
            if ( isNotAsciiLetter(s[i]) ) break;
            value = (value<<8) | s[i];
        }
    }

    inline bool shiftIn(char c) {
        if ( isNotAsciiLetter(c) ) { return true; } // finished the header
        value = (value<<8) | c;
        return false;
    }

    std::string toString() const {
        std::string rev;
        for (int last = 3; last>=0; last--) {
            if (str[last] != '\0') {
                rev.push_back(str[last]);
            }
        }
        return rev;
    }

    // comparator for the std::map
    bool operator<(const Key& other) const {
        return value < other.value;
    }
    bool operator!=(const Key& other) const { return value != other.value; }
};

// message table
class NmeaPrtcl;
class NmeaPlugin;
using NmeaMessageParser = dl_action_t (*)(NmeaPlugin*);
enum class MessageFormat : uint8_t { Nmea, Binary };
struct ParserInfo {
    NmeaMessageParser parser;
    MessageFormat format;
    NmeaPlugin* plugin = nullptr;
    ParserInfo() = default;
    constexpr ParserInfo(NmeaMessageParser p, MessageFormat f=MessageFormat::Nmea) : parser(p), format(f) {}
};
typedef std::pair<Key, ParserInfo> ParserEntry; // use const to compile it into flash memory
// typedef std::pair<NmeaMessageParser, NmeaPlugin*> MapValue;
typedef std::map<Key, ParserInfo> ParserMap;

// nmea message extension
class NmeaPlugin
{
public:
    explicit NmeaPlugin(NmeaPrtcl &nr, ProtocolType ptyp, bool as=true);
    virtual ~NmeaPlugin() = default;
    ProtocolType getPtyp() const { return _pid; }
    DeviceId getRouteId() const { return _routeId; };
    void setRouteId(DeviceId did) { _routeId = did; }
    NmeaPrtcl &getNMEA() const { return _nmeaRef; }
    void setExplicit() { _auto = false; }
    bool getAuto() const { return _auto; }
    bool operator==(const NmeaPlugin& other) const {
        return _pid == other._pid;
    }
    // API
    virtual const ParserEntry* getPT() const = 0;

protected:
    // access to state machine and buffers for the parse routines
    NmeaPrtcl &_nmeaRef;
    ProtocolType _pid;
private:
    bool _auto; // most plugins get installed together with the principal NMEA parser
    DeviceId _routeId = NO_DEVICE; // the device id for the plugin's routing
};



// generic mnea message parser
class NmeaPrtcl final : public ProtocolItf
{
public:
    explicit NmeaPrtcl(DeviceId did, int mp, ProtocolType pt, ProtocolState &sm, DataLink &dl) : ProtocolItf(did, mp, sm, dl), _ptyp(pt) {};
    virtual ~NmeaPrtcl();

public:
    // general API
    ProtocolType getProtocolId() const override { return _ptyp; }
    bool hasProtocol(ProtocolType p) const override;
    void addAliveMonitor(AliveMonitor *am) override { _alive = am; }
    dl_control_t nextBytes(const char* c, int len) override;
    // house keeping
    void addPlugin(NmeaPlugin *pm);
    void removeProtocol(ProtocolType p);
    NmeaPlugin* getPlugin(ProtocolType p);
    int getNrPlugs() const { return _plugs.size(); }
    const std::vector<NmeaPlugin*>& getAllPlugs() const { return _plugs; }
    ProtocolItf* asPrtclItfPtr() { return static_cast<ProtocolItf*>(this); }


    // XCVario transmitter routines
    void sendStdXCVario();
    void sendXcvRPYL();
    void sendXcvAPENV1();
    void sendXcvAhrsRaw();
    void sendXcvAllConfig();
    void sendXcvIntItem(const char *id, int value);
    void sendXcvFloatItem(const char *id, float value);
    void sendXcvGeneric();
    void sendOpenVario();
    void sendBorgelt();
    void sendCambridge();
    void sendSeeYouF();
    void sendSeeYouS();
    void sendLK8EX1();
    void sendSeeYouVal(float val, int idx);
    void sendXCVCrewWeight(kilogram_t w);
    void sendXCVEmptyWeight(kilogram_t w);
    void sendXCVWaterWeight(kilogram_t v);
    void sendXCVVersion(int v);
    void sendXCVNmeaHDM();
    void sendXCVNmeaHDT();
    void sendXCVNmeaMWV(float angle, mps_t speed);
    void sendXCV(const char *str) const;
    // internal XCVario
    void sendSens();

    // MagSens transmitter
    bool sendHello();
    bool sendCalibration(); // Todo add calib param
    bool startStream(int choice);
    bool killStream();
    bool prepareUpdate(int len, int pack);
    bool firmwarePacket(const char *buf, int len);
    int waitConfirmation();

    // JumboCmd transmitter
    bool sendJPConnect();
    bool sendJPGetConfig(const int index);
    bool sendJPGetInfo();
    bool sendJPSelectConfig(const int wingconfig); // 0=full, 1=reduced, 2=config
    bool sendJPStartWipe(const int side); // 0=Right, 1=Left
    bool sendJPAbortWipe(const int side);
    bool sendJPShortPress(const int side);
    bool sendJPHoldPressed(const int side);
    bool sendJPRelease(const int side);

private:
    const ProtocolType _ptyp;   // a protocol id different per instance
    ParserMap _parsmap;
    std::vector<NmeaPlugin*> _plugs;
    Key        _mkey;   // identified message key
    ParserInfo _parser; // found parser, incl. parameter for the parser
    uint8_t    _binary_length;
    inline void nmeaIncrCRC(int &crc, const char c) {crc ^= c;}
    AliveMonitor *_alive = nullptr; // alive monitor for the protocol
    char _crc_buf[3];   // crc character buffer
};

extern NmeaPrtcl *ToyNmeaPrtcl;
extern NmeaPrtcl *ToyNmeaPrtcl2;
void setToyNmea(DeviceId did, NmeaPrtcl *p);
