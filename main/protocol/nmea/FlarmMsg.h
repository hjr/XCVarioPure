/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "protocol/NMEA.h"

class FlarmMsg final : public NmeaPlugin
{
public:
    FlarmMsg(NmeaPrtcl &nr);
    virtual ~FlarmMsg() = default;
    const ParserEntry* getPT() const override { return _pt; }
    // correct a PFLAU frame's bearing by the wind correction angle, only for a display at the end of the chain
    static void patchDisplayFrame(std::string &frame);

private:
    // Received messages
    static dl_action_t parsePFLAA(NmeaPlugin *plg);
    static dl_action_t parsePFLAE(NmeaPlugin *plg);
    static dl_action_t parsePFLAU(NmeaPlugin *plg);
    static dl_action_t parsePFLAX(NmeaPlugin *plg);
    
    static const ParserEntry _pt[];
};
