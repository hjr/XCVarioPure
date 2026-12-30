/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include <cstdint>
#include <string>

// The aerobatic envelope, set only by a restore file with its token:
//     ACRO,<token>
//     ENV_A,<VA km/h>      ENVA_U,<G>   ENVA_L,<G>     the limits up to VA
//     ENV_NE,<VNE km/h>    ENVNE_U,<G>  ENVNE_L,<G>    the limits above VA
// The first accepted file defines the token, later ones need the same; only a factory reset clears it. The G limits and
// VA come only this way, never by an ordinary restore or the menu; with a token set the user reset leaves them, and
// VNE is locked as well.
namespace AcroEnvelope
{
    struct Upload {
        bool     token_given = false;
        uint32_t hash = 0;
        float    va = 0.f, pos_va = 0.f, neg_va = 0.f; // km/h, G
        float    vne = 0.f, pos_vne = 0.f, neg_vne = 0.f;
        uint8_t  have = 0;  // one bit per value
        bool any() const { return token_given || have; }
    };

    // a token is set: the envelope is locked
    bool locked();
    // a setting a restore line must not write: the token, the alarm and the envelope
    bool restoreBlocked(const std::string &key);
    // a setting the user reset must leave
    bool resetBlocked(const char *key);
    // an envelope line of a restore file, false for any other key
    bool take(Upload &u, const std::string &key, const std::string &value);
    // the upload checked and applied; the text for the uploader
    const char* apply(const Upload &u);
}
