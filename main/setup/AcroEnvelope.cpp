/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "AcroEnvelope.h"

#include "SetupNG.h"
#include "logdefnone.h"

#include <cstdlib>
#include <cstring>

namespace AcroEnvelope
{

// the settings only the envelope sets; VNE is also the glider's maximum speed, set in the glider setup until a token
static const char *const ENVELOPE_KEYS[] = { "VA", "GLOADPL", "GLOADNL", "GLOADPLL", "GLOADNLL", "VMAX" };
static constexpr int NR_ALWAYS = 5;

enum : uint8_t { HAVE_VA = 1, HAVE_POS_VA = 2, HAVE_NEG_VA = 4, HAVE_VNE = 8, HAVE_POS_VNE = 16, HAVE_NEG_VNE = 32,
    HAVE_ALL = 63 };

// an envelope key: the G limits and VA always, VMAX with a token
static bool envelopeKey(const char *key, bool with_token)
{
    const int n = with_token ? sizeof(ENVELOPE_KEYS) / sizeof(ENVELOPE_KEYS[0]) : NR_ALWAYS;
    for ( int i = 0; i < n; i++ ) {
        if ( std::strcmp(key, ENVELOPE_KEYS[i]) == 0 ) {
            return true;
        }
    }
    return false;
}

// FNV-1a, 0 stays free for "no token"
static uint32_t hashToken(const std::string &t)
{
    uint32_t h = 2166136261u;
    for ( unsigned char c : t ) {
        h = (h ^ c) * 16777619u;
    }
    return h ? h : 1;
}

// without blanks, carriage returns and quotes around it
static std::string clean(const std::string &s)
{
    size_t a = 0, b = s.size();
    while ( a < b && std::strchr(" \t\r\"", s[a]) ) a++;
    while ( b > a && std::strchr(" \t\r\"", s[b - 1]) ) b--;
    return s.substr(a, b - a);
}

bool locked()
{
    return acro_token.get() != 0;
}

bool restoreBlocked(const std::string &key)
{
    std::string k = clean(key);
    if ( k.size() > 2 && k[0] == '_' ) {
        k = k.substr(2); // _I<key> writes, _X<key> erases a key directly
    }
    if ( k == "ACROTOK" || k == "OVLALARM" ) {
        return true;
    }
    return envelopeKey(k.c_str(), locked());
}

bool resetBlocked(const char *key)
{
    return locked() && envelopeKey(key, true);
}

bool take(Upload &u, const std::string &key, const std::string &value)
{
    const std::string k = clean(key);
    const std::string v = clean(value);
    const float f = std::strtof(v.c_str(), nullptr);
    if ( k == "ACRO" ) {
        u.token_given = ! v.empty();
        u.hash = hashToken(v);
    }
    else if ( k == "ENV_A" ) { u.va = f; u.have |= HAVE_VA; }
    else if ( k == "ENVA_U" ) { u.pos_va = f; u.have |= HAVE_POS_VA; }
    else if ( k == "ENVA_L" ) { u.neg_va = f; u.have |= HAVE_NEG_VA; }
    else if ( k == "ENV_NE" ) { u.vne = f; u.have |= HAVE_VNE; }
    else if ( k == "ENVNE_U" ) { u.pos_vne = f; u.have |= HAVE_POS_VNE; }
    else if ( k == "ENVNE_L" ) { u.neg_vne = f; u.have |= HAVE_NEG_VNE; }
    else {
        return false;
    }
    return true;
}

const char* apply(const Upload &u)
{
    if ( ! u.token_given ) {
        return "Aerobatic envelope rejected: no ACRO token";
    }
    if ( u.have != HAVE_ALL ) {
        return "Aerobatic envelope rejected: incomplete";
    }
    const bool ok = u.va > 0.f && u.va < u.vne && u.vne <= 450.f
        && u.pos_va >= 1.f && u.pos_va <= 8.f && u.neg_va <= -1.f && u.neg_va >= -8.f
        && u.pos_vne >= 1.f && u.pos_vne <= u.pos_va && u.neg_vne <= -1.f && u.neg_vne >= u.neg_va;
    if ( ! ok ) {
        return "Aerobatic envelope rejected: values out of range";
    }
    if ( locked() && (uint32_t)acro_token.get() != u.hash ) {
        return "Aerobatic envelope rejected: wrong token";
    }
    acro_token.set((int)u.hash);
    v_a.set(u.va);
    v_max.set(u.vne);
    gload_pos_limit.set(u.pos_va);
    gload_neg_limit.set(u.neg_va);
    gload_pos_limit_low.set(u.pos_vne);
    gload_neg_limit_low.set(u.neg_vne);
    SetupCommon::commitDirty();
    ESP_LOGI(FNAME, "aerobatic envelope set");
    return "Aerobatic envelope accepted, restart the device";
}

} // namespace AcroEnvelope
