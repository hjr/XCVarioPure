/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "math/Units.h"

#include <cmath>

// The G envelope over the IAS: the limits at VA up to VA, a straight line from there to the limits at VNE, and those
// beyond VNE. Without a VA the limits at VA hold at every speed; without an IAS the limits at VNE, the narrower ones.
struct GEnvelope
{
    mps_t va = 0.f, vne = 0.f;
    gee_t pos_va = 0.f, neg_va = 0.f;
    gee_t pos_vne = 0.f, neg_vne = 0.f;

    gee_t posLimit(mps_t ias) const { return pos_va + (pos_vne - pos_va) * share(ias); }
    gee_t negLimit(mps_t ias) const { return neg_va + (neg_vne - neg_va) * share(ias); }

    // from the settings
    static GEnvelope fromSetup();

private:
    // 0 at VA and below, 1 at VNE and above
    float share(mps_t ias) const
    {
        if ( ! (va > 0.f) ) {
            return 0.f;
        }
        if ( std::isnan(ias) ) {
            return 1.f;
        }
        if ( ias <= va ) {
            return 0.f;
        }
        if ( ias >= vne ) {
            return 1.f;
        }
        return (ias - va) / (vne - va);
    }
};
