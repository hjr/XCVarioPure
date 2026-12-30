/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "GEnvelope.h"

#include "setup/SetupNG.h"

GEnvelope GEnvelope::fromSetup()
{
    GEnvelope e;
    e.va = Units::kmh_to_mps(v_a.get());
    e.vne = Units::kmh_to_mps(v_max.get());
    e.pos_va = gload_pos_limit.get();
    e.neg_va = gload_neg_limit.get();
    e.pos_vne = gload_pos_limit_low.get();
    e.neg_vne = gload_neg_limit_low.get();
    return e;
}
