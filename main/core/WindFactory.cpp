/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "WindAPI.h"
#include "CircleWind.h"

// The public wind estimation: the historic circling wind. An overlay replaces this file.
WindAPI* WindAPI::create()
{
    return new CircleWind();
}
