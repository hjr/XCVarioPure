/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

// Debug build: the free heap at a step, and what the steps since the last mark took.
#ifdef DEBUG_AND_TEST
#include <esp_heap_caps.h>
#include <cstdio>

inline void heapMark(const char *step)
{
    static int last = 0;
    const int now = (int)heap_caps_get_free_size(MALLOC_CAP_8BIT);
    std::printf("Heap %s: free %d (%+d)\n", step, now, last ? now - last : 0);
    last = now;
}
#else
inline void heapMark(const char *) {}
#endif
