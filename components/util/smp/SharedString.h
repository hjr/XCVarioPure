/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include <mutex>
#include <string>

// String shared between tasks, e.g. one appends while another reads.
// All access is serialized, readers get a snapshot copy.
class SharedString {
public:
    SharedString& operator+=(const std::string &s) { std::lock_guard<std::mutex> l(_m); _s += s; return *this; }
    SharedString& operator+=(const char *s) { std::lock_guard<std::mutex> l(_m); _s += s; return *this; }
    void assign(const std::string &s) { std::lock_guard<std::mutex> l(_m); _s = s; }
    std::string str() const { std::lock_guard<std::mutex> l(_m); return _s; }
    bool empty() const { std::lock_guard<std::mutex> l(_m); return _s.empty(); }
    void shrink_to_fit() { std::lock_guard<std::mutex> l(_m); _s.shrink_to_fit(); }

private:
    std::string _s;
    mutable std::mutex _m;
};
