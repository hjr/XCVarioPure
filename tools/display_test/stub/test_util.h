#pragma once

// Each check prints PASS or FAIL with its name and counts the failures, which main returns.

#include <cstdio>

inline int failures = 0;

inline void check(bool ok, const char* name) {
    std::printf("%s: %s\n", ok ? "PASS" : "FAIL", name);
    failures += !ok;
}
