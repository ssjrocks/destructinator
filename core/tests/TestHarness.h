// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A tiny test harness: TEST(name) { ... } with CHECK, CHECK_NEAR and CHECK_REL.
#pragma once

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace dctest {

struct Case {
    const char* name;
    std::function<void()> fn;
};

inline std::vector<Case>& registry() {
    static std::vector<Case> r;
    return r;
}

inline int& failures() {
    static int f = 0;
    return f;
}

struct Register {
    Register(const char* n, std::function<void()> f) { registry().push_back({n, std::move(f)}); }
};

inline void fail(const char* file, int line, const std::string& msg) {
    ++failures();
    std::printf("    FAIL %s:%d: %s\n", file, line, msg.c_str());
}

}  // namespace dctest

#define DC_CAT2(a, b) a##b
#define DC_CAT(a, b) DC_CAT2(a, b)
#define TEST(name)                                                          \
    static void DC_CAT(test_, name)();                                      \
    static dctest::Register DC_CAT(reg_, name)(#name, DC_CAT(test_, name)); \
    static void DC_CAT(test_, name)()

#define CHECK(cond)                                                  \
    do {                                                             \
        if (!(cond)) dctest::fail(__FILE__, __LINE__, "CHECK(" #cond ")"); \
    } while (0)

#define CHECK_NEAR(actual, expected, tol)                                                    \
    do {                                                                                     \
        const double a_ = (actual), e_ = (expected), t_ = (tol);                             \
        if (!(std::abs(a_ - e_) <= t_)) {                                                    \
            char b_[256];                                                                    \
            std::snprintf(b_, sizeof b_, "%s = %.9g, expected %.9g (tol %.3g)", #actual, a_, e_, t_); \
            dctest::fail(__FILE__, __LINE__, b_);                                            \
        }                                                                                    \
    } while (0)

// Relative tolerance check.
#define CHECK_REL(actual, expected, rel)                                                     \
    do {                                                                                     \
        const double a_ = (actual), e_ = (expected), r_ = (rel);                             \
        if (!(std::abs(a_ - e_) <= r_ * std::abs(e_))) {                                     \
            char b_[256];                                                                    \
            std::snprintf(b_, sizeof b_, "%s = %.9g, expected %.9g (rel %.3g)", #actual, a_, e_, r_); \
            dctest::fail(__FILE__, __LINE__, b_);                                            \
        }                                                                                    \
    } while (0)
