// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "TestHarness.h"

#include <cstring>

int main(int argc, char** argv) {
    const char* filter = argc > 1 ? argv[1] : nullptr;
    int run = 0, failedCases = 0;
    for (const auto& c : dctest::registry()) {
        if (filter && !std::strstr(c.name, filter)) continue;
        const int before = dctest::failures();
        std::printf("%s\n", c.name);
        c.fn();
        ++run;
        if (dctest::failures() != before) ++failedCases;
    }
    std::printf("\n%d tests, %d failed, %d failed checks\n", run, failedCases, dctest::failures());
    return dctest::failures() == 0 ? 0 : 1;
}
