// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "TestHarness.h"

#include <cstdio>
#include <cstring>

// dc_tests [--shard I/N] [FILTER]: the tests whose name contains FILTER; with a shard, every Nth of them from the Ith
// (1 to N), so that N processes side by side run them all.
int main(int argc, char** argv) {
    int shard = 1, shards = 1;
    if (argc > 2 && std::strcmp(argv[1], "--shard") == 0) {
        if (std::sscanf(argv[2], "%d/%d", &shard, &shards) != 2 || shards < 1 || shard < 1 || shard > shards) {
            std::printf("dc_tests: --shard I/N, with I from 1 to N\n");
            return 2;
        }
        argc -= 2, argv += 2;
    }
    const char* filter = argc > 1 ? argv[1] : nullptr;
    int run = 0, failedCases = 0, at = 0;
    for (const auto& c : dctest::registry()) {
        if (filter && !std::strstr(c.name, filter)) continue;
        if (at++ % shards != shard - 1) continue;
        const int before = dctest::failures();
        std::printf("%s\n", c.name);
        c.fn();
        ++run;
        if (dctest::failures() != before) ++failedCases;
    }
    std::printf("\n%d tests, %d failed, %d failed checks\n", run, failedCases, dctest::failures());
    return dctest::failures() == 0 ? 0 : 1;
}
