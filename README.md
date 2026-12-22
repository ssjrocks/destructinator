# Destructinator

A sandbox destruction simulator on real-world maps, built on Unreal Engine 5.9. Walk up to a skyscraper and
jackhammer its columns, cut a fuel tanker open, hole a cargo ship at the waterline or fly a plane into a tower,
and watch what physics says happens next: loads finding new paths through the structure, fuel draining and
burning for as long as it really would, water flooding a hull until it capsizes.

**Status: early, not playable by hand yet.** A test block with two steel-frame towers runs in Unreal, their
structure simulated live: cut a column and the frame finds new load paths, or the floors above it come down.
A first-person player has seven tools (hammer to C4), an inspect mode and time controls, all checked in
scripted offscreen runs. The packaged game holds 120 fps through a collapse (99th percentile, 1080p, Lumen with
hardware ray tracing, RTX 5080).

![Steel-frame tower after an interior column was cut](docs/images/test-block-collapse.jpg)

- Design: [docs/DESIGN.md](docs/DESIGN.md)
- Build plan and milestones: [docs/BUILD_PLAN.md](docs/BUILD_PLAN.md)
- Decisions and reasons: [docs/decisions.md](docs/decisions.md)
- Structure solver status and measurements: [docs/structure-solver.md](docs/structure-solver.md)
- The game so far (controls, tools, test scripts, frame time): [docs/game.md](docs/game.md)

Targets: 120 fps on an RTX 5080-class PC, Linux first, Windows later. The first map is Midtown Manhattan,
built from OpenStreetMap and NYC open data.

## Building the simulation core

The simulation core (`Source/DestructCore`) is plain C++ and builds without Unreal for tests and benchmarks.
It needs CMake 3.24+, Ninja, a C++20 compiler and Eigen 3.4 (`sudo apt install cmake ninja-build libeigen3-dev`).

```bash
cmake -S core -B core/build -G Ninja
ninja -C core/build
core/build/dc_tests        # unit tests against textbook results
core/build/dc_bench        # structure solver benchmark
```

For memory bugs, the same tests under AddressSanitizer and UBSan:

```bash
cmake -S core -B core/build-asan -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
  -DCMAKE_C_FLAGS="-fsanitize=address,undefined" -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
ninja -C core/build-asan dc_tests
ASAN_OPTIONS=detect_leaks=0 core/build-asan/dc_tests
```

## Crash reports and updates

**Crash and problem reports.** Release builds send a report to the author's server:
- when the game crashes or stops on a fatal error (sent the next time it starts);
- when you press **F8, Report a problem**.

A report holds:
- the game's version and its recent log (with the command line it was started with);
- for a crash, where in the program it happened, and the list of the game's loaded libraries;
- for a problem report, your note and the game's state: the map, the buildings and what is left of them, the
  time scale and frame time;
- your PC's maker and model, CPU, graphics card and memory size (these two through the log), Linux version,
  kernel, and a random id made when the game first ran.

File paths in the log and the library list can contain your user name. No saves, files or other personal data
are sent. Builds from source send nothing (the server's address is only given to release builds), and test runs
switch reports off with `-NoAppReports`.

**Updates.** At start the game asks GitHub whether a newer release is out (pre-releases included) and, if so, says
so on screen; F9 opens the release page. It downloads and installs nothing itself. `-NoUpdateCheck` turns this off.

## Licence

Code: GNU GPL 3.0 or later, with an additional permission to link with Unreal Engine
([LICENSE](LICENSE), [LICENSE-EXCEPTION.md](LICENSE-EXCEPTION.md)). Unreal Engine itself is under Epic's EULA.
Art in this repository is our own or CC0 ([docs/ASSETS.md](docs/ASSETS.md)); other components are listed in
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). Map data: © OpenStreetMap contributors (ODbL) and NYC Open Data.
