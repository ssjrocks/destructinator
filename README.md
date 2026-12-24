# Destructinator

A sandbox destruction simulator on real-world maps, built on Unreal Engine 5.9. Walk up to a skyscraper and
jackhammer its columns, cut a fuel tanker open, hole a cargo ship at the waterline or fly a plane into a tower,
and watch what physics says happens next: loads finding new paths through the structure, fuel draining and
burning for as long as it really would, water flooding a hull until it capsizes.

**Status: early: a test block, not a game yet.** Two steel-frame towers (10 and 30 storeys), a concrete tower, a
brick walk-up and a 12-storey concrete block of flats stand in Unreal, their structure simulated live: cut a steel
tower's column and its floors hang on the frame round it; cut its columns along one side and the whole tower comes
down with them, or cut a felling notch there and it falls that way; cut away the front of the block of flats and the
whole block falls over that way. Cars, tankers and fuel tanks stand
there to drive, cut open and burn, and a workboat floats in a dock; on the maps of Bryant Park and Midtown Manhattan
any building can be brought down (as a bare frame so far). Rooms can be set alight, and the fire spreads. A first-person player has eleven tools in many sizes, held and worked in
view: hammer, sledge, jackhammer, angle grinder, cutting torch, thermal lance, C4 that breaches brick and concrete and blows holes in floors
and blasts what is near, a Molotov, a flamethrower, thermite that melts through steel, and a wrecking ball on a truck crane; with an inspect mode and time controls, all
checked in scripted offscreen runs. In the packaged game (1080p, Lumen with hardware ray tracing, RTX 5080) the
10-storey tower's middle coming down runs at 5.0-5.2 ms a frame at the median and 6.6-7.4 ms at the 99th percentile,
so 120 fps; the 30-storey drop at 5.4-7.4 ms at the median, with 21-23 ms frames at the 99th percentile still to
bring down; the block of flats' fall at 4.9 ms and 7.2 ms.

![The 10-storey steel tower felled with a notch cut in its columns on one side (the left): standing, the part over the notch dropping, the rest leaning over after it, and its rubble](docs/images/steel-tower-felled.jpg)

![The block of flats felled by a notch cut in its front: standing, leaning over toward the cut, and its rubble](docs/images/block-of-flats-felled.jpg)

- Design: [docs/DESIGN.md](docs/DESIGN.md)
- Build plan and milestones: [docs/BUILD_PLAN.md](docs/BUILD_PLAN.md)
- Decisions and reasons: [docs/decisions.md](docs/decisions.md)
- Structure solver status and measurements: [docs/structure-solver.md](docs/structure-solver.md)
- The game so far (controls, tools, test scripts, frame time): [docs/game.md](docs/game.md)
- The tools' settings, their figures and sources: [docs/tools.md](docs/tools.md)

Targets: 120 fps on an RTX 5080-class PC, Linux first, Windows later. The first map is Midtown Manhattan,
built from OpenStreetMap and NYC open data.

## Installing a release

Download `Destructinator-<version>-linux-x86_64.tar.gz` from the releases page and either unpack it and run
`Destructinator.sh`, or, from a checkout, install it for your user with a launcher in the app menu and on the
desktop (`~/.local/opt/destructinator`; installing a newer one keeps your settings and logs):

```bash
tools/install/install.sh Destructinator-<version>-linux-x86_64.tar.gz
```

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
