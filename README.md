# Destructinator

A sandbox destruction simulator on real-world maps, built on Unreal Engine 5.9. Walk up to a skyscraper and
jackhammer its columns, cut a fuel tanker open, hole a cargo ship at the waterline or fly a plane into a tower,
and watch what physics says happens next: loads finding new paths through the structure, fuel draining and
burning for as long as it really would, water flooding a hull until it capsizes.

**Status: early, not playable by hand yet.** A test block with two steel-frame towers runs in Unreal, their
structure simulated live: cut a column and the frame finds new load paths, or the floors above it come down.
A first-person player has seven tools (hammer to C4), an inspect mode and time controls, all checked in
scripted offscreen runs. The median frame holds 120 fps during a collapse; the 99th percentile doesn't yet.
No release yet.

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

## Licence

Code: GNU GPL 3.0 or later, with an additional permission to link with Unreal Engine
([LICENSE](LICENSE), [LICENSE-EXCEPTION.md](LICENSE-EXCEPTION.md)). Unreal Engine itself is under Epic's EULA.
Art in this repository is openly licensed only. Map data: © OpenStreetMap contributors (ODbL) and NYC Open Data.
