# Spike: how many debris bodies hold 120 fps (Chaos vs Jolt)

2026-12-19. The build plan asked, early in M1: how many Chaos debris bodies hold 120 fps, and if too few,
whether rigid bodies should move to Jolt Physics before more is built on Chaos.

## The scene

N steel pieces, 1.5 x 0.3 x 0.3 m and 100 kg each (a member cut in half, the game's debris), dropped from 2 m
as a ten-layer block, then left to fall, pile up and settle for 6 s. Friction 0.7, restitution 0.3 (Unreal's
default physical material). Small random tilts from a fixed seed, so every run is the same pile.

- **In the game** (`tools/scripts/debris.txt`, the script command `debris N X Y`): the game's own debris path,
  one actor per piece with a dynamic material. 1920 x 1080, Lumen with hardware ray tracing, uncapped, not
  presented (`--no-present`), editor binary in `-game` mode, so about 20 % slower than a packaged build.
  Chaos steps once per frame, so its step is the frame time.
- **Jolt 5.7.0** (`spikes/jolt_debris`, a standalone program): the same pile, timed per step. Also timed:
  reading every moving body's position and rotation into an array, which is what handing them to instanced
  rendering costs.

RTX 5080, Intel Core Ultra 9 285K (24 threads), Ubuntu 26.04.

## Results

In the game with Chaos (medians over the 6 s; "physics" is the game thread's wait for Chaos, its wall time):

| Pieces | frame p50 | frame p99 | Chaos physics | SyncBodies (Unreal copying body transforms to components) |
|---|---|---|---|---|
| 250 | 5.5 ms | 7.5 ms | 0.8 ms | 1.1 ms |
| 500 | 5.8 ms | 8.0 ms | 1.1 ms | 1.8 ms |
| 1000 | 6.4 ms | 8.9 ms | 1.5 ms | 2.9 ms |
| 2000 | 12.7 ms | 15.2 ms | 4.1 ms | 5.9 ms |
| 4000 | 43.4 ms | 51.0 ms | 20.8 ms | 18.6 ms |

So 120 fps (8.3 ms) holds to about 500 pieces at the 99th percentile, 1000 at the median. Spawning costs about
55 us a piece, all in the frame they appear (200 ms for 4000).

Chaos solved the pile on one thread: its wall time equals its summed worker time. Unreal 5.9 can partition an
island for a parallel solve (`p.Chaos.Solver.PartitionManager.Partitioning`, off by default; its help says to
validate scenes with it). With it on, at 4000 pieces: 15.4 ms (graph colouring) or 14.3 ms (spatial regions);
at 2000, 4.2 and 3.7 ms. A modest gain.

Jolt, same pile:

| Pieces | step 1/120 s, 24 threads | p99 | read-back |
|---|---|---|---|
| 250 | 0.07 ms | 0.11 ms | 0.00 ms |
| 1000 | 0.24 ms | 0.68 ms | 0.01 ms |
| 2000 | 0.41 ms | 0.61 ms | 0.01 ms |
| 4000 | 0.76 ms | 1.83 ms | 0.03 ms |
| 8000 | 1.49 ms | 2.26 ms | 0.06 ms |
| 16000 | 2.79 ms | 3.80 ms | 0.14 ms |

At 4000 pieces and 1/120 s, Jolt takes 2.36 ms on one thread and 0.90 ms on eight.

**Like for like** (Jolt at the step lengths Chaos had in the game): at 4000 pieces and 1/23 s, Jolt takes
13.6 ms on one thread and 3.9 ms on 24, against Chaos's 14.3-20.8 ms. At 2000 and 1/79 s: 3.2 ms and 1.25 ms
against 3.7-4.1 ms. One thread against one thread, the solvers are within 1.5x of each other. Jolt is 3-5x
faster here because it splits one large island across all threads.

Longer steps cost far more in both engines. A pile stepped at 1/23 s sinks into itself (lowest piece centre
0.06 m against 0.12 m at 1/120 s) and makes more contacts. The game steps at a fixed 1/120 s either way.

## What it means

1. **The largest cost up to 2000 pieces isn't the solver; it's Unreal's per-body overhead.** Each piece is a
   component whose transform is copied on the game thread (SyncBodies) and whose render proxy is updated on
   the render thread, as much again as Chaos itself. That goes whichever engine solves: debris must be drawn
   as instances, with transforms written in one batch.
2. **A building collapse makes thousands of pieces, a Midtown block tens of thousands.** Chaos takes 4 ms for
   2000 and 14 ms or more for 4000 pieces in one pile, with its parallel option on. Jolt takes 0.4 ms and
   0.8 ms at 120 Hz, and 2.8 ms for 16,000.

**Decision: debris rigid bodies move to Jolt** (docs/decisions.md). Chaos stays for the player's movement and
world queries until that has a reason to move.

## Afterwards: Jolt in the game

Debris now runs in Jolt inside DestructCore (`dc::physics::DebrisWorld`, fixed 1/120 s steps, 8 threads),
drawn as one instanced mesh, with the buildings' members and slabs as kinematic boxes it lands on. The same
script, same settings:

| Pieces | frame p50 | frame p99 | game thread p50 | spawning |
|---|---|---|---|---|
| 250 | 5.5 ms | 7.5 ms | 1.9 ms | 0.6 ms |
| 1000 | 5.4 ms | 7.1 ms | 2.1 ms | 1.3 ms |
| 2000 | 5.3 ms | 6.9 ms | 2.5 ms | 3.4 ms |
| 4000 | 5.4 ms | 7.0 ms | 3.3 ms | 6.8 ms |

With the pieces in Lumen's scene, 4000 of them cost 9 ms of GPU time in `LumenSceneUpdate` (12.9 ms frames):
Lumen updates its surface cache for every moving instance. They are left out by default (`dc.Debris.Lumen 0`).
Side by side, the only difference is slightly lighter gaps inside a pile; screen-space traces still shade most
of them. A later step could put pieces back once they come to rest, when they cost Lumen nothing per frame.

With debris loading the structure (a contact listener recording every contact, piles found and their mass
shared among the members and slabs they touch, each advance), the same script:

| Pieces | frame p50 | frame p99 | game thread p50 |
|---|---|---|---|
| 250 | 5.4 ms | 7.2 ms | 1.7 ms |
| 1000 | 5.4 ms | 7.2 ms | 2.1 ms |
| 2000 | 5.4 ms | 7.4 ms | 2.6 ms |
| 4000 | 5.5 ms | 7.3 ms | 3.6 ms |

The loads cost the game thread about 0.3 ms at 4000 pieces.

## Not covered

- Chaos at a fixed 1/120 s step (its async physics mode); compared instead with Jolt at Chaos's step lengths.
- A packaged build for the Chaos runs (the editor binary is about 20 % slower overall).
- Jolt inside Unreal: what the instanced rendering of its bodies costs. Read-back alone is under 0.3 ms.
- Other shapes (convex fragments, concrete chunks).

Rerun: `tools/game.sh --fps 0 --no-present -DcScriptFile=$PWD/tools/scripts/debris.txt`, then
`tools/csv_summary.py --benches Saved/Profiling/CSV/<newest>.csv`; Jolt as in `spikes/jolt_debris/CMakeLists.txt`,
then `build/spikes/jolt_debris/jolt_debris N [threads] [seconds] [hz]`.
