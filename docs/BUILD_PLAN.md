# Build plan

Each milestone ends in something you can run, and lists exactly what was checked. The design behind it is in
[DESIGN.md](DESIGN.md).

This is a long project. Commercial games each take years over one of these areas (structural destruction,
soft-body vehicles, ship flooding), so the plan builds the core first and widens from there. Every milestone
keeps the 120 fps budget: benchmarks start in M0 and run from then on.

## M0: Foundation

- [x] Unreal Engine 5.9 for Linux installed; C++ project `Destructinator` with the module layout from
      DESIGN.md section 2.
- [x] `core/`: DestructCore builds standalone (CMake + Ninja) with unit tests and benchmarks.
- [x] Scripts: build (editor + game), headless tests (`-nullrhi`), offscreen runs and screenshots
      (`-RenderOffscreen` under Xvfb, refuses while a game holds the GPU), benchmark runner writing frame-time
      p50/p99 and Unreal Insights traces.
      *The benchmark uses Unreal's CSV profiler for the frame breakdown instead of Insights traces
      (docs/game.md); headless test: `tools/test_game.sh`.*
- [x] Public GitHub repo, GPL-3.0 + Unreal exception, asset manifest, third-party notices.
- [x] Packaged Linux build; GitHub release; in-game update check; app-reports crash reporting and
      "Report a problem". *v0.1.0 pre-release; what was checked is in docs/game.md, "Releases".*

## M1: A building you can take apart (on a test block)

The core loop: walk up to a building, damage its structure, watch it respond.

- [ ] Structural solver: frame elements, grillage slabs, wall panels; static equilibrium at load;
      implicit dynamics; capacity checks; plastic hinges; breaking; loss of support -> falling clusters.
      All of DESIGN.md section 12's structure tests pass.
      *All of section 12's structure tests pass since 0.7.0, the last one a code-designed steel tower carrying the
      loss of any one ground column at the GSA load (docs/decisions.md, 2026-12-23). Dynamics are explicit, not
      implicit (decisions, 2026-12-19). Slabs are diaphragms in their own plane, not grillages; since 2026-12-24 one that
      has lost an edge bends, hangs on its steel and tears (docs/structure-solver.md, "Not realistic yet").*
- [x] Generated test block: a 1900s brick walk-up, a 1930s steel-frame tower and a modern concrete tower.
      *All four buildings in the test block (docs/game.md); the walk-up's masonry and timber in
      docs/structure-solver.md.*
- [x] Modular Nanite kit for members, slabs, facades and glass; fracture patterns per member type.
      *Done (docs/kit.md). 14 Nanite meshes made in code and one procedural material (brick bonds, stone, terracotta,
      concrete with form ties, precast, steel, timber, glass), patterns in building metres; the boxes stay the
      solids. Each test-block building wears its era's facade (1900s tenement, 1930s masonry, 1960s curtain wall,
      modern glass, 1970s precast), hung on the frame's nodes. Glass breaks on racking, twist or blast pressure and
      falls as shards; concrete breaks into lengths with rebar, brick into clusters, steel I and box sections torn,
      timber splintered, slabs with broken edges. Frame time measured before and after (docs/kit.md). Not done:
      the 1930s cladding's weight in the tower designer's loads.*
- [x] Debris: rigid chunks, rubble particles, dust volume.
      *Rigid chunks are the debris world's. Rubble and dust in docs/effects.md: rubble as instanced particles, dust
      as coarse simulated air per falling building (heat, wind, two sizes of dust, settling), ray-marched; checked
      headless and on screen, about 0.5 ms GPU for three collapses at once. Not yet: dust through standing
      buildings, shadows on and from the dust.*
- [x] First-person player; tools: hammer, sledgehammer, jackhammer, angle grinder, oxy-fuel torch, thermal
      lance, C4 with detonator, wrecking ball on a crane.
      *Done (docs/game.md). The crane is a drivable truck crane in Jolt (docs/crane.md): it drives, sets
      its outriggers, slews, luffs, hoists and drops the ball, and tips if overloaded. The ball strikes members and
      slabs; steel folds. 2026-12-24: settings by Shift and the mouse wheel (docs/tools.md): head weights, breaker
      classes, disc sizes, torch tips, lance rods, 1 to 16 blocks of C4 with detonator delays, ball weights.*
- [x] Inspect mode: member load and capacity, stress overlay.
- [x] Time controls and free camera.
- [x] Benchmarks: jackhammer a column to failure; drop a 30-storey tower; frame time at 120 fps or the
      shortfall written down.
      *Packaged build (docs/game.md, "Frame time"): a cut column 6.0 / 7.9 ms p50 / p99, the jackhammer
      4.65 / 7.09 ms; the 30-storey drop 110 / 146 ms in 0.4.0, 47 / 87 ms in 0.4.1 (5.5x short: the frame
      under the pile, the pile itself, which never sleeps, and the GPU); 11.2 / 30-34 ms in 0.6.0, 5.4-7.4 /
      21.5-22.7 ms in 0.7.0 (2.7x short at the 99th percentile).*
- [x] Spike, early in M1: how many Chaos debris bodies hold 120 fps. If too few, evaluate moving rigid bodies
      to Jolt (MIT) before building more on Chaos.
      *About 500 with one actor per piece; Jolt is 3-5x faster on a large pile, and the per-actor overhead
      must go either way (docs/spikes/debris.md). Decision: debris in Jolt, drawn as instances.*
- [x] Debris on Jolt: Jolt inside DestructCore, pieces as instances updated in one batch, members and slabs as
      kinematic bodies that debris lands on, impacts passed to the structure solver, the player's capsule
      pushing debris. Benchmark: a collapse's debris at 120 fps.
      *Done: Jolt, instances, members and slabs, the benchmark (4000 pieces at 7.0 ms p99,
      docs/spikes/debris.md), debris loading the structure (mass and landing blows), the player's capsule in
      the debris world, pushing debris (checked in tools/test_game.sh). Since 2026-12-24 heavy debris stops,
      carries and pushes the player, and the player's weight bears on it (docs/game.md), and pieces jammed under
      fallen floors are no longer thrown out of the heap (docs/decisions.md).*

## M2: Midtown Manhattan

- [x] Map builder: OSM + NYC building footprints + MapPLUTO + USGS 3DEP for a bounding box, to our map format.
  *`tools/map/build_map.py` (docs/maps.md, docs/decisions.md 2026-12-23), adding NYC's planimetric sidewalks,
  roadbed and curbs and the street tree census. Bryant Park: 397 buildings, 824 parts, 2451 props in 0.62 MB, built
  in under a second from cached downloads; the game loads it in 0.21 s and the player walks its sidewalks.*
- [x] Archetype structures for every building (DESIGN.md section 3.3), sized by load.
  *2026-12-24 (docs/archetypes.md, docs/decisions.md): `ArchetypeDesigner` turns a map building record into one of six
  systems by year, use and height (brick and joists, riveted steel, steel frame with a concrete core, supertall with
  outriggers, concrete flat slab, steel portals), fitted to its footprint and designed by analysis to its era's code.
  All six stand in `FrameSolver` and come to rest in `DynamicFrame`. Seagram, Lever House, 432 Park, a walk-up and a
  warehouse get sensible grids and members (core/tests/ArchetypeTests.cpp). The game builds one from a record
  (`ADestructBuilding::SetBuildingRecord`, tools/scripts/archetypes.txt). Not yet: setbacks, podiums and transfer
  floors, foundations, and the speed to design a whole map at load time.*
- [x] A building that falls over the way it is cut, as one piece (directed felling).
  *0.6.0: a 12-storey concrete cross-wall block of flats in the test block (docs/decisions.md, 2026-12-22). Cut
  away the front of its ground storey and the whole block leans over and comes down that way; a notch three
  storeys high puts its roof 13-23 m out. Braced frames and a concrete core don't do it for the towers: the part
  over the cut tears off, or the whole tower sits down, as real frames do; a core would also need the solver to
  step stiff walls faster (5-7 times the steps now).*
- [ ] The skyline scene (DESIGN.md section 1): several towers brought down at once, benchmarked.
- [x] Roads, sidewalks, street furniture, trees, parked cars as props.
  *From the map file (docs/maps.md, "In the game"): roads, paint, sidewalks on kerbs draped on street-level terrain,
  parks; trees, lamps, signals, hydrants, benches, bins, bollards and parked cars as instanced props, the solid parts
  with collision. Midtown (Penn Station to Central Park South, 3574 buildings, 81 000 prop instances) loads in
  1.5 s and draws in 11-12 ms at street level on the RTX 5080. The buildings are massing until the player has
  business with one (next item).*
- [x] Breakable city buildings.
  *2026-12-24 (docs/maps.md, "Breakable buildings"; docs/decisions.md): a building the player comes within 60 m of,
  aims at, or that a collapse may reach is designed from its record on a worker (`designArchetype`, its frame set up
  there too) and swapped in for its massing as an `ADestructBuilding`, up to 8 at once; untouched ones go back to
  massing. The debris world's ground on a city map is the streets, terrain and nearby massing as one-sided mesh
  solids, and a live building's footprint is levelled to its ground floor. On Bryant Park
  (tools/scripts/city_break.txt, in tools/test_game.sh) a sedan drives along West 40th Street, and the 6-storey
  building of 1930 there, cut through its two lowest storeys, comes down 13 m while its neighbours stand, and its
  pile comes to rest on the street and its own site. In Midtown, 7-8 live buildings at rest cost no simulation time
  and less GPU time than their massing. Not yet: the era facades (PR #9) on them, stored designs (a big tower takes
  minutes), shapes beyond the archetype's grid.*
- [ ] Map streaming and simulation sleep at city scale; benchmark the whole map.
- [x] Map picker, credits screen. *2026-12-23: Slate menus built in code (docs/ui.md): a main menu over a slow orbit of
  the map, the map picker (the test block, then whatever city maps the registry lists, docs/maps.md), credits from
  THIRD_PARTY_NOTICES and the maps' own credits, a pause menu (Esc), settings that apply at once and persist
  (graphics, display, mouse, tool power, the simulation ceilings of DESIGN.md section 11, the key list), the tool
  wheel, a cleaner HUD and a spawn menu (props now, the rest greyed out until it exists). tools/test_game.sh checks
  the flow and the settings by effect, headless; keys can't be rebound yet.*

## M3: Fire and fuel

- [x] Compartment zone fire model, spread, heating of members, fire-induced collapse.
  A two-zone/one-zone model per bay and storey (EN 1991-1-2 Annexes A, B, D, E), spread through doorways, across
  open plan, up the facade and through fallen floors; members heated by EN 1993-1-2, EN 1992-1-2 and EN 1995-1-2
  and weakened through `DynamicFrame::setMemberFire`. Checked in `core/tests/FireTests.cpp`. In the game
  (`tools/scripts/fire.txt`), a shop fire on the steel tower's bare first floor: its beams yield and give way, and
  the floor falls at about 20 min. No tensile membrane action; no Cardington comparison (papers paywalled);
  concrete regains its strength on cooling; no player tool yet (the `fire` command). See docs/fire.md.
- [x] Smoke and fire volumes from the fire models: flames ray marched from fire's and fuel's views (pool fires, window
  flames, fireballs, flash fronts), their light from the soot's black-body glow, the brightest as lights; each fire's
  smoke a Lagrangian plume drawn like the dust (docs/effects.md).
- [x] Fuel tanks with compartments, orifice drainage, shallow-water spills, pool fires, radiant heating.
  Core models checked in `core/tests/FuelTests.cpp`; in the game, a gasoline storage tank holed with the lance
  pours, lights and burns as a pool fire that heats a steel column (`tools/scripts/fuel.txt`). The fire's member
  heating takes the exposure (docs/fire.md), so the column heats by EN 1993-1-2 and weakens in the frame.
- [x] Gasoline tanker, LPG truck (BLEVE), storage tanks; vapour-cloud explosions.
  Storage tanks, pressurised LPG tanks that BLEVE in a fire (`tools/scripts/fuel_bleve.txt`), vapour clouds, flash
  fires and vapour-cloud explosions (core); the vehicles stream's tanker as a gasoline tanker that tools hole and
  crashes tear, and as an LPG truck that BLEVEs in a fire (`tools/scripts/tanker.txt`). Not yet: blasts moving
  vehicles, a tanker's own shell in a fire (docs/fuel.md).
- [x] Flamethrower, Molotov, thermite.
  Molotov done (tool 9), and the torch and lance light rooms, timber and spills; fires outside spread into buildings and
  blasts break windows (docs/fire.md, `tools/scripts/fire_tools.txt`).
  The flamethrower (tool 10) and thermite (tool 11) done (`thermite.txt`). Not yet: thermite on boats, tanks and vehicles.

## M4: Road vehicles and trains

- [x] Node-beam soft-body solver (shared with aircraft and ships' superstructures). Core `SoftBody/NodeBeam`; docs/vehicles.md.
- [x] Drivable cars, trucks, buses with crash deformation; tankers driving. Sedan, truck, bus, road tanker (four
  compartments); G to get in; checked against the 56 km/h frontal and the side pole (docs/vehicles.md).
- [ ] Trains on the map's rail network, couplers, derailment.

## M5: Water and ships

- [ ] Rivers and harbour from map data. (Until then a test basin in the test block, docs/water.md.)
- [x] Hull buoyancy by pressure integration: exact over each hull triangle clipped at the waterline (docs/water.md).
  Checked against the box barge's analytic draught, GM and GZ and the Wigley hull's exact integrals; a published GZ
  curve for a real hull form is still to add (no open source with offsets and GZ found yet).
- [x] Compartment flooding, bulkheads, free-surface effect, capsizing and sinking (2026-12-23): orifice flow through
  holes and openings, trapped air, bulkheads giving way by head, down-flooding; checked against lost buoyancy, the
  free-surface correction and the loll angle. In the game the workboat floods and settles as the model says and,
  holed everywhere, turns over and sinks to the basin's bed.
- [ ] Boats, ferries, a cargo ship and a tanker; weapons against hulls. (So far the 24 m workboat; the tools and C4
  hole it.)

## M6: Aircraft and helicopters

- [ ] Flight models, airframes as node-beam structures, fuel in the wings.
- [ ] Crashes into buildings coupling into the structure solver and the fire model.

## M7: Heavy weapons

- [ ] Penetration models; rifles to anti-tank missiles and artillery.
- [ ] GPU blast grid for urban channelling.
- [ ] Large bombs, fuel-air explosive, the small nuclear device (blast, thermal pulse, fires, cloud).
- [ ] City-wide event benchmark.

## M8: More maps

- [ ] Pick any place: the game builds a map from open data for the area you choose.
- [ ] Small towns, Chicago, Sydney and others as ready-made maps.
- [ ] Lava city (DESIGN.md section 1): a lava flow down the streets that sets fires and heats members; fell a
      tower across a street to turn it.

## Later

- Windows builds (Windows VM with Visual Studio Build Tools; see decisions.md).
- People as ragdolls, traffic, replays.
