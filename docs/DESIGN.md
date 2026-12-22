# Destructinator: design

A sandbox destruction simulator on real-world maps. Walk or drive up to anything (a corner shop, a fuel
tanker, a 90-storey tower, a cargo ship) and take it apart with anything from a screwdriver to a small
nuclear device. What happens next comes from simulated physics: loads, stresses, heat, fuel volumes,
water. Nothing is a canned animation.

Targets: **120 fps** on the development PC (RTX 5080, 24 threads, 122 GB RAM) with smooth physics, and good
graphics where they don't cost the frame rate. Linux first; Windows later.

This document says *how* each part is simulated and where the limits are. The order of work is in
[BUILD_PLAN.md](BUILD_PLAN.md); settled choices and their reasons are in [decisions.md](decisions.md).

## 1. What "realistic" means here

Every effect is computed from physical quantities with published engineering models, and checked against
textbook or measured results (section 12). It isn't scripted. Where a full first-principles simulation can't
run in real time (a 3D finite-element model of a whole tower at centimetre resolution, a fully resolved
combustion flow), we use the models engineers use for the same question: frame analysis for structures,
zone models for room fires, shallow-water flow for spills, compartment flooding for ships. These are real
simulations at the scale where the behaviour is decided, not shortcuts that fake the result.

Rules that follow from this:

- **Quantities are conserved.** A 34,000 L fuel tanker holds 34,000 L until it leaks, burns or evaporates
  away, and the fire lasts as long as that fuel does. Water entering a hull stays there until pumped or
  drained.
- **Tools work at their real rate by default.** A 30 kg breaker delivers its rated impact energy per blow.
  A steel column can't be jackhammered at all (you need a torch, a thermal lance or a cutting charge), and a
  1.2 m reinforced-concrete column takes a long time and needs its rebar cut. A **tool power** setting
  (1x real up to 100x) is there for impatience. It scales the tool, not the building's response.
- **Structures are designed, not decorated.** Every building gets a structural system sized the way an
  engineer would size it for its era and use, with real safety margins. So removing one column from a
  well-designed modern tower usually *doesn't* bring it down (the loads find another path), while an
  unreinforced 1890s brick walk-up is far more fragile.
- **Simulation sleeps when nothing changes.** An undisturbed building in equilibrium needs no computing.
  Every physics engine works this way, and it's how a whole city can exist while the action happens in one
  place. When something wakes, it's simulated in full.
- **Where we approximate, we say so** in this document and in the game's info panels.

### Scenes to aim for

Realism like the most physics-heavy games have, at a bigger scale: far more going on at once. Two scenes the
game is built toward:

- **A skyline coming down.** Charges on the columns of several towers, set off together, and every tower
  collapsing at once with its own debris and dust (the idea comes from the end of *Fight Club*). It needs many
  buildings simulated at the same time inside the frame budget (section 10), dust at city scale (section 6) and
  sound.
- **Lava through a city** (the idea comes from *Volcano*). A map where a lava flow comes down the streets of an
  evacuated city. Lava is a very viscous flow that cools and crusts as it goes: a heightfield flow on the terrain,
  like the fuel spills in section 6, whose viscosity and yield strength rise as it cools. It sets fire to what it
  touches, heats steel until it weakens (section 3.1) and buries rubble, and rubble dams it. The player can fell an
  evacuated tower across a street (charges on one side, so it leans and falls that way) to block the street and
  turn the flow. A tower falling as one piece needs its core and bracing: a bare frame drops its cut bays straight
  down (decisions.md, 2026-12-22).

## 2. Engine and code layout

Unreal Engine 5.9, C++. Rendering is Nanite (city geometry and fragments), Lumen GI (needed because
everything can move, so nothing can be baked), Virtual Shadow Maps and TSR upscaling. Debris rigid bodies use
Jolt Physics, drawn as instances (decision of 2026-12-19, docs/spikes/debris.md); Chaos handles the player
and world queries. Everything that decides what breaks and how is our own code.

```
Source/
  DestructCore/   plain C++ simulation libraries, no UObject: structure, materials, blast, fire,
                  fuel and fluids, flooding, node-beam soft bodies. Also built standalone with CMake
                  for fast unit tests and benchmarks (seconds, no editor).
  DestructGPU/    compute shaders (RDG): fluid grids, smoke and fire volumes, spill flow, blast grids.
  DestructMap/    real-world map building: OSM + city datasets -> terrain, roads, buildings, structure.
  DestructGame/   gameplay: player, tools and weapons, vehicles, UI, sandbox settings, saving.
  DestructEditor/ editor-only automation: asset kit generation, map baking, test levels.
core/             CMake project that builds DestructCore + tests + benchmarks outside Unreal.
tools/            build, test, offscreen-run, benchmark and release scripts.
```

DestructCore is the heart of the game, and it doesn't depend on Unreal. It can be tested in milliseconds and
validated against textbook cases without starting an editor, and it keeps the physics portable.

## 3. Structures

### 3.1 The model

A building is a **structural graph**: nodes (joints) and members.

| Member | Model | Examples |
|---|---|---|
| Column, beam, brace | 3D frame element (6 DOF per node, axial, bending, shear, torsion) | steel I-sections and box columns, RC columns and beams, timber posts |
| Slab | plate grillage (a grid of frame elements with the plate's equivalent stiffness) | RC flat slabs, composite steel deck, timber joist floors |
| Wall | shell panels, modelled as wide columns plus diagonal struts | RC core walls, load-bearing brick, infill masonry |
| Facade | non-structural panels hung on the frame: they add mass and wind area, and break off | curtain-wall glass, stone and brick cladding, precast panels |

Each member carries its **material** (concrete strength, rebar ratio and layout, steel grade, timber grade,
brick and mortar strength), its **cross-section** (it changes as tools remove material) and its
**temperature** (fire weakens it).

Materials and their temperature behaviour come from the design codes:

- Steel: yield and modulus reduced with temperature per EN 1993-1-2 (yield factor 1.0 up to 400 °C,
  0.78 at 500 °C, 0.47 at 600 °C, 0.23 at 700 °C, 0.11 at 800 °C), thermal expansion included, so heated
  beams push on columns.
- Concrete: crushing and cracking, rebar yield, spalling and strength loss with temperature per
  EN 1992-1-2.
- Masonry: very weak in tension, so walls fail by toppling and cracking. Timber chars at a rate set by
  its exposure.

### 3.2 Solving it

**Standing structures** use two solvers on the same frame model (status and measurements in
[structure-solver.md](structure-solver.md)):

- A **static linear solver** (sparse LDLT, Eigen, which ships with Unreal) gives each building its
  equilibrium under gravity at map load, so it starts pre-loaded as real buildings do. It also drives the
  inspect view (load and capacity of every member) while nothing moves.
- A **dynamic corotational solver** takes over when something happens: corotational 3D beam elements stepped
  explicitly in time, starting from the static state. Large displacements and rotations come out right
  (sagging, swinging, beams hanging in tension), as do dynamic effects (overshoot when a member goes
  suddenly, impacts). Floors carry a lot of mass, so the stable step is 2-3 ms, and a 30-storey tower runs
  5x faster than real time on one thread (measured). That's why explicit stepping was chosen over the
  implicit integration first planned.
- **Plastic hinges** form where a member end reaches its plastic moment (reduced by its axial force), so steel
  frames redistribute load as they really do. Members yield in tension and stretch. A hinge that rotates past
  its connection's capacity (0.05 rad for typical steel moment connections) fractures, and a member that
  stretches past its ductility ruptures. Concrete crushes and shears in a brittle way.
- Every step checks shear and buckling. When a part loses every path to the ground, it falls.

**Falling parts** hand over to rigid-body physics (Jolt). Each separated piece becomes a rigid cluster of
its members, whose bonds keep their strengths. Impacts (a falling floor landing on the one below, a tower
toppling onto its neighbour) are applied as loads on whatever is hit, and our structural check decides
whether that slab, beam or roof holds. Progressive collapse (pancaking, a tower leaning and tearing its
core, a corner peeling off) emerges from these rules and isn't animated.

**Fragments.** A concrete member that breaks shatters into pieces that follow its fracture pattern.
Patterns are precomputed per member shape (Voronoi with sizes from real concrete fragmentation) and fitted
to the actual break point. Rebar stays as bent steel. Steel members tear at connections and bend.

**Debris and dust.** Pieces down to about 10 cm are rigid bodies. Finer rubble is a granular particle
system, and dust is a volume in the smoke simulation (section 6). Rubble settles into piles that later
debris lands on. Thousands of separate 2 cm rigid bodies would cost the frame rate without looking any
different, so this is a resolution limit, not a fake.

### 3.3 Generated structure for real buildings

OSM and city data give each building's footprint, height, number of floors, use and often its year of
construction. They don't give its structural drawings. So each building gets a structural system
**designed** from its archetype:

| Era / type | System |
|---|---|
| Pre-1900 low-rise | load-bearing brick walls, timber joist floors |
| 1890-1945 high-rise | riveted steel frame with masonry cladding and terracotta fireproofing |
| 1950-1990 office | steel frame, concrete core, curtain wall |
| Modern supertall | high-strength concrete core and mega-columns, outriggers, composite floors |
| Residential mid-rise | reinforced-concrete flat-slab frame |
| Industrial / warehouse | steel portal frames, light roofing |

The column grid, core and member sizes come from a simple version of the real design process. Members are
sized for the building's gravity loads (EN 1991 / ASCE 7 dead and live loads) and wind, with the era's
safety factors. This is engineering-plausible, but it's not the real building's structure, and the game
says so.

## 4. Tools and weapons

Every tool is defined by its physics: energy per blow and blow rate, cutting rate per material, heat output,
explosive mass and type (as TNT equivalent), projectile mass, speed and penetration model.

| Class | Examples | How it acts |
|---|---|---|
| Hand tools | screwdriver, crowbar, hammer, sledgehammer, axe | impact energy and pry force on fixings, glass, drywall, timber, brick |
| Power tools | jackhammer / breaker, angle grinder, cut-off saw, rebar cutter, chainsaw | material removal at real rates; grinding and cutting for steel and rebar |
| Hot work | oxy-fuel torch, plasma cutter, thermal lance, thermite | cutting steel and concrete by heat; heats members (section 6) |
| Heavy plant | wrecking ball on a crane, excavator with hydraulic breaker or shear, bulldozer | real masses and hydraulic forces driving the structure solver |
| Explosives | C4, dynamite, linear cutting charges, demolition charges with timers and det cord | blast loads (section 5); cutting charges sever steel along a line |
| Firearms / launchers | rifles, machine guns, rockets, anti-tank missiles, artillery | penetration (de Marre / THOR-style models for plate and concrete), then blast and fragments |
| Fire | flamethrower, Molotov, incendiaries, napalm | burning fuel streams that stick and burn (section 6) |
| Big devices | fuel-air explosive, large bombs, a small nuclear device | blast, thermal pulse and fire at city scale |
| Vehicles as weapons | anything you drive or fly | mass and speed (section 7) |

Material removal (jackhammer, grinder, lance) works on a **damage volume** per member, a sparse grid at a few
centimetres. It reshapes the mesh you see (holes, exposed rebar, cut lines) and sets the remaining
cross-section that the structure solver uses. So the column you're chipping gets weaker in exactly the place
you hit it.

## 5. Blast

- **Conventional explosives**: peak overpressure, impulse and arrival time from the Kingery-Bulmash
  curves (as tabulated in UFC 3-340-02) against scaled distance Z = R / W^(1/3), with reflection on the
  surfaces that face the blast. Line-of-sight occlusion through the city geometry means buildings shadow
  each other.
- **Urban channelling** (large charges, later): a coarse compressible-flow grid on the GPU carries the blast
  wave down streets and around corners, replacing the empirical curves where the geometry matters.
- Loads are applied to facade panels (windows fail first, out to long distances), walls and members
  (dynamic response from the structure solver).
- **Nuclear**: blast scaled from Glasstone & Dolan's curves (cube-root scaling with yield and burst height),
  a thermal pulse that ignites materials it can see (fluence against ignition thresholds per material),
  the flash, the fireball and the rising mushroom cloud in the smoke simulation. Fallout and radiation are
  not simulated at first.

## 6. Fire, fuel and smoke

**Room fires**: each building's floors are split into compartments (rooms and open-plan zones) running a
**zone fire model**, the standard fire-engineering method:

- fuel load per floor area by use (EN 1991-1-2 Annex E: offices about 420 MJ/m² on average)
- ignition, growth, flashover, then burning either fuel-controlled or ventilation-controlled (Kawagoe:
  about 0.09 x A_w x sqrt(H_w) kg/s through the window openings)
- hot gas layer temperature from the energy balance
- spread through doors, failed windows, floor openings and shafts, and up the facade

Heat flows into the members (section 3.1), so a long fire weakens steel and makes beams sag and push on
columns. A fire alone can bring a building down this way, as real fire-induced collapses have.

**Liquid fuels and spills**:

- Tanks (vehicles, tankers, storage tanks, aircraft wings, ships' bunkers) hold their real volumes in
  compartments. A hole drains each compartment through the orifice equation Q = Cd x A x sqrt(2 g h), so
  the flow drops as the level falls.
- A jet or splash in the air is particles. On the ground the spill becomes a **shallow-water flow** on the
  terrain and road surface: it runs downhill, pools at kerbs, pours into drains and spreads to its real
  thickness.
- Pools evaporate and burn at measured burning rates (gasoline about 0.055 kg/m² per second, so about
  4 mm of depth a minute). Flame height (Heskestad) and radiated heat follow, and nearby materials and
  vehicles heat up and catch fire.
- **Pressurised tanks** (LPG trucks, gas cylinders) can BLEVE: the fireball's size and duration come from
  the released mass (CCPS correlations), and the tank's fragments fly off as projectiles.
- **Vapour clouds** that drift into an enclosed or cluttered space and ignite explode (TNO multi-energy
  method).

**Smoke, fire and dust visuals**: GPU grid fluids in the regions where something is burning or collapsing,
rendered as volumes. The resolution adapts to distance and to the frame budget. The amount of smoke and
heat comes from the fire models above, so the visuals are a view of the simulation, not a separate effect.

## 7. Vehicles

All vehicles share a **node-beam soft-body solver**: a lattice of nodes and beams with real stiffness,
yield and fracture, integrated in about 2 kHz substeps across the worker threads. It's the same method
BeamNG uses for crash deformation. The visible mesh is skinned to the lattice, so dents, crumple zones and
torn panels are the simulation.

- **Cars, trucks, buses**: tyre model, suspension, drivetrain. Tankers carry fuel compartments
  (section 6).
- **Trains**: rail-constrained vehicles with couplers. Derailment when the wheel's lateral to vertical force
  ratio passes Nadal's limit, after which cars pile up as soft bodies.
- **Helicopters**: blade-element rotor model. Rotor strikes and tail-rotor loss behave as they really do.
- **Aircraft**: surface-by-surface aerodynamics. The airframe is a node-beam structure, and the wing tanks
  hold Jet A. Flying into a building transfers its real mass and speed into the structure solver, and its
  fuel becomes spills and fires.
- **Boats and ships**: section 8.

## 8. Water, buoyancy and flooding

- **Buoyancy**: pressure integrated over each triangle of a hull's waterline-clipped mesh, which gives
  forces and moments together, so heel, trim and stability (metacentric height) emerge from the hull shape
  and the loading.
- **Flooding**: hulls are divided into their watertight compartments. A hole below the waterline floods its
  compartment at the orifice rate for its depth. Water spreads through doors, hatches and failed bulkheads.
  The free-surface effect of partly filled compartments reduces stability. Ships list, trim by the head,
  capsize when they lose stability, or sink when they lose buoyancy, according to where they were hit.
- **Water bodies**: rivers and the harbour from map data, with waves for the visuals. The water surface and
  currents are part of the map.

## 9. Maps from real places

The first map is **Midtown Manhattan**. Maps are built from open data by a map builder (`DestructMap`):

| Layer | Source |
|---|---|
| Buildings (footprint, height, floors, use) | OpenStreetMap; for New York, NYC Open Data building footprints (roof height, year built) and MapPLUTO (floors, building class) |
| Roads, rail, sidewalks, street furniture, trees | OpenStreetMap |
| Terrain | USGS 3DEP 1 m elevation for the US; Copernicus GLO-30 elsewhere |
| Water and riverbeds | OSM coastline and water polygons; NOAA bathymetry |

Map data is credited in the game and in THIRD_PARTY_NOTICES (OSM: © OpenStreetMap contributors, ODbL).

**Rendering at city scale**: buildings are assembled from a modular kit of Nanite meshes (structural members,
facade panels, windows, roofs), placed as instances. A building is thousands of instances of a few dozen
meshes. That's how Nanite reaches city scale, and each structural member is already its own piece, ready to
break. Maps are stored in our own compact format and assembled at load time, so new places don't need
editor work, and later the game can build a map for any place you pick.

## 10. Performance: 120 fps

The frame budget is **8.3 ms**. Output is 4K, rendered at about 1440p internally and upscaled with TSR.
Initial targets, to be measured from the first build onward:

| Where | Budget |
|---|---|
| Game thread | ≤ 3 ms |
| Physics and simulation (worker threads, in parallel with rendering) | ≤ 6 ms of wall time per frame, spread over ~20 threads |
| GPU: Nanite + VSM | ~2.5 ms |
| GPU: Lumen | ~2.5 ms |
| GPU: volumes, particles, translucency | ~1.5 ms |
| GPU: post + TSR | ~1 ms |

How it holds:

- **Fixed physics step** (120 Hz for rigid bodies, 2 kHz substeps for soft bodies, implicit steps for
  structures), interpolated for rendering. The picture stays smooth when the simulation is busy, and the
  simulation stays stable when the frame rate dips.
- **Sleeping**: anything in equilibrium costs nothing (section 1).
- **Asynchronous heavy work**: structural re-factorisation and map assembly run on worker threads and never
  block a frame.
- **Graphics scale first**: when the frame is over budget, the scalability system lowers graphics settings
  (volume resolution, Lumen quality, debris lifetime) before it touches simulation accuracy.
- **Measured continuously**: scripted benchmark scenes (jackhammer a column, demolish a tower, tanker fire,
  ship hit, nuke) run offscreen and record frame-time p50/p99 and per-system timings with Unreal Insights.
  A change that breaks the budget is caught when it's made.

The hardest case is a city-wide event (the nuke), with thousands of buildings failing at once. It will be
measured and tuned on its own, and the outcome documented honestly.

## 11. Sandbox and UI

- Map picker; spawn menu (vehicles, ships, aircraft, props, people as ragdolls later); tool and weapon
  wheel.
- Time controls: pause, slow motion down to 1/100, step, and a free camera (to watch a collapse from
  anywhere).
- Inspect mode: point at a member to see its material, load, capacity used (as a percentage) and
  temperature, or show the whole building's stress as a colour overlay. You can watch a building redistribute
  its load as you cut it.
- Settings: tool power, graphics scalability, simulation detail ceilings.
- Saving and restoring sandbox state, and replays.

## 12. Validation

Every model gets a test against a known answer before it goes into the game. These live in `core/tests`
and run in seconds:

- Structure: cantilever deflection (PL³/3EI), portal frame moments, Euler buckling load, plastic collapse
  load of a beam, a frame's natural frequency; a code-designed frame survives single-column removal (GSA
  alternate-path rule) while an under-designed one doesn't.
- Fluids and fire: tank draining time against Torricelli's law; pool burning rate and flame height against
  the correlations; volume conservation in spill flow; compartment fire temperatures against the Eurocode
  parametric curve.
- Water: hydrostatic equilibrium and GM of simple hull shapes against analytic values; flooding time of a
  holed compartment.
- Blast: overpressure and impulse against the UFC 3-340-02 tables.

## 13. Releases, updates and reports

- Linux tarballs on GitHub Releases. At start the game checks the repo's latest release; if there's a newer
  one, it offers to download it, checks the SHA-256 and swaps the files.
- Crash and problem reports go to the VPS through the shared app-reports C++ reporter (crashes are reported
  on the next start), and there's a "Report a problem" button. The README says what a report contains.
- Windows builds come later (Unreal can't build Windows C++ targets on Linux; see decisions.md).

## 14. Art and licences

- Code: GPL-3.0-or-later with an additional permission to link with Unreal Engine (LICENSE,
  LICENSE-EXCEPTION.md). The engine itself stays under Epic's EULA.
- Art in the repo: open licences only (CC0 first: Poly Haven, ambientCG; our own procedural meshes and
  materials). Fab / Megascans assets can't go in a public repo. Each asset's source and licence goes in
  `assets/MANIFEST.csv`.
