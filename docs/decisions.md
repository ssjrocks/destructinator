# Decisions

Settled choices, newest first, with the reasons. Change one only with a new entry that says why.

## 2026-12-24: city buildings have fronts by their record, and the massing wears them as a material

A building that goes live gets the kit's facade, chosen by its record; the buildings that aren't live show the same
front drawn on their massing (docs/kit.md, "City buildings").

- **One rule for both.** `DestructFront` picks the kind, the wall and the windows a bay; the facade and the massing's
  material both ask it, on the grid the designer will use. So the swap from one to the other keeps colours, bays,
  storeys and windows, without storing anything with the map.
- **A material, not kit instances, on the massing.** Midtown's 3574 buildings would take millions of parts. The
  pattern costs no triangles and no memory but four UV sets, and 6 ms at load.
- **The frame stands back, not the front out.** The facade hangs outside the columns, so with columns on the outline
  the front stood up to a metre over the sidewalk and in the neighbours' walls. The city's designs set the outer lines
  back instead; the test block's and the archetype tests' stay as they were (`insetEdge` is off by default).
- **Lot-line walls are blank.** Where a neighbour stands against a wall the live building has common brick and no
  windows, as real ones do.

## 2026-12-24: city buildings are massing until wanted, designed on threads, on levelled ground

A city map's buildings (397 on Bryant Park, 3574 in Midtown) are massing until the player has business with one
(docs/maps.md, "Breakable buildings"); then its structure is designed from its record and an `ADestructBuilding` takes
its place.

- **On demand, not at load.** Designs take 0.02-1 s for most buildings and 10-40 s for the biggest towers, and a live
  frame holds thousands of members. So a building goes live when the player comes within 60 m, aims at it, or a
  collapse may reach it, up to 8 at once, and goes back to massing (keeping its design) 5 s after nothing wants it.
- **Everything slow on a worker.** The design thread also sets up the frame as `BeginPlay` would (its static
  equilibrium and 0.2 s settled): spawning a brick building took 90-140 ms on the game thread before, 1-11 ms after.
- **The footprint is levelled.** A frame stands on level ground at its record's ground height, the lowest round it;
  the terrain under it follows the slope. With the terrain left as it was, the wreck of Bryant Park's 6-storey
  building lay under the debris world's ground, up to 1.9 m of it at the back, and the debris on top kept waking it:
  in 2 of 3 runs it was still moving 2 minutes after the cut. With the footprint levelled, as a ground floor is cut
  into a slope, 4 of 4 came to rest within 34 s. The ground round it is levelled too, out to 1.5 m: the members on the
  outline are centred on it, and a corner column, cut free, lay 1.4 m into the hillside behind the mesh's one-sided
  faces and fell through it (3 of 3 runs); with the margin, none of 3. The grid's triangles the footprint's edge crosses are split to 25 cm
  rather than cut out, so the mesh stays closed: a hole with a separate floor would leave seams and gaps debris
  catches on or falls through.
- **Ground work on workers.** Levelling a tile and welding its debris mesh took 13-63 ms of a go-live on the game
  thread; on a worker, with its two results put in in later frames, a go-live takes 1-7 ms.

## 2026-12-24: the spawn menu places on the ground in view, and a city's ground goes into the debris world as tiles

The spawn menu (docs/ui.md) puts vehicles and tanks where the player looks, or says why it can't.

- **Where you look, side on, or a reason.** A card puts the thing on the ground the view meets within 60 m, its left
  toward the player, or refuses with what's wrong (no ground, the basin, a slope, something in the way) rather than
  moving it somewhere the player didn't choose. Buildings' members exist only in the debris world, so the room check
  traces a 25 cm grid of lines there as well as Unreal's overlap.
- **City ground as 4 m tiles laid near the player and the vehicles, from the game side.** Vehicles and debris live in
  the debris world, whose ground was the test block's flat slab: on a city map they stood up to 23 m off the drawn
  street. Boxes fitted to the drawn ground (sidewalks and kerbs included) need only `addSolid`, cost a few cm where a
  tile crosses a kerb, and are laid on demand, so a 2 km map never needs its 270 000 tiles at once. They were written
  before `addMeshSolid` ("a city's ground in the debris world is one-sided meshes") landed. **Replaced the same day**
  by the city's own meshes ("city buildings are massing until wanted", above): the city's triangles are exact, and
  with both the ground was doubled, the boxes a few cm off the mesh making bumps. `CoverGround` now puts the city's
  mesh tiles in round the player, the vehicles and what is placed; the 100 m-deep floor stays.

## 2026-12-24: tools have settings, from makers' figures, and the defaults stay as they were

Shift and the mouse wheel change the setting of the tool in hand (docs/tools.md has every figure and source).

- **Sizes that are sold, not a slider.** Discs, breakers, tips, rods, M112 blocks and balls come in sizes with published
  power, impact energy, oxygen or mass, so a setting can be checked against a data sheet. Hammers and sledges are the
  exception: no measured head speeds were found, so a swing of constant work and steady power sets them.
- **Each default gives the rates the tools had.** The others scale from it: grinders by motor power over kerf, breakers by
  impact power, lances by oxygen. A setting then says how tools compare, and the game's calibration stays in one place.
- **Torch tips differ in the plate they can cut, not in speed.** That is how the maker's chart works. The chart's speeds by
  thickness were left out, because following them would have changed the default tip.
- **A grinder goes only as deep as its disc reaches in solid sections**, the default one too. It could cut through a
  concrete column before, which no hand grinder does.
- **Detonator delays are a maker's series** (Dyno Nobel's NONEL MS, 0 to 1000 ms), chosen as each charge is placed. One
  press fires them all, as with real in-hole delays, so a blast can't cut off the charges after it.
- **Wrecking balls up to 8,000 lb**, from OSHA's limits (half the crane's rated load, a quarter of its line's strength)
  and the crane's own measured tipping load.

## 2026-12-24: debris jammed under fallen floors isn't thrown: a limit on what the contact solver carries over

- **The fault.** In most fellings of the steel tower some piece of the heap left at 60 to 150 m/s, up to 190 m away or
  onto the walk-up behind the tower, where a fall from the roof gives 28 m/s. Jolt starts each step from the last
  step's contact forces (warm starting). A felled tower's floors lie inside one another (slabs don't meet slabs in the
  frame), and a piece among ten of them and their beams is held from both sides by things that don't give: the
  opposing forces grew step by step, to millions of times the piece's weight, and one side going let the other's loose
  on it.
- **Found by replaying the game's own runs.** `DC_DEBRIS_JOURNAL=PATH` writes every call that changes the debris world;
  `DC_JOURNAL_FILE=PATH dc_tests debris_journal_from_the_game` makes them again in 16 s, and a nudge to the friction in
  the seventh decimal (`DC_JOURNAL_SEED=N`) makes each replay another fall. Of 34 replays 13 threw a piece at over
  about 40 m/s; with warm starting off, none did. No bounce, no swept motion and no island splitting didn't cure it.
- **The limit (`DebrisSettings::warmStartCap`, 3 m/s).** A contact point carries over no more than would give the
  lighter of its two bodies 3 m/s. It is a small patch to our copy of Jolt (`PhysicsSettings::mMaxWarmStartVelocity`,
  marked "(Destructinator)"): Jolt can only have warm starting on or off. In the test's pressed heaps the fastest piece
  goes from 17 to 3 m/s. A heap at rest is far below the limit and settles as it did (of about 450 pieces, 16 awake
  after 90 s, 18 before; ten falls each).
- **Not a share of the forces.** Carrying over 90 % of them (Bullet's way, 85 %) also stops the throws, but the tower's
  heap then never came to rest: 270 pieces still awake after 90 s.
- **A pinched piece passes every solid it is held deep in.** The pinch rule followed one solid a piece, and let it
  through four at most; it now counts each by itself, with no limit.
- **Debris landing on a loose part of the frame goes on with it (`DynamicFrame::applyLandingBlow`).** Most of those runs
  also made one beam into debris at 30 to 190 m/s. The debris world stops a landing piece dead on a member, and the
  blow is what it took to stop it; the frame gave that to the member's ends before the debris' mass was on them (it is
  averaged in over half a second), so a loose 370 kg beam took the whole momentum of a 6.8 t slab by itself. On a part
  that nothing holds up, the mass now joins first: a plastic impact. A part that is held up takes the blow as before:
  the frame behind it takes it, and debris joining floors at once had changed how the 30-storey tower comes down.
- **The result.** Six fellings of the tower with both changes: the fastest piece 24.7 to 32.6 m/s, and none made
  already moving at over 25 m/s (`DC_DEBRIS_KICKS=1` and the game's warning report them). A light piece hit by a slab 20
  times its mass can still leave at up to twice the slab's speed. `tools/test_game.sh` fails above 45 m/s.

## 2026-12-24: heavy debris meets the player in Unreal's movement, through collision boxes

- **Collision boxes on heavy pieces, not the player's capsule in Jolt.** The player walks by Unreal's character
  movement, which only sees Unreal's collision, and its capsule in the debris world is a kinematic body: Jolt lets
  nothing push a kinematic body, so every piece gave way to it. Making the player a Jolt character would mean moving
  the whole of the player's movement out of Unreal (walking, stepping, the crane's seat). So pieces of
  25 kg and more ignore that capsule (`DebrisWorld::setPushLimit`), and those within 4 m get collision-only boxes, as
  members and slabs already do (`UDestructPlayerDebris`). Unreal then stops the player on them, steps and climbs onto
  them, and carries the player on a moving one, with no new movement code. Under 25 kg the capsule still shoves:
  wading through brick rubble is right, and a box on every small piece would be hundreds of boxes in a fallen
  building's dust.
- **What Unreal can't do is be pushed: a box teleported into the player only overlaps it.** `pushCapsule` takes the
  player out of the pieces it is in, by their exact boxes, with the plastic impact's speed. A player on the ground is
  taken out sideways, never down. Jolt's way out of a beam landing on the head is down, into the ground, and the
  beam fell through the player.
- **The player's weight and push go to the pieces (`DebrisWorld::bearOn`).** The weight bears as a force in Jolt, and
  as mass in the load pass, so it reaches the structure under the pile as a piece's own mass does. Stepping onto a
  piece, or 0.25 m along it, wakes it: asleep or frozen it would ignore the weight, and a beam balanced on an edge
  wouldn't tip as the player walks out on it. Walking into a piece pushes it with 0.6 of the player's weight at most.
  That's friction under shoes on rubble: 470 N, by the debris' friction (0.7) enough to slide up to about 70 kg
  along the ground, not a 100 kg beam.
- **What is left:** a piece that knocks the player aside isn't slowed by them, and nothing hurts the player yet.
  Riding a moving piece is left to Unreal's based movement and isn't checked.

## 2026-12-24: dust as coarse simulated air in boxes that follow their cloud, ray-marched; rubble without bodies

- **A volume, simulated.** A collapse's dust has to rise with its heat, roll out along the ground, drift with the
  wind and settle over minutes, at the scale of a city block, with several towers at once. Sprites can't spread or
  settle as a cloud does; volumetric fog has no flow. So each falling building gets a box of coarse air (64 cells
  across, 2.5-12 m each), with heat and two sizes of dust, stepped on a worker 20 times a second; the box follows its
  cloud. Mixing finer than the cells is modelled (surface-layer eddies, Smagorinsky), not resolved. Measured: about
  0.5 ms of GPU and 0.5 ms of game thread at the median for three collapses at once (docs/effects.md).
- **Drawn by a ray march that composites the dust over the scene itself, at full opacity.** Unreal 5.9's
  Substrate conversion hides the scene behind an unlit translucent material wherever its opacity is between 0 and
  1, in every blend mode tried, which drew thin dust black. Cost: translucent things behind the dust are covered
  by it. Revisit when the engine's handling changes.
- **Rubble as instanced particles**, not rigid bodies: thousands of fragments under 10 cm, ballistic, resting on
  the floor under them. The debris world keeps its bodies for pieces that matter to the structure and the player.
## 2026-12-24: road tankers carry the fuel models on the vehicle's lattice

- **The tank follows the lattice, not a rigid body.** Each compartment's centre and axes come from its payload
  group's nodes every step, and its fuel's mass goes back to those nodes as payload. So a tanker that drains gets
  lighter where it drains, and a crash that bends the tank moves its holes with it.
- **Crash tears come from broken beams.** The lattice already says where the tank's structure failed, so a breach
  is placed and sized from the beams that broke round a compartment (an estimate per beam, docs/fuel.md), not from
  a separate impact criterion. Liquid surge isn't modelled, so a tear above the liquid spills nothing.
- **The tank is round in the fuel model** (a circle of about the elliptical tank's area): the compartment model
  has round and box shapes, and the level-volume curve of an ellipse of that area is close enough for drainage.

## 2026-12-24: every building gets the structure of its era and use, designed by analysis

DESIGN.md section 3.3 asks for a structure under every map building, sized by load. `ArchetypeDesigner` makes one
from the map's building record (docs/archetypes.md).

- **Six systems, chosen from year, use and height.** Brick walls and timber joists, a riveted steel frame, a steel
  frame with a concrete core, a supertall (core, mega-columns, outriggers), a concrete flat slab, steel portal frames.
  MapPLUTO's class gives the use, else OSM's `building=*`. A building with no year is taken as 1910 up to six
  storeys and 1965 above. What a city of records needs is a plausible structure for each building, not its drawings.
- **Fitted to the footprint, then designed by analysis.** A grid of whole bays goes on the footprint's smallest
  rectangle, and members start from hand sizing. Then up to ten passes analyse every load case and raise what fails.
  The codes are those of the building's year: AISC allowable stress before 1986, LRFD after, ACI 318-63, -71 or
  current, the 1901 New York code for brick. Hand sizing alone left the tall ones failing under wind and
  overturning: first-pass ratios of 3 to over 100, at core walls and outrigger columns. Analysis is what finds the outriggers' chords, the
  mega-columns' shear and the walls' bars.
- **Cores are walls as the block of flats' are, strips and bands**, with L-section corners. Each tier's thickness
  and bars are designed apart: thickness for compression and shear, bars for bending and the overturning's tension.
  Floor beams meet a core on pinned connections, as on shear tabs.
- **Supertalls are gravity framing on a core.** The perimeter has mega-columns only, at the core's stress so they
  shorten alike. Outriggers come about every 17 storeys, their chords and every floor beam pinned at both ends. Rigid
  beams there, and chords fixed into the columns, made forced members that grew without end: their demand rose with
  their stiffness.
- **Lightly loaded concrete columns and walls get the flexural φ.** ACI's φ rises from 0.65 to 0.9 as the thrust
  falls below 0.1 f'c Ag. Without it, 432 Park's perimeter columns under wind uplift stayed 2 % over at the bars'
  limit.
- **What it changes in the game.** City maps can build any record (`ADestructBuilding::SetBuildingRecord`). Design
  takes from milliseconds to tens of seconds (432 Park), so maps should design when they are built, not at play
  time. A core building still can't be felled as one piece (BUILD_PLAN M2, 0.6.0 note).

## 2026-12-24: fire is a zone model per bay, its members heated by the Eurocodes

- **A zone model, not CFD.** Each room is a smoke layer over air, as in CFAST and OZone, and becomes one zone by
  EN 1991-1-2 Annex D. Every room's pressure is solved together, so the vent flows come out of the physics, not out
  of a curve. Burning is limited by the oxygen there. A building's 160 rooms run at 60 fire seconds a game second
  within 4 ms a tick.
- **Fuel by the code.** EN 1991-1-2 Annex E: fire loads, t² growth, heat release per area and decay by occupancy.
  EN's parametric curve, MQH and Thomas are the tests, not the model.
- **A room per floor panel.** The rooms come from the structural model the frame is built from, so any building
  type burns without its own layout code. The layout is open plan between bays unless the model has walls on the
  line.
- **Members heated their own way.** Steel is lumped with sprayed protection sized for its rating. Concrete,
  brick and timber are heated through 1D profiles of their faces. The frame takes the weakening through one call
  per member (`setMemberFire`), and the frame's own failure rules do the rest: no fire-specific collapse logic.
- **Spread across open plan by the flames.** A floor of desks lights the next bay when the burning area reaches the
  bay line, at about 5 mm/s (travelling fires: 1.4–19 mm/s). Heating alone, as through a doorway, kept a 64-bay
  floor from spreading.
- **A sealed floor chokes.** Behind intact glass a fire on a big open floor runs out of air before it can break a
  pane, as real ones do. The `fire` command can throw the fire in through a window instead.
- **Fuel's heat is sample-and-hold.** `AddExposure` holds until the next call for at most 2 s, so the fuel stream
  can call it once a tick or once a second. Fuel's stand-in steel heating is gone: a member is heated once, by
  the fire's model, from its rooms and fuel's fires together. In `fuelstep`'s jumps the buildings' fires are
  stepped along and weaken their members, but the frames only move after the jump.

## 2026-12-23: city maps are our own files built from open data, loaded at run time

Midtown (M2) and later any place a player picks (M8) need maps made from real data by a tool, not by hand.

- **Our own file, not Unreal assets.** `tools/map/build_map.py` writes `maps/<id>.dcmap` (docs/maps.md): a JSON
  header the map picker reads alone, then binary chunks (terrain, buildings, building parts, street surfaces,
  centrelines, props). The game reads it with plain file reads in both the editor and the packaged game, so a map
  needs no editor, no cook and no engine version, and M8's in-game builder can write the same file.
- **Sources.** OpenStreetMap for streets, tags and furniture; NYC Open Data for what the city surveys better
  (building footprints with roof heights, tax lots with floors and building class, sidewalk and roadbed polygons,
  curbs, every street tree); USGS 3DEP for the ground. Values are kept raw, 0 meaning unknown: the archetype
  designer (docs/maps.md, `dc::map::BuildingRecord`) decides what fills a gap.
- **Frame.** Local transverse Mercator metres round the map's middle, NAVD88 heights: exact enough over a few km
  and the same axes as the solver's (x east, y north, z up), so a building record goes straight to the designer.
- **Played on the empty Entry level.** The game mode spawns `ADestructCity`, which builds the scene from the file
  in 250 m tiles (procedural meshes for the ground and building massing, instanced meshes for props): one code
  path for every map, and tiles are the unit for streaming later.
- **Licence.** A map is a Derivative Database of OpenStreetMap, so `maps/*.dcmap` are offered under the ODbL 1.0,
  with each map's credits in its header and in THIRD_PARTY_NOTICES.md.

## 2026-12-23: vehicles are node-beam soft bodies, stepped inside the debris world

- **A node-beam lattice, not rigid bodies with damage.** Crash deformation is the point of the game's vehicles, so
  the body itself is the physics. Its beams crush and stay crushed (elastic, then perfectly plastic, densifying when
  folded flat), and the same solver can carry aircraft and ships later. Unreal's Chaos vehicles and rigid bodies
  were not used: they can't crumple.
- **In the core, at 2 kHz.** Semi-implicit Euler in substeps of at most 0.5 ms, with every design's stiffest beam
  kept inside that step. It costs 0.1-0.35 ms a frame per vehicle and needs no Unreal to test.
- **Contact by the vehicle, blows through the debris world.** The vehicle tests its own nodes and skin points
  against the debris world's boxes at its own substep. Pieces get impulses in Jolt. Solids get summed blows through
  `DebrisWorld::addBlow` between advances, and the main session owns `DebrisWorld`, so the vehicles stream
  doesn't edit it.
- **Calibrated to published crash tests.** The sedan was calibrated to the 56 km/h full-frontal rigid barrier
  (crush, CFC 60 peak, time to stop) and a 29 km/h side pole. Its cells and beams are weighted by the mass they
  carry, and only straight beams and single diagonals are used: longer diagonals made a stiff engine-to-firewall
  path that spiked the pulse to 70 g. Sources and limits are in docs/vehicles.md.

## 2026-12-23: ships: their own rigid-hull integrator, quasi-static floodwater, a basin built at play time

- Hulls are stepped by their own 6-DOF integrator in DestructCore (`dc::water::Vessel`), not as Jolt bodies. Their
  buoyancy, added mass and floodwater (its mass, inertia and centre) change every step, and staying stable at 120 Hz
  needs an implicit solve with those terms' Jacobians; Jolt has no added mass and no inertia that changes. The cost:
  a boat doesn't collide with debris or the crane yet (a kinematic Jolt proxy driven from its pose, with its contact
  forces fed back, would do it).
- Floodwater is quasi-static: a level surface in each compartment at every step, its weight at its centroid. That
  gives the free-surface effect exactly in statics and keeps a step cheap (about 50 us for the workboat); sloshing
  and flow along a compartment are left out.
- Radiation damping is a fraction of critical per mode (heave and pitch 0.25, roll 0.03), not computed from the
  hull: periods are right (stiffness and strip-theory added mass), decay rates are estimates (docs/water.md).
- The test basin is built at play time (the ground slab hidden and put back round it in four pieces, quay walls,
  floor, slipway) rather than in TestBlock.umap, so the map and `make_content.py` don't change before the city maps
  bring a harbour.
- Superstructure is rigid and only its corners touch the bed; crushing it belongs to the node-beam solver.

## 2026-12-23: fuel: published engineering models, a lumped BLEVE tank, TNT-equivalent vapour-cloud blasts

The fuel models (docs/fuel.md) are the ones fire and process-safety engineers use, each cited in the code:
Babrauskas burning rates, Heskestad and Thomas flames, Mudan's solid-flame radiation with the NISTIR 6546 radiant
fraction as a cap, EN 1991-1-2 Annex C for heat on members in and above a flame, shallow-water spills (HLL with
hydrostatic reconstruction) leaving TNO's 5 mm film, NFPA 58 relief valves, CCPS fireballs and blast energies,
Briggs and van Ulden for clouds.

- **A pressurised tank is one lumped saturated mixture**, not a stratified liquid and vapour. Stratification
  raises the pressure faster than the mean temperature says; we don't have data to tune it, and the lumped model
  with DIERS pool swell and two-phase relief already gives the behaviour a fire test shows (the valve opens, the
  wall over the liquid weakens, the tank fails at or above its set pressure). It fails earlier than RAX 201 did;
  docs/fuel.md says by how much and why.
- **Vapour-cloud explosions use TNT equivalence**, not the TNO multi-energy or Baker-Strehlow-Tang methods: their
  blast charts weren't available to us, and the game's blast loading (`Physics/Blast`) already works from a TNT
  mass. Only the cloud inside congested space (building frames, medium congestion) explodes; the rest is a flash
  fire.
- **Heat reaches members through the fire stream's exposure** (`{qInc, gasT, hc}` per member per step), agreed with
  that stream, so one model (EN 1993-1-2) heats and weakens steel whatever the fire. The fuel actor keeps no
  temperatures of its own: it reads them back from the fire's model.
- **Burning spills don't feed clouds.** Vapour from the wet edge of a burning pool burns at the flame spreading
  over it (gasoline's flash point is far below the ground's temperature), rather than being released as a cloud
  that the fire then lights as a flash fire every second.

## 2026-12-23: the UI is Slate in code; scripted runs start in play with default settings

- **Slate, built in C++, no UMG assets.** The repository builds from code and CC0 art only (no hand-made binary
  assets), and a UMG widget blueprint is a binary asset. Slate widgets in C++ need none, can be read and reviewed as
  text, and are what the report dialog already used. docs/ui.md has the screens.
- **The game starts at the main menu, over a slow orbit of the test block; scripted runs start in play.** Tests and
  benchmarks start straight in the map, as they always have; `-DcMenu` starts a scripted run at the menu to test it.
  Only "Back to the menu" opens a map at the menu: a city map opened from the picker (or by its loader) goes straight
  to play, so the map registry needs no option for it.
- **Only the pause menu pauses.** The main menu shows the map's buildings standing in the real simulation, and the
  spawn menu doesn't stop debris falling: pausing them would hide what the game is.
- **Scripted runs use the default settings and save nothing** (unless `-DcUserSettings`): a player's settings would
  otherwise change tests and benchmarks (tool power alone changes every cut), and a test's changes would end up in
  the player's file. The settings test loads and saves in a Saved folder of its own (`-saveddirsuffix`).
- **The simulation ceilings are the knobs the game already has:** debris pieces kept, Jolt's threads, and building
  motion per frame. Each changes how much is simulated, not how it is simulated, so a lower ceiling makes things
  stop sooner or run slower, never behave less realistically.
- **Spawned props are debris pieces** with real sizes and masses: the debris world already makes them fall, pile,
  load floors and be thrown by blasts, so props needed no physics of their own.

## 2026-12-23: the building kit draws, the boxes stay the solids
Buildings were engine cubes in one material. They are now drawn with a kit of Nanite meshes made in code and one
procedural material (docs/kit.md), with each era's facade hung on the frame.

- **The drawing is split from the solids.** Members, slabs and debris stay boxes for the solver, the debris world
  and the player; a kit mesh is scaled to the same box. So the solver's and debris' behaviour don't change, and the
  kit can change without touching the physics.
- **Made in code, no imported art.** The meshes are built vertex by vertex (`dc.MakeKit`) and the material is one
  Custom node, so the whole kit is our own (GPL) and rebuilt from source; textures would have meant downloads and
  a texture budget, and procedural patterns hold up at any distance.
- **Patterns in building metres.** The material takes each instance's frame and lower corner as custom data, so
  courses and joints run on across instances, and broken faces show the same brick or rebar.
- **The facade carries nothing.** It follows the frame's nodes and breaks by the frame's racking, stretch and
  warp, by the members it hangs on, and by blast pressure; it adds no mass or stiffness to the solver. The windows
  are light, but the 1930s tower's masonry cladding (about 1.8 t a metre of perimeter a storey, as drawn) is not in
  the tower designer's dead load: a known gap, to be added there as a perimeter load.
- **Glass is a one-faced pane out of shadows, Lumen and ray tracing**, not a translucent material: translucency
  with Lumen costs a pass per layer and doesn't light the rooms, and the player inside must see out.

## 2026-12-23: friction and resting faces on slabs; equal steps; rigid ground when asleep; debris rests where it touches

The steel tower cut along one side, or felled with a notch, didn't come to rest: in the game `waitrest` timed out
after 3 minutes in two runs of three of the side cut and in every run of the notch, and in the core's probe, with
no debris, the frame never rested either.

- **Friction on a slab was only a damper.** It stopped at most a share of the sliding speed each step (0.02-0.5,
  from the node's stability margin), so a node held well inside friction on a sloping slab crept down it at
  whatever speed the damper let it: a 4 m column lying on a fallen floor at 26 degrees slid at 2 cm/s for half a
  minute and more, pushing 1 kN against 4 kN of friction, and the frame stepped on. Now static friction is a spring
  in the slab's plane, from the point of the slab the node stuck to (kept as weights of the triangle's corners, so
  it moves with the slab, and carried over onto the slab's other half or the next slab) to the node: as stiff as
  the normal spring, the old stop its damper, the whole capped at mu N, past which the node slides and the point
  follows. At right angles to the normal spring and no stiffer, it leaves the node's stiffest direction, and the
  stable step, as they were. A stop like the ground's was the alternative: it would push the slab's light corners
  with the node's whole weight's worth of friction. A core test sets a 2 m offcut on a slab sloping 10-40 degrees:
  it holds to 25 (with the damper alone it crept 1.0-1.4 mm/s at 20-25) and slides at g (sin a - mu cos a) at 32
  and 40.
- **A resting face on a slab was only a damper too.** Worked out with the contact, before the node's other moments
  are known, it took at most a share of the turn the node already had, so a node on a slab turned under any
  moment, only slowed: 110 s after the notch cut a column's top joint lying on a fallen slab turned back and forth
  at up to 0.13 rad/s, swinging the free end of the 4 m column piece 19 cm up and down, and the frame never rested.
  Now it is a stop, as on the ground, in the node's own step: of the turn the step would make, up to the normal
  force times the half-width. A core test stands a 2 m piece of 0.3 m box on a slab: it stands at 3-8 degrees from
  upright and tips over at 9.5 and more (its weight past the edge of its base at asin(2 r / L) = 8.6).
- **An advance is equal steps.** It took whole stable steps and a short one for the rest. Each length is stable, but
  for contacts sized to most of what the stable step leaves, the two in turn are not (symplectic Euler: for omega h
  = 1.9 and a step 0.4 of that, the two steps' map has a trace of -2.99, past -2): the column piece above, advanced
  0.5 ms at a time, bounced on its slab at up to 170 times its weight and fell over. The game hands each frame's
  time to `advance`, so every frame ended on such a step. Now an advance is ceil(t / stable step) equal steps, split
  again if the stable step shrinks. Carrying the rest over to the next frame instead would keep every step the
  same, but leave the frame behind the game's clock by up to a step, and every caller's time with it.
- **A wrecking ball's break-out is placed within its step.** The ball takes each step's force from where it is at
  the step's start: over a blow that is half the last step's force too little, and a member broken within a step
  gave it the last step's force whole. Its speed after breaking a column out turned on where in a step the break
  fell: 1.55-1.66 m/s by the length of the pieces it was advanced in, against 1.60 by momentum (1.61 at 1/60 s
  before the steps were equal, 1.66 after). Now the break is at the share of the step where the force passed the
  member's strength, and the ball gets the force it had till then: 1.59-1.60 from 1/30 to 1/144 s.
- **An end let go at ground level gets its size back.** It is given its height then, so as not to be pushed out of
  the ground, and kept that for good: a ground column's base thrown onto a fallen slab lay on it at its centre, half
  its section in the slab. Now it grows back to the size of what it holds once in the air and clear of everything,
  5 mm a step, inside what a slab takes as come from above (grown at once just over one, it would be found through it).
- **To a sleeping node the ground is rigid.** A sleeping node is held where it lies, and its balance counted the
  ground's spring at that depth: a change in its load by the wake threshold (half a percent) woke it. A beam end
  lying on the ground under 17 t woke 118 times in two minutes as the frame round it settled by micrometres, and the
  frame never rested. Now the ground, and rubble frozen on it, push back with whatever presses the node into them,
  and their friction holds with that. A slab keeps its spring: what it pushes with goes to its corners, and a
  sleeping node doesn't pass a change on.
- **A contact holds a piece up only where the two touch.** Jolt reports contacts up to its speculative distance,
  2 cm, apart, and each counted as holding the piece up, at its full share. A 2.6 t slab piece lying on other
  things 15-17 mm above the free end of a buckled beam gave that end 1.5 t it never carried; the share came and went
  as the pile shifted, and the end swayed 7 mm either way, still moving 2.5 minutes after the notch. Now only the
  points within 2 mm, or closing fast enough to meet within the step, hold a piece up, and its load sits at those
  points. A core test lays a slab piece across two floors over a beam 12 mm lower: the floors carry it half each and
  the beam nothing (a third each before). Gated alone, a piece's small bounces after landing left it in the air
  unsupported, and its landings, under the 0.5 m/s a blow needs, gave nothing back: 2 % of a dropped piece's
  momentum went missing. So a piece that rested on something less than 0.25 s ago, and is still within contact
  range of it, still rests on it, as its weight does on average over the bounce.
- **A beam end a piece bears on in turn holds it in balance.** With only touching contacts bearing, a piece lying
  across a long beam's free end and something else bore on the end as it came up into the piece and let go as it
  sagged away. The end got the piece's whole share or none, took it up over 2 s, was heavier on its way down than
  up, and swung for good: the last thing moving in three notch runs of four and one side cut of three, a 9 m beam's
  free end going 2 cm either way under a share that flipped between 0 and 977 kg. Touching, an end holds up what it
  balances, not the share the piece's contacts would give it. So a slow node (under 0.2 m/s) whose share turns from
  more than it carries to less and back within 5 s keeps between what it carried at the last two turns; each turn
  narrows that, and it settles. Asleep, it keeps that share while the debris world's share on it stays as it was. A
  core test hangs a 9 m steel cantilever's end under such a piece: it comes to rest 2.5 mm from where it hangs under
  330 kg, carrying 347 kg, after 18 turns; without the rule it turned 224 times in two minutes and never rested.
- **What changed.** Both piles come to rest in every run. In the game, the side cut's frame rests 27-43 s after
  the cut (three runs) and the notch's 31-95 s after (four); in 0.7.0 every notch run and two side cuts of three
  were still moving after 3 minutes, and with only touching contacts bearing but no balance, three notch runs of four
  and one side cut. In the core, the concrete tower's (1, 1) cut rests by 14 s (two nodes crept for 90 s). What
  lands on a floor below now stays there instead of sliding off: two lines cut, 96 of the 160 slabs are whole at
  the end (69) and the pile is 7.9 m high (7.6). The front line cut alone no longer hangs from the floors behind: it
  comes all the way down, its roof 39.8 m down, and the rest stands. The notches fell the tower as before (its roof
  19 m out for `wedge=4`); in the game its mass ends 2.3-2.7 m toward the cut (2.2-2.3).

## 2026-12-23: floors are diaphragms; a steel tower carries the loss of any one column

DESIGN.md section 12 asks that a code-designed frame survive the loss of one column (the GSA alternate-path rule)
where an under-designed one doesn't. Neither tower did: the bays round a lost interior column fell.

- **Why they fell.** The beams over a lost column can only carry it by hanging from the columns round it (catenary
  action), and they only hang if those columns are held in place. A floor slab holds them: it is far stiffer in its
  own plane than the columns are sideways. The model's slabs had weight and punching strength, nothing in their
  plane, so the beams dragged the columns in instead of stretching (probed: under 170 kN in them and no stretch,
  with their hinges at 0.2 rad).
- **Each bay's slab is an X of two pinned concrete struts** (`TowerSpec::diaphragm`, on by default), members of
  its panel: as stiff in shear as the slab cracked (a quarter of it uncracked, an estimate), strong in compression
  (ACI 318-14 Table 23.4.3), in tension only as strong as the bars across their cracks. They go when their slab
  falls or is broken, a C4 hole takes its share of them, and nothing else reaches them. It isn't a grillage of the
  slab: nothing out of its plane, so a slab still can't span over a lost beam or hang as a membrane, which leaves a
  lost column on the safe side.
- **Steel beams' connections turn 0.13 rad before they break** (the beams' material; all steel had the solver's
  0.05). From NIST TN 1669's column-removal tests of full-scale beam-column assemblies: welded unreinforced flanges
  with bolted webs (WUF-B, intermediate moment frames) reached 0.081 rad at their peak load, reduced beam sections
  (RBS, special moment frames) 0.140, about twice the seismic values. RBS, less the beam's own 0.01 rad elastic turn:
  a modern code-designed frame. At 0.08 the beams let go before they hang, and the bays fall anyway. Columns keep
  0.05.
- **What it changes in the game.** The steel towers stand after losing any one ground column, their floors sagging
  0.8 m over it. The concrete tower stands after losing an interior one, and loses the bays round an edge or corner
  column. Cutting the steel tower's ground columns along one side now takes the rest with them: one line cut, its
  frame drops and hangs from the floors behind it (as floors hang from the standing part of real partial
  collapses); two lines, the next line of columns can't carry the part hanging on it, and the whole tower comes down
  in its own footprint; a felling notch, deepest at the outer line, brings the whole tower down toward the cut, the
  back's roof landing 9-18 m out. Before, the part over the cut dropped and the rest stood untouched, even with a
  notch: the slice the 0.5.1 playtest complained of (the next entry). A frame tower can't tip over whole off one
  storey's cut, as the block of flats does: it would have to turn on the next line of columns, which would then carry
  the whole tower's weight.
- **The test** (`a_steel_tower_carries_its_floors_round_any_one_lost_column_and_an_under_designed_one_does_not`):
  loaded with 1.2 D + 0.5 L, an interior, an edge and a corner ground column each taken out at once, the steel
  tower's roof over it is 0.91-0.95 m down after 8 s and nothing else has given way; designed for 0.6 of its loads,
  the loss of the edge column brings the bays round it down. The concrete tower fails the check (the beam ends over
  the column, in shear, at the GSA load) and isn't claimed to pass it.
- **Cost**: half as many members again (970 instead of 650 in the 10-storey tower), a step of 2.74 ms instead of
  3.12. In the stable step, a member pinned at both ends no longer counts bending stiffness it doesn't have.

The game's scripts that cut one interior column to show a collapse now cut four (`bench.txt`'s tb_collapse,
`test_block.txt`, `collapse_video.txt`) or a whole face (`collapse_video_face.txt`). `concrete.txt` cuts the steel
tower's interior column (its floors hang on) and the concrete tower's edge column (the bays round it fall).

## 2026-12-22: a concrete block of flats, which falls over the way it is cut

From the 0.5.1 playtest: blowing every support on one side of a tower dropped a slice and left the rest standing;
the player expected the building to fall over that way. Frame towers do drop a slice, as real ones do (the entry
below). Real buildings that fall over as one piece have concrete walls across them on every line, so the test block
gets one: a 12-storey block of flats of the 1960s-80s (`designBlock`, `BlockDesigner.h`; docs/structure-solver.md).

- **Seven concrete cross walls 6 m apart, 12 m deep, flat 180 mm slabs spanning between them**, front and back walls
  with two windows a bay; 2.8 m storeys, 36 x 12 x 33.6 m, 5 404 t with its floor loads. Walls 180 mm (gravity at
  36 % of ACI 318's design strength), 0.4 % steel both ways, f'c 30 MPa. Modelled as the walk-up's walls are: upright
  strips 3 m wide tied by a band at every floor (a grillage of the wall), the front and back walls as piers and
  spandrels.
- **What the probes and the game show.** Cut the ground storey's front wall and the cross walls' front 1.5 m, or one
  piece of one cross wall: it stands. Cut 37.5-62.5 % of its depth: the whole block leans toward the cut and comes
  down that way, its back with its front, the roof 10-14 m out. A notch three storeys high leans it further, the
  roof 13-23 m out (`dc_collapse ... block cuty=7 storeys=3`). With a notch one storey high the front lands after
  2.8 m, about 20 degrees of turn, and the block crumbles onto it, which is what the geometry says; a felling notch
  is several storeys tall for that reason. In the game its mass ends 3.9-4.3 m toward the cut (`spread 4 80`).
- **A concrete wall racked past its shear strength slides on at that strength** (the bars across the crack clamp
  it: shear friction), until its hinges' rotation limit, instead of letting go at once. Letting go tore the part
  over the cut off the rest in a few tenths of a second, as no real wall does: across the tear a cross wall holds
  about 10-16 MN (ACI 318-19 22.9 shear friction, 11.5.4.3 wall shear) against 4-7 MN of the part's weight.
- **A sliding wall doesn't stretch.** The line between a racked piece's ends is longer, by L (sqrt(1 + t^2) - 1),
  but nothing in the wall is: counted as stretch, it pulled the bands into tension at their bars' full strength
  within 3 cm of slide, which took away their bending and so their shear, and the front hung on the bars alone.
- **A band can't hinge along an upright line of the wall it stands for**: the wall gives way there by shearing, so
  a cross wall's bands bend up to what brings them to their shear strength (3.4 times a 2.8 m band's own bending
  strength). Without it each floor passed 0.39 MN instead of 1.3 MN across the wall, a Vierendeel frame's
  mechanism that a solid wall doesn't have.
- **Walls get the wall's own shear strength and shear deformation** (`makeConcreteWall`: ACI 318-19 11.5.4.3, the
  bars spread through it carry shear across every crack; shear areas 5/6 of the section). The deformation
  doubled the stable step of deep, short pieces; with the strip lines on the front and back walls (no 1.5 m band
  ends) the block steps at 0.58 ms (0.31 ms before both), and its 10 s fall takes 2.5 s on one thread.
- **The frame towers are unchanged**: they still drop the part over a cut, as steel and concrete frames do.

## 2026-12-22: a buckled steel column crushes gradually; C4 holes floors; why frame towers sit down

- **A buckled steel member loses its load as it crushes, not at once.** It is a mechanism of three plastic hinges
  (ends and middle), whose load by virtual work is k Mp / sqrt(2 s L) at a shortening s (k = 4 with fixed ends),
  between its buckling load and the 30 % it keeps in the end (docs/structure-solver.md). Dropping straight to
  30 % threw the load it shed onto the columns beside it as a jolt, faster than the building could lean, and a
  cut on one side crushed the whole ground storey in a few tenths of a second (`DC_EVENTS=1 dc_collapse`: the
  front rows, then the back row, all within 1 s). With the curve, a braced 30-storey tower 3 bays wide with its
  front row cut stands where it came down before.
- **C4 goes on floor slabs.** A charge against a slab whose breach is at least the slab's thickness blows a square
  hole as large as the round breach (the panel is then drawn, and stood on, as the four strips round it), its
  concrete thrown out as fragments; a panel with more than 40 % of it gone no longer spans and falls. 1.71 kg on
  the 10-storey tower's first floor: a 0.9 m hole, 9 fragments, the tower stands (`tools/test_game.sh`;
  `tools/scripts/c4_floor.txt` takes screenshots).
- **Why a tower cut on one side sits down instead of falling over, and what would make it fall.** Probed with
  `dc_collapse` and the designer's trial lateral systems (`TowerSpec::bracing`, `braceForce`, `beamFactor`,
  `expectedYield`; not used by the game):
  - The bare frame drops the cut side as a slice: a beam and slab can't carry a bay's weight across in bending.
    Beams 3x stronger don't change it.
  - With a braced core and a hat truss sized to hang the front columns (6-10 MN braces), the 10-storey tower
    stands with its front face cut (it sags 0.3-0.7 m). On the 30-storey tower the hat truss either fails (the
    front bays fall, folding inward) or, stronger (30 MN), loads the core columns past their capacity and the
    whole tower comes down.
  - Braced in every bay, a tower moves as one block, but with two rows cut it sits down with 2-10 m of lean: to
    turn, the block must rest on its hinge, the first row of columns behind the cut, and that row would carry
    nearly the whole weight, about 3-6 times what it holds standing. Even with ground columns 1 m square, a felling
    wedge closed by the front bays shearing down rather than the block turning, and it stopped at 9.7 m of lean.
  - A one-storey cut can't fell a tower anyway: the front lands after a 4 m drop, a few degrees of turn, and then
    rests on it. Felling needs a notch several storeys tall and a hinge as strong as the building is heavy.
  - Real towers that fall over as one piece (felled residential blocks, buildings tipped by soft-storey failures)
    have concrete walls or cores, which carry their load at low stress and can be the hinge.
- **A concrete core doesn't make these towers fall over either, and costs 5-7 times the solver's steps**, so the
  game doesn't use it (`TowerSpec::core`, probed with `dc_collapse ... core cuty=F`). A core round the middle bays,
  its walls as strips and floor bands like the walk-up's party walls (250-400 mm thick, sized so gravity takes at
  most half their strength), stands at rest with every slab on it. With 350 mm walls, its front wall hangs from its
  side walls when its foot is cut (at 250 mm, 0.5 % steel, the corners shear at about 2.2 MN a floor, ACI 318's
  wall shear). But cutting everything in front of the core, or on into its side walls, still tears the front off
  and drops it straight: across the tear the two side walls pass about 6 MN of shear a storey, and the half in front
  weighs about 3.8 MN a storey, twice that as its supports go at once. Braced in every bay as well, the tower stays
  in one piece but sits down nearly level: what it would pivot on takes the whole weight at once and crushes. And
  the walls' axial stiffness over a 4 m storey cuts the stable step from 3.1 ms to 0.47 ms (2.2 ms to 0.46 ms on
  the 30-storey tower). What does fall over as one piece is a building with walls across it on every line
  (concrete cross-wall blocks), whose walls carry the part over the cut across, felled with a notch several
  storeys tall.

## 2026-12-22: C4 explodes; tools are held, worked and leave notches

From the 0.5.0 playtest: C4 only cut what it was on, as if by a thin wire, and nothing happened until the player
walked through the cut; the hammer and grinder showed nothing in the hands, no blows and no marks.

- **C4 breaches and blasts** (docs/blast.md). Brick and concrete within the charge's breach radius (US Army
  P = R³KC) break out as fragments thrown by their share of the charge (Gurney), and an air blast after Kinney &
  Graham, reflected on faces, pushes every frame node, slab, debris piece and the player in reach. The cut and the
  breach do the damage; the blast's push is spread over the frame's nodes (in `tools.txt`, 2.85 kg of C4 cutting a
  steel column gave 133 000 N s over the whole 10-storey tower, and it stood). So a block on a steel column of the
  big tower cuts a share of its section and leaves it standing, and two on a brick pier blow the pier out.
- **Members cut through drop as debris in the same tick**, not the next one. The cut used to wait for the next
  frame step, which a frame at rest doesn't take until something wakes it: the player walking into it.
- **Effects are physical in brightness, not tuned by eye.** The exposure follows a 75 000 lux sun, so a fireball
  drawn at a few hundred cd/m² was invisible against a sunlit wall. They are instanced spheres with soft edges, not
  particle systems: one draw for each kind, nothing to compile, and no plugin.
- **The tools in the hands are built from the engine's basic shapes at run time**, in the first-person view
  (Unreal 5.9's first-person rendering: its own field of view and scale, so they don't sink into walls). No
  meshes to license; the project's art rules (own or CC0) hold.
- **The near clip plane is 2 cm, not the engine's 10 cm.** The first-person scale (0.3) pulls the tools toward the
  eye, and at 10 cm the plane cut away everything held within 33 cm: the first screenshots showed the crane's
  remote missing, the torch as a bare nozzle, the lance without its holder and the grinder sliced. At 2 cm parts
  stay whole beyond 6.7 cm. Depth is reversed-Z float, whose precision relative to distance doesn't depend on the
  near plane, so the city's far distances lose nothing. The hammers' strokes turn in a plane aimed in at the
  crosshair and no longer swing back past the eye. `held` reports how many parts are in view and how many are cut,
  from the parts' real transforms; the test asks for half of every tool's parts in view through its whole motion
  and none cut.
- **A member being worked is drawn with a notch** cut in from the face the tool works on, as deep as the share of
  its section gone: the solver has no geometry for the cut (a member is a beam element with a section), so the
  notch shows the section the solver uses, not a shape it knows. Its collision box near the player stays whole.
- **A bare tower frame doesn't tip as one block, and that is kept** (more on this under 2026-12-22, a buckled
  column crushes gradually). Removing the front rows of the big tower's
  columns dropped the front bays straight down. Felling cuts (`dc_collapse ... wedge=N`, columns cut in a wedge
  from one corner) on the 10- and 30-storey towers, steel and concrete, give the same: the bays over the cut tear
  off their beams and fall straight; only a lone slender row of columns tips (30 storeys, wedge 6: 37 m of lean).
  A beam-and-slab frame's connections can't carry a block's weight in bending across a whole bay, which is how
  bare frames come down (the standing part of Champlain Towers stood after the rest fell). Real towers tip because
  of their cores and bracing; those come with them, later.

## 2026-12-22: a fallen frame rests on its rubble; debris stays on a node lying on the ground

The walk-up never came to rest after its long party-wall cut: for 211 s some node was always awake. Each cause
below was found in the game's own diagnostics (`build/diag`, `DC_TRACE_AFTER`/`DC_TRACE_FOR`), fixed, and the
run repeated.

- **A frame at rest averages its debris before waking for it** (`DynamicFrame::idle`, called every tick). It
  woke on the pile's raw share, which swung 2-5 % about 50 times a second on 90 nodes: 34 874 wakes in 211 s.
  Now 0.
- **A node falling asleep keeps what is still to come of its debris**: it used to drop it, so a light node lost
  up to 1 kg of a steady load each time.
- **Debris damps what it lies on** (`debrisDamping`, 2.5 /s per kg of debris). A beam end 1.5 cm off the ground
  under 1.4 t of rubble rang at 4.3 Hz with 1 % damping for minutes; rubble on a member damps it to about 5 %.
- **A frame's nodes rest on frozen debris** (`DynamicFrame::updateRubble`, fed by `DebrisWorld::takeFrozenChanges`
  after every debris step, only to frames that have broken). They fell through it to the ground before, and the
  frame moving a few millimetres there moved the debris solids, which thawed the pile, whose new share moved the
  frame. A box holds a node up as the ground does, along its face's normal, if that is at least 60° up.
- **Rubble that froze against a node holds it there; it doesn't push it out.** In the walk-up every one of 58
  contacts began with the box already in the node's contact sphere, up to 83 cm deep (debris settles against the
  members' boxes, not the nodes' spheres). Pushed out with the ground's stiffness, the nodes were levered up, and
  in that run the rest of the walk-up's walls fell 55 s after the cut.
- **Debris on a node that isn't stepped (fixed, or gone from the frame) is taken up at once.** Debris that had
  lain on two beam ends that then left the frame (1.75 t on one) was only averaged away while the frame rested,
  and each 2 % of it woke the frame for a second: a wake every 2 s for minutes.
- **Debris that falls 50 m below the lowest ground is removed** (`fallOut`): pieces that slipped off the map's
  edge fell for ever, awake.
- **A piece let through structure goes on passing until no deeper in it than a resting contact (1.5 cm)**: it
  was let go at the 3 cm it was caught at, and a plank wedged among fallen beams was caught and let go 2 175
  times, each time waking the pieces round it. After: 5 more pinches in the 100 s after the first 15.
- **Debris doesn't leave a node lying on the ground or rubble while anything is left on it** (more than 1 kg and
  2 % of the node's own mass); elsewhere it still goes over 2 s, and joins over 2 s. A joist end pushed up by its
  beam (about 740 kg's weight, the far side of a seesaw) under a pile whose share on it was 64 kg on the ground and
  2.7 t 45 cm up rose and fell 45 cm every 4.5 s for minutes, thawing the heap: the weight came after the end had
  risen through the pile and went after it was back on the ground. Kept on the ground, the weight it doesn't need
  goes into the ground, not its members, and the end stays down. The walk-up's long cut came to rest in 3 of 3
  runs, 37-91 s into the test's 150 s (1 of 3 before); without the rule, 0 of 3, and once its walls fell.
- **More debris on a node lying on the ground or rubble doesn't wake it either**: it only presses the node harder
  on what holds it. The packaged game's walk-up came to rest in only 2 of 4 runs: the rubble creeps for minutes
  after the collapse, shifting 2-5 % of the weight on the beam ends under it on and off thousands of times a
  minute, and each shift on woke an end and its neighbours. After: 6 of 6 headless runs at rest 27-85 s after the
  long cut.
  What it costs: a node on the ground whose pile has partly gone keeps the whole of it (its friction and how a
  blow moves it are those of the heavier node) until it is lifted or nothing at all is left on it.
- **Tried for the same and taken out again:**
  - Joining slower (8 s) was worse: the frame never rested in 211 s.
  - Debris joining a node at once (averaged over 0.1 s) as if it lay still braked the 30-storey tower's falling
    floors every time a pile's share moved on to a node: the collapse stopped 56 m up, not at 24.
  - Joining at once with the debris' own momentum (from the debris world): a beam end that a 5 t share passed over
    for 75 ms every few seconds took up 2.7 t each time and bobbed 16 cm, so the settled heap cost twice as much.
    Taken up only by a node moving up into debris slower than it, debris landing on falling floors still joined
    them at once, and parts of the tower stayed up (25-46 m). Taken up only by a node itself rising, the drop was
    as before, but without the ground rule the walk-up still didn't rest: the join at once wasn't needed.
- **Settled 30-storey heap, after all this** (`bench_drop30_settled.txt`, headless, uncapped): frame 0.65 ms p50,
  1.82 ms p99; structure 0.31 / 0.72 ms; 1757 of 1768 nodes asleep, 25 of 2844 pieces moving, the heap 23.0 m
  high.

## 2026-12-22: instance changes go to the renderer as changes; Jolt gets all but four of the CPU's threads

- **Instanced meshes never have their render state made again for a move or a colour change**
  (`MarkRenderStateDirty`). `UpdateInstanceTransform` and `SetCustomData` already send each change at the end of
  the frame. Remaking the render state took the whole mesh out of the scene and put it back: Lumen then dropped
  and re-added every card of every instance and spent its whole capture budget recapturing them (300 card pages a
  frame, one render pass each, about 65 µs apiece on the RTX 5080). In the 30-storey drop that was 20 ms of GPU
  time every frame for as long as anything in the tower moved (60 s), and 15 ms of render thread
  (`FetchVisibilityForPrimitives`). After: Lumen's update 0.4-2.6 ms, the GPU 4-6 ms. Found with
  `r.GPUCsvStatsEnabled 1` (per-pass GPU times in the CSV) and `profilegpu`.
- **Jolt's workers: the CPU's threads less four, at most 16** (was 8): 17-25 % less time per moving piece in the
  drop.
- **The debris world steps on a worker, alongside the buildings** (`dc.Debris.Async`, on by default). The
  debris actor ticks last in the frame and hands the step to a background task; it runs on while the frame goes
  out and the next frame's buildings step, and the first building to move a solid or add a piece waits for it
  (`ADestructDebris::Join`), as does anything else that reads the world. The physics is the same as stepping in
  turn: each step still moves the structure's solids from where they were to where this frame's buildings put
  them. What changes is drawing and timing. The debris drawn in a frame is where the last frame's step left it,
  so members and slabs are drawn a frame late too, with it (their solids move at once), and a new piece starts
  where its material was a frame earlier (wound back by its speed), which that step brings to where it broke
  off. Debris loads reach a building a frame later (8-16 ms: nothing a frame's motion shows). The player's tick
  moved after the buildings' (what the player aims at is traced in the debris world). While the crane is out
  the world steps on the game thread (the crane steps its ball in it from its own tick). In the 30-storey drop
  the game thread waits 0.2-1.6 ms for a step that takes Jolt 5-15 ms: frames 11.3 ms p50 and 33.9 ms p99,
  from 34.7 and 75.0. The frame is now limited by the tower's own solver at the peak of the collapse (15-20 ms)
  and by the render thread while 10 000 instances move (10-14 ms).

## 2026-12-21: buildings have no collision in Unreal; boxes stand in near the player, aiming traces Jolt

- **The buildings' instanced meshes have no collision.** Unreal moves an instance's collision body with it, one
  body at a time, and there is no way to turn that off for some instances: in the 30-storey drop it was 13-21 ms
  of every tick while 10 000 instances moved. Without it the rendered drop30 bench (editor build) went from
  61 to 33 ms per frame at the median, and 103 to 77 ms at p99.
- **The player walks on boxes that stand in for the members and slabs within 6 m** (at most 512). Each follows
  its instance only when that instance moves.
- **Aiming traces the debris world**, which already holds every member and slab as a Jolt solid. It wins over
  Unreal's own trace when it is nearer.

## 2026-12-21: mass scaling for a few light nodes only; small frames on one thread

- **A node left light and stiff by a break gets extra mass, weight and all, so the frame keeps the step it was
  built with**: at most 4 times its own mass, and only when all of it is within 0.03 % of the frame's mass as
  built, else none. In the walk-up a bare 6-7 kg joist end halved the step and doubled the cost; 78-155 kg holds
  it. When the whole frame has changed (the tower once its floors fell) it isn't used: scaling 1 % of the tower,
  with the extra mass weighing or not, broke it into half as many pieces again. The extra weight is there so a
  scaled piece falls and swings right; at most 0.03 % of the frame, it changes no load that matters.
- **A frame of under 1024 nodes steps on one thread**: the task graph's cost per loop was more than the work.

## 2026-12-21: settled debris freezes; weight goes down through the pile; friction on the ground is a stop

- **A debris piece still for 1 s, resting on something and not passing through structure, freezes**: it becomes
  kinematic in Jolt, out of the solver, and keeps what it rested on for the loads. Jolt sleeps a touching group
  only all together, and in a heap of 2600 something always moves, so the 30-storey heap never slept (Jolt about
  16 ms an advance). A frozen piece thaws when hit hard, when structure it rests on or is in the way of moves
  5 mm, when something it rests on moves 5 mm (pieces above, or level and lighter), or when what is around it is
  removed. Kinematic pairs don't collide in Jolt, so those rules are the whole of how a frozen piece learns of the
  world; the tests in `DebrisTests.cpp` hold each one.
- **Each piece passes its weight to what holds it up**, by how much each contact points up, not shared over the
  whole pile by contact count: a beam in a heap carried as much of it as the floor under it. Jolt doesn't give
  its contact impulses out, so this is the static path, not the solved forces.
- **Contacts share a node's stability budget, and friction on the ground is a stop.** The budget keeps one
  contact stable; five on a slab corner made it buzz for minutes. Friction as a share of the sliding speed (a
  damper, inside the explicit step's damping budget) let a pushed node creep at dt a / share; a stop of the
  step's slide, up to mu N, can't overshoot and holds it still. Against slabs it is still a damper for now (a
  stop there pushes the slab's light corners with all of it: not tried yet).

## 2026-12-20: nodes sleep on their own; debris joins a frame over 2 s

- **Nodes of a frame sleep one by one** once slow and in balance (static friction counted), instead of the frame
  stepping every node until its last one is still. A pile never comes to rest as a whole, and a 30-storey frame
  in a pile cost 8 ms of every 1/60 s of play. Exact islands (pieces of the frame that sleep together, as Jolt
  does) would never sleep in a pile: everything touches. The price is a node held a little out of balance (under
  0.05 m/s^2, or what friction holds) and loads held until they change by 2 % of its weight, as the whole frame
  already was at rest.
- **Contact pushes back no faster than 0.4 of the approach speed plus 0.1 m/s.** Penalty contact that overlaps
  within a step hands back more than it took (a beam end left a slab at 3x its landing speed). Restitution 0.4 is
  about what steel on concrete rubble gives; the 0.1 m/s lets a node out of an overlap it began in.
- **Debris joins a node over about 2 s.** The debris world's share of a pile's weight follows contacts, not
  stiffness, so it rose and fell with a member's motion and pumped light beam ends for minutes. The exact answer
  is the contact forces of a joint solve of frame and debris (see "debris passes through structure" below for why
  not). The cost: a floor feels new debris over a couple of seconds (a landing's blow still at once).
- **No rubble damping on the frame.** Damping a member by its speed through the rubble on it calmed the
  30-storey pile, but held a failing node to a crawl, and in every capped or filtered form it went with debris
  thrown out of the walk-up at 110-150 m/s (3 of 5 runs, none in 4 without; the mechanism wasn't found). Calm piles
  aren't worth a thrown piece or a frame that never rests. Revisit with the debris-to-frame coupling itself (a
  pile settled into rigid compounds, or a joint solve).

## 2026-12-20: a drivable truck crane; steel folds; the ball strikes slabs

- **The crane is a truck crane the player drives, simulated in Jolt** (asked for by the user: "a portable
  driveable crane with its own physics"). This replaces "the crane is brought in, not driven" below. It is rigid
  bodies in the debris world: a carrier on Jolt's wheeled-vehicle controller with its outriggers in its own shape,
  and the upper works and boom on motor-driven hinges. Not the node-beam vehicle solver planned for M4: a crane's
  carrier, upper works and boom are stiff enough to be rigid bodies for what matters here (driving, setting up,
  slewing, tipping); its boom bending and its crash deformation come with M4.
- **The ball stays a DestructCore Striker, not a Jolt body**, for the reason below (its contact is too stiff for
  120 Hz). The crane takes the cable's impulse back at the boom's tip, the boom carrying the ball's mass so the late
  feedback doesn't pump the swing (docs/crane.md). The swing damping estimate (30 s) is gone: only air slows it,
  measured to halve a swing in about 880 s, which is what a rigid boom and cable give. A real one loses a little
  more to the boom and rigging flexing; that comes with a flexible boom.
- **A steel member past its mechanism load folds and stays**, rather than coming out whole. The fold's end hinges
  form in the member beside its connections (capacity design), so they don't count against the connections'
  rotation capacity; the member tears at the kink past 0.4 rad, an estimate for a compact steel section bent
  double. Concrete, masonry and timber still break out whole: they don't fold.
- **A floor slab is struck as one plate-bending mass-spring with a punching-shear and yield-line limit**, not as
  a grid of members: the slabs are single panels (no grillage yet, M1), and one degree of freedom under the ball
  gives the right first-order answer (it holds a ball set down, breaks under one dropped from 3 m).

## 2026-12-20: the wrecking ball is stepped with the frame, its blows judged locally

- **The ball steps inside the frame's own steps while it may touch a building**, rather than as a Jolt body or a
  kinematic box. Its contact with a member is as stiff as a crushing steel ball on concrete (a few 1e8 N/m),
  far too stiff to feed back once a frame (the problem that made debris loads go through added mass); inside the
  frame's step it is as stable as the frame itself. Away from buildings, the crane steps it on its own.
- **A blow is judged on the member it strikes, as a beam under a point load**, not by the frame's end checks.
  Members have nodes only at their ends, so a hit at mid-height reaches the frame as nodal loads and the member
  never feels its own local shear and bending; the quasi-static check (shear at the ends, the three-hinge
  mechanism) stands in for that, and it is valid because the contact lasts several of the member's periods.
  A finer mesh of members would show it directly and cost every building more nodes.
- **The crane is brought in, not driven.** Gameplay over simulation for now: driving the crane into place and
  slewing the ball can come with vehicles (M4).

## 2026-12-20: brick walk-up, and debris against moving structure

- **Masonry walls as an equivalent frame of the same beam elements.** Piers and spandrels in the walls with
  windows, upright strips tied by bands in the party walls, each member its share of the wall. Masonry differs
  in its section (rocking under compression, Mohr-Coulomb bed-joint sliding, shear deformation) and timber in
  its material; pinned ends cover joists in wall pockets. One solver and one set of tests again, at the cost of
  walls that crack only where members meet (a finer mesh of strips is the way to more cracks if play wants it).
- **Debris passes through structure that drives into it or pinches it, instead of being pushed by it.** The
  structure solver moves its parts and feels debris only as loads, a step behind; Jolt sees those parts as
  immovable, and a piece caught between one and the ground came out at up to 150 m/s. Two-way coupling inside
  one solve would be the exact answer and costs a joint solve of frame and debris every step. Instead: structure
  driving into a piece faster than 3 m/s (and faster than the piece moves away) passes through it, and so does
  structure that holds a piece over 3 cm deep for three steps. Debris falling onto structure, or riding on it,
  still rests on it. Revisit if play shows floors visibly passing through rubble.

## 2026-12-19: reinforced concrete in the frame solver

- **Concrete is a material of the same beam elements, not a separate model.** Its differences are in the
  section's capacities (a P-M curve through the balance point, shear with an axial-force term) and the
  material's failure limits (hinges that soften to 20 % past 0.04 rad and break at 0.1 rad, 2 % stretch,
  crushed columns keeping 20 % of their load). One solver keeps steel and concrete buildings, and mixed ones
  later, in the same step and the same tests. The bars aren't modelled separately yet: that costs a hanging
  column on its bars and tools that tell bars from concrete, and is the next step if play shows it matters.
- **Buildings are designed by code rules, so how they fail comes from their design.** The concrete tower is
  sized by ACI 318 for gravity, as the steel one is by AISC, and loses the bays round a cut interior column,
  as a gravity-only frame would. We don't tune capacities to make collapses look right; when a collapse looked
  wrong (one column bringing the whole tower down), the cause was a missing piece of the code rules (the
  axial-force term in concrete shear), and that is what was added.
- **Single loose members leave the frame for Jolt.** They set the explicit solver's step and need proper
  rigid-body contact; the frame keeps loose pieces of several members, which can still bend and break.

## 2026-12-19: debris loads the structure as added mass and landing blows

- **Resting debris becomes mass on the frame's nodes; landing debris gives a blow once.** The two solvers
  step separately (Jolt for debris, our frame for the structure), so their coupling is partitioned. Feeding
  every contact reaction back (momentum each step) blew the frame apart: debris riding a light floor that
  decelerates pushes back, the floor moves more, and so on, the added-mass instability that partitioned
  fluid-structure coupling is known for. Weight alone missed the pile's inertia, so a loaded floor swung like
  an empty one. As added mass, debris moves with the node it rests on and its inertia is part of that node's
  mass in every step; the blow is counted only on a piece's change from falling to supported. Piles share their
  mass among the members and slabs they touch, by contact count.

## 2026-12-19: debris rigid bodies in Jolt Physics, drawn as instances

- **Falling debris is simulated in Jolt Physics (MIT) inside our own module and drawn as instanced meshes,
  not as Chaos actors.** Measured in docs/spikes/debris.md: with one actor per piece, 120 fps holds to about
  500 pieces. Unreal's per-body overhead (copying transforms to components, updating render proxies) costs as
  much as Chaos itself, so pieces must be instances whatever the solver. Chaos solved a 4000-piece pile in
  14-21 ms per step; Jolt took 0.8 ms at 1/120 s, by spreading one large island over every thread (one thread
  against one, they are within 1.5x). A building collapse makes thousands of pieces. Jolt also brings soft
  bodies and vehicle constraints for M4. Chaos stays for the player's movement and world queries for now.
- **Debris is left out of Lumen's scene.** Lumen updated its surface cache for every moving piece: 9 ms of
  GPU time at 4000 pieces. Without it the frame holds 7.0 ms p99 at 4000; pieces are still lit and shadowed,
  and only lose their own bounce light (compared side by side).

## 2026-12-19: art is our own or CC0

- **Every asset is generated in code or CC0 (such as Poly Haven textures); no Fab or Megascans.** The user's
  choice: the public GPL repo must build the whole game, and Fab assets are free for Unreal projects but can't be
  redistributed. Map data keeps its own licences (OSM is ODbL, which asks for attribution and share-alike of the
  map database), credited in THIRD_PARTY_NOTICES.md and in game.

## 2026-12-19: Lumen with hardware ray tracing

- **Lumen traces with hardware ray tracing, not software (distance fields).** Software Lumen traces mesh
  distance fields, which are precomputed per mesh asset. Pieces broken off at runtime have none, so they would
  neither block nor bounce light. Hardware ray tracing rebuilds acceleration structures for changed geometry,
  and the target RTX 5080 has the hardware for it. Turning it off later recompiles every shader, so it is set
  from the start. Its cost against 120 fps gets measured in M1.

## 2026-12-19: explicit dynamics for structures

- **The dynamic structure solver steps explicitly (corotational beams), not implicitly as first planned.**
  Measured: floor masses keep the stable step at 2-3 ms, and a 30-storey 6x6-bay steel tower simulates 5x
  faster than real time on one thread, with no matrix factorisation per step. Explicit stepping handles
  plasticity, fracture and large rotations without Newton iterations, and threads (or a GPU) split it
  easily. The static LDLT solver stays for initial equilibrium and the inspect view.

## 2026-12-19: project start

- **Engine: Unreal Engine 5.9, C++.** Chosen by the user over Godot 4.7 + C++ (Claude's suggestion) and an
  own Vulkan engine, for the best graphics (Nanite, Lumen). The structural, fire, fuel and flooding
  simulation is our own code regardless (Chaos fracture has no load-bearing structural model). UE 5.9 (released
  2026-12-11) was picked over the installed 5.6.1 for its Unreal MCP and wider Python API, which let Claude build,
  screenshot, profile and test in the editor.
- **Language: C++, not Rust.** Unreal, Chaos and the reflection system are C++; Rust bindings for Unreal are
  experimental, and every call would cross a foreign-function boundary inside Unreal's build.
- **Simulation core outside Unreal.** `DestructCore` is plain C++ with its own CMake build, so the physics is
  unit-tested and benchmarked in seconds without the editor. Unreal includes the same sources as a module.
- **Platforms: Linux first, Windows later.** Unreal can't compile C++ Win64 targets on a Linux host: Epic's
  Wine-enabled containers (UE 5.9 docs) only package Blueprint-only projects, and the msvc-wine + Proton route is
  community-only and not shown to work for C++. Windows builds will use a Windows VM with Visual Studio Build
  Tools when they're needed.
- **Maps: real places from OpenStreetMap first, starting with Midtown Manhattan.** Footprints, heights and ages
  are real (OSM, NYC Open Data, MapPLUTO); the structure inside each building is generated by archetype and sized
  by load. The game says it's not the real building's structure.
- **Licence: GPL-3.0-or-later with an additional permission (GPLv3 section 7) to link with Unreal Engine.** Plain
  GPL conflicts with linking against the proprietary engine. Art in the repo is openly licensed only (no Fab /
  Megascans).
- **Repo: public on GitHub (ssjrocks/destructinator).** Updates come from GitHub releases; crash and problem
  reports go to the VPS through app-reports (both asked for by the user).
- **Tools work at real rates by default**, with a "tool power" setting up to 100x. Realism stays the default;
  impatience is a setting.

## 2026-12-24: a city's ground in the debris world is one-sided meshes with a guard

`DebrisWorld::addMeshSolid` makes streets and buildings nothing is simulated in from triangles: a static Jolt mesh,
solid from the side its winding faces. 73 tiles of 14 000 triangles (Midtown) build in 0.2 s.

- **A mesh has no thickness.** Of 600 pieces falling at up to 45 m/s, 25 went through it, in spite of Jolt's continuous
  collision; none went through a box. They were mostly plates a centimetre thick: spinning or landing on an edge, their
  centre gets behind the triangle, which from then on ignores them. So while there are meshes, each awake piece whose
  centre has moved a quarter of its thinnest half gets a ray from where it was, and one that crossed a triangle from its
  front goes back in front of it, without the speed that took it there. Now none of the 600 goes through.
- **Not both windings.** Putting each triangle in twice would make every edge shared by more than two, which Jolt then
  treats as an edge debris can catch on. The mesh's maker gives the winding instead.
- Sliding over the seams goes as far as on a box (4.63 m, both).
