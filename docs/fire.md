# Fire: compartments, spread, heated members, collapse

Fire in Destructinator is a zone model run per room of a building, from the Eurocode fire parts and the zone-model
literature they rest on. It does three things:

- it spreads the fire through the building's openings, its fallen floors and up its facade;
- it heats every member by EN 1993-1-2 (steel), EN 1992-1-2 (concrete) or EN 1995-1-2 (timber);
- it hands the weakened members to the structural solver, so floors sag and fail.

Everything is simulation-grade game physics. The numbers are the codes' and the tests' own.

| Part | Where | What |
|---|---|---|
| Curves | `Fire/FireCurves` | ISO 834 (EN 1991-1-2 3.2.1), the external and hydrocarbon curves, the Annex A parametric curve |
| Materials | `Fire/FireMaterials` | Each material's strength and stiffness factors and thermal properties at temperature:<br>steel (EN 1993-1-2 3.2, 3.4), concrete and rebar (EN 1992-1-2 3.2, 3.3), timber (EN 1995-1-2 Annex B) |
| Member heating | `Fire/MemberHeating` | Lumped steel, plain and protected (EN 1993-1-2 (4.25), (4.27)) and protection sizing;<br>1D conduction profiles through concrete, brick, timber and gypsum;<br>each section's strength, squash load, stiffness and thermal strain as `DynamicFrame::setMemberFire` takes them |
| Zone model | `Fire/ZoneFire` | Rooms with a smoke layer and the air under it, vents, holes between storeys, the fires in them |
| A building | `Fire/BuildingFire` | Rooms laid out from a structural model, its members heated from them, into the frame |
| Fire tools | `Fire/FireTools` | The flamethrower's stream and its heat, what a thermite charge melts |
| Game | `UDestructFire` (DestructFire.h) | The building's fire, stepped in fire time; script commands, a debug view, views for the effects stream |

## The zone model (ZoneFire)

Each room has two zones, a hot smoke layer under the ceiling and the air below it, as in CFAST and OZone. Each zone
tracks:

- its mass and temperature;
- its oxygen;
- its unburnt fuel (in J);
- its soot.

A substep of at most 0.5 s does these in order:

1. **Fires.** The burning rate is set by the phase:
   - **Growing:** the fire grows as t² (1 MW at the growth time, EN 1991-1-2 Table E.5).
   - **Fully involved:** it burns at the rate of heat release per unit area times the area (Table E.5, 250 kW/m² for
     most uses). After flashover it burns at the larger of that and Annex B's fuel-controlled rate,
     A_f q_f,d / 1200 s.
   - In both phases it is held below Law's ventilation limit (EN 1991-1-2 Annex B).
   - **Decaying:** from 70 % burnt it decays linearly (Annex E.4).
   - **Fuel:** EN Table E.4's average fire load for the occupancy, with combustion factor 0.8.
2. **Plume.** Heskestad's plume entrains air from the lower zone into the layer.
3. **Burning and oxygen.** The fuel burns where it finds oxygen, at Huggett's 13.1 MJ per kg of O₂.
   - Below a lower oxygen limit it doesn't burn. The limit is 12 % by volume at 20 °C and falls to nothing at
     1000 K, as hot gas burns down to the last of its oxygen.
   - Fuel that can't burn inside goes out with the smoke and burns outside the windows.
   - A vitiated fire grows more slowly.
4. **Vents.** Every room's pressure is solved together (Newton's method, sparse LDLᵀ) so that the vent flows balance
   each room's expansion. Each vent's flow is Bernoulli's (Cd 0.7), integrated exactly over the slices between the
   layers on both sides.
   - **Holes between storeys:** Cooper's exchange flow.
   - **Leaks:** each room has a full-height leak of 2×10⁻⁴ m² per m² of wall (NFPA 92's average construction).
5. **Heat to the surfaces.**
   - The layer's emissivity comes from its soot.
   - The flames' radiant 30 % is spread over the surfaces.
   - Convection is 10–35 W/m²K.
   - Ceiling, walls, floor and the fuel's surface each have a 1D conduction profile.
6. **One zone.** Annex D's switch: the room becomes one zone when the layer is over 500 °C or fills 80 % of the height.
7. **Openings.**
   - **Windows:** a pane cracks 70 K above its shaded edge (Pagni and Joshi; Skelly, Roby and Beyler). It then falls
     out once the gas on either side reaches 500 °C or the glass itself 450 °C (Hassani, Shields and Silcock
     1994/95).
   - **Doors:** a door burns through once its leaf has charred through.
   - **Flames out of windows:** EN 1991-1-2 Annex B, sized from the room's burning rate once it is fully involved.
8. **Phases.**
   - A room flashes over when it goes one zone above 500 °C, or when the whole floor is alight.
   - A room is lit by hot gas when its fuel's surface reaches 350 °C (piloted) or 500 °C (unpiloted).
   - A room is lit at an edge when flames through an opening heat its fuel there to those temperatures.

Fire spreads four ways:

- **Through a doorway or hole, by heat.** The room beyond is lit when its fuel reaches ignition, heated by the smoke
  and by the flames through the opening (their view factor).
- **Across open plan.** Where an opening has `continuousFuel` (the desks run on past the bay line), the room beyond
  is lit at the opening once the burning area reaches it. A t² fire's area grows at about 5 mm/s of radius, within
  the 1.4–19 mm/s that travelling fires spread at in tests (Stern-Gotfried and Rein 2012).
- **Up the facade.** A window's flames (Annex B) heat the window above. Once that window's glass falls, the room
  behind it gets the flames' radiation on its fuel near the window.
- **Through fallen floors.** The fallen panel becomes a hole between the storeys.

### Validation (core/tests/FireTests.cpp)

| Test | Model | Reference |
|---|---|---|
| ISO 834, the parametric curve at Γ = 1, its peak and its cooling | exact to the code's formulas | EN 1991-1-2 3.2.1, Annex A |
| Unprotected steel, 204 /m, 30 min ISO | 829 °C | 828 °C (the tabulated value) |
| Protected steel, R90 to 550 °C, 150 /m | 20.4 mm of spray, held below 550 °C | EN 1993-1-2 (4.27) |
| Slab temperatures at the axis distances of EN 1992-1-2 Table 5.8 | 450–520 °C | about 500 °C (the tables' basis) |
| Timber charring, ISO | 20.1 mm at 30 min, 37.6 at 60 | 0.65 mm/min (EN 1995-1-2 3.4.2) |
| An office, 6 × 4 × 3 m, one window | flashover 9.8 min, peak 742 °C at 26.7 min | Annex A: 713 °C at 22.4 min |
| Air in, fully involved | 0.46 Av√H kg/s | Kawagoe and Rockett: about 0.5 |
| Fuel given off | all burnt inside, outside or left, to 10⁻⁶ | (conservation) |
| A steady 1.6 m² fire | layer +179 K at 10 min | MQH +170 K |
| Heat release at flashover, 4 × 4 × 2.4 m, door | 2.35 MW | Thomas 1.39, Babrauskas 1.70, MQH 2.28 MW |
| Glass fallout | at 458 °C gas | Hassani: 450–600 °C |
| Doorway spread | A flashes over at 8.2 min, B lit at 14.1 min | (after flashover, not before) |
| Facade spread | the window above breaks at 8.7 min, the flat above is lit at 12.6 min | (window to window) |
| A floor of 64 open bays | 0.12 ms per fire second | (game budget) |
| A 2 × 2 bay, 3-storey steel frame, shop fire through a window | bare beams 715 °C, yielding from 15 min, floor down at 19.5 min; R90 keeps them at 308 °C; an office fire takes bare beams to 595 °C, they yield and hold | EN 1993-1-2 (4.22): 585 °C at load ratio 0.5 |
| Heat from outside the rooms on a column | equal to EN 1993-1-2 heating | (to 0.01 K) |

**Not compared:**

- **Cardington.** The BRE large-compartment and corner tests were planned as a comparison. Their papers could not
  be fetched (paywalled), so the floor test is checked against the code's critical temperature instead.
- **Tensile membrane action.** The frame has none: a floor here hangs only on its beams' bending. Cardington's floors
  held with unprotected beams far hotter than 700 °C because of it, so bare floors here fail sooner than such
  composite floors did.

## A building on fire (BuildingFire)

From any structural model (towers, concrete frames, walk-ups, blocks of flats):

- **Rooms.**
  - A storey runs from each floor level down to the next, at least 1.8 m.
  - There is one room per floor panel, its box the panel's footprint.
- **Openings.**
  - Rooms of a storey that share an edge are open plan. The opening is the edge's length less any walls the model
    has on that line, under a 0.5 m downstand, with continuous fuel.
  - Where walls stand on the whole line there is no opening (cross walls and party walls hold the fire).
  - Outside edges get a window over `glazing` of their length, 0.9 m up to 0.3 m under the ceiling.
- **Uses**, by what the model is built of (`fireSpecFor`):

  | Building | Use | Glazing | Steel protection |
  |---|---|---|---|
  | Steel and concrete frames | offices (420 MJ/m², medium growth) | 0.6, 0.5 | sprayed (steel frames) |
  | Brick walk-ups | dwellings (780 MJ/m²) | 0.35 | (no steel) |
  | Concrete cross-wall blocks | dwellings | 0.4 | (no steel) |

  Script and game can change the use (`fireuse`).
- **Steel protection.** Sprayed mineral fibre (0.12 W/m K, 300 kg/m³, 1200 J/kg K), sized by EN 1993-1-2 (4.27) for
  R120 on columns and R90 on beams at 550 °C. It can be stripped (`fireprotect`).
- **Member heating.** Each member's faces look into the room 0.3 m beyond them. A beam's top carries the slab, and a
  piece of wall's ends join the next piece. By material:

  | Members | Heated as |
  |---|---|
  | Steel | lumped (EN 1993-1-2 4.2.5), from the hottest room's exposure plus Annex C's local fire near a growing one |
  | Concrete columns, beams and walls | 1D profiles through each exposed face, combined at the corners, with the bars at 45 mm axis distance |
  | Slabs | their soffit's profile, with the bars at 25 mm |
  | Masonry | the 600 °C isotherm |
  | Timber | charred by EN 1995-1-2 (reduced cross-section) |

  Members are updated every 5 s of fire time.
- **Into the frame.**
  - `apply()` calls `DynamicFrame::setMemberFire(strength, compression, stiffness, thermal strain)`.
  - Timber charred through is broken out (`breakMember`).
  - A timber floor whose boards have charred through is broken (`breakPanel`).
  - Every panel that has gone, by fire or anything else, becomes a hole between the rooms under and over it.
  - The frame finds the rest itself: beams yield and sag, push their columns as they expand, slab struts crack, and
    members give way.
- **Heat from outside the rooms** (fuel's pool fires): `addExposure(member, exposure, seconds)`. Each member's
  heating takes the time-weighted mean of what it was given on top of its rooms' heat.

## In the game

`UDestructFire::For(Building)` makes the building's fire, a component on it, the first time it's needed.

- **Stepping.** It steps the core in 1 s pieces of fire time, `dc.Fire.Speed` fire seconds per game second, and
  takes no more than 4 ms of a tick.
- **Into the frame.** After each step it applies the fire to the frame.
- **Rest.** It stops stepping a minute after everything is out and cold.

Fires take tens of minutes, which is why the speed control exists.

| Command | What |
|---|---|
| `fire B STOREY FX FY [window]` | Light a fire in storey STOREY (0 the ground storey) of building B, at FX, FY (0 to 1) across the footprint in the model's axes. `window`: thrown in through the room's nearest window, which breaks. Behind intact glass a fire on a big open floor can run out of air before its smoke is hot enough to break a pane (a 324 m² floor did, at 4.8 MW), and dies down. |
| `firespeed X` | fire seconds per game second (dc.Fire.Speed) |
| `firestep B SECONDS` | the fire that much further at once (the frame weakened as it goes, but not moved) |
| `fireuse B USE` | dwelling, hospital, hotel, library, office, classroom, shopping, theatre, transport (before a fire) |
| `fireprotect B 0\|1` | the steel's fire protection stripped or put back |
| `fireinfo [B]` | a line per building: rooms burning, heat release, hottest smoke, windows broken, hottest steel and other members, members and floors given way |
| `firewindow B STOREY K DIST [PITCH]` | the player DIST m out from the middle of window K of the storey's outside windows (in from it, facing out, if negative), looking at it, pitched PITCH degrees up: for the tools' scripts |
| `firedebug 0\|1` | dc.Fire.Debug: rooms on fire (boxes), their smoke layers (shaded by temperature), broken windows, flames out of them, members over 100 °C coloured by temperature |

The log (`DcFire:`) records:

- rooms lighting, flashing over, dying down and burning out;
- windows breaking;
- members yielding and giving way, with temperature, time, failure mode, strength and stiffness left, and hinge
  rotation;
- floors falling;
- a progress line every fire minute.

`tools/scripts/fire.txt` and `tools/test_game.sh` run the scripted test:

- **Setup.** Building 0, the 10-storey steel tower, is fitted out as shops with its protection stripped, and a fire
  is thrown in through a corner window of storey 1, at 60× speed.
- **Run.** It flashes over at 11 min and travels across the floor. Beams over it yield from 549 °C (18.6 min). One
  gives way at 691 °C with its hinges at 122 mrad, and the floor falls at 20.0 min. The fire then climbs.

The core suite has the protected and office cases.

### Starting fires in the game

The player starts fires with the oxy-fuel torch, the thermal lance, the Molotov, the flamethrower and thermite. Fires outside a building spread
into it, and blasts break its windows. `UDestructFireWorld`, a world subsystem in DestructFire.cpp, does all of this.

**The torch and the lance** (`ToolFlame`, called from `ADestructCharacter::UseTool` while either is held on) light
what their flame is on. The flame's tip is on what the view meets within the tool's reach (1.2 m, 1.5 m), or at the
end of the reach if it meets nothing. An oxy-fuel cutting flame is about 3,100 °C and puts megawatts per square metre
on the spot it plays on; the lance's burning iron is hotter and its flame far bigger. What it does:

- **A window's glass.** Held on the glass, the flame cracks it and the glass falls out: 2 s for the torch, 1 s for the
  lance. Heating 6 mm of glass by 400 K takes about 5 MJ/m², a second or two at that flux.
- **A room's contents.** Held for 1 s on what a room holds, the flame lights it. Paper, fabric and foam under such a
  flame light in milliseconds (thermally thick piloted ignition, t = π/4 kρc (T_ig − T₀)²/q²). "What a room holds" is
  anywhere up to 1.5 m above the floor, or within 1 m inside an open window (blinds, curtains, desks by it).
- **Timber.** Held on a timber member or timber floorboards (the walk-up's joists and floors), the flame lights the
  room it is in: 6 s for the torch, 3 s for the lance, enough to start charring and leave a flame on the wood that
  stays.
- **A spill.** Held on a spill, the flame lights it through fuel's `Ignite`.

On steel, concrete and brick the tools only cut. Each light, and each window broken, is logged (`DcFire: ... the
torch lit room 2 (storey 0)`), and the tool's status line says what the flame is doing.

**The Molotov** (tool 9) is a bottle of gasoline, 0.33, 0.75 or 1 L, with a burning rag. Each click throws one
along the view at 18, 15 or 14 m/s. The bottle flies under gravity and drag (Cd 0.8 on its side's area, tumbling at
two turns a second).

- **Through a window.** The first window it meets on the way breaks (`ThroughWindow`), and it flies on into the room
  at 70 % of its speed.
- **Where it bursts.** It bursts on the first thing it hits (`Burst`). In a room, its burning gasoline lights the
  contents, and the room's fire grows from there. Outside, the gasoline runs down to the ground and burns there: it
  is poured into fuel's spill model and lit.

**The flamethrower** (tool 10, `Stream`) fires a stream of burning gasoline for as long as it is held: 2.5 L/s at
25 m/s from 18 L (the backpack), or 0.5 L/s at 15 m/s from 9 L (docs/tools.md). Empty, it takes 10 s to put fresh tanks
on. Each tick the stream's arc is stepped from the nozzle under gravity and drag (0.02 of its speed lost a metre) for up
to 3 s, and it does this to the first thing it meets:

- **A window.** Open, the stream goes on through it. Closed, 3 s of burning fuel on the glass breaks it.
- **A room.** Half a second of it landing in a room lights the room, or 1 s on timber.
- **A member.** It is engulfed: 104 kW/m² (a flame at 1,000 °C with an emissivity of 0.7) and gas at 1,000 °C with
  h_c 50 W/m²K, given with `AddExposure`. Then the fuel runs down to its foot.
- **The ground, or a wall's foot.** 60 % of the fuel gets there still to burn. It is gathered, poured into fuel's spill
  model once a second and lit, so it burns as a pool, which heats what is round it.
- **On the way.** Its burning drops light spills and gas clouds they pass over.

**Thermite** (tool 11, `PlaceThermite`) is a charge of 0.75, 2 or 5 kg put on the member or floor in reach (1.5 m). A
click puts it there and lights it. After a 2 s fuse it burns for 40 s × (mass / 0.75 kg)^⅓ and gives 4.0 MJ/kg, evenly:

- **It melts through steel.** A quarter of the heat melts the plate it sits on, at 1.26 MJ/kg (heating steel to 1,538 °C
  and melting it). The hole is square and goes through the plate, no wider than the plate, so the section lost is the
  plate's thickness times the hole's width, taken with `SetMemberRemaining`. A charge on an I-section's flange melts the
  flange, one on its side the web. The rest of the box or the I is left.
- **It heats the steel round it.** Another quarter goes into the 0.3 m of the member round the charge
  (`BuildingFire::addHeat`). The other half leaves as light, sparks, smoke and iron that runs off.
- **It lights things.** After 2 s of burning, timber it is on catches, or the contents of a room it stands in (within
  1.5 m of the floor). A spill at it lights.
- **Concrete and brick** are not changed by it.

The charge rides on its member as that moves, and goes with it when it gives way. Each charge logs what it did when it
burns out: `0.75 kg of thermite on member 0 burnt out: 8.7 cm2 of its section melted, 92.5 % of it left, 75 C there`.

**A hot spot.** `addHeat` puts heat (J) into a length of a steel member by EN 1993-1-2's specific heat. That length has a
temperature of its own. The member is as strong as its hottest section, but only the hot length expands and loses
stiffness (the two lengths act in series). The spot cools into the room as the rest does, and into the cooler steel at
both its ends, k ΔT / √(π α t), which warms the rest. Within 5 K of it, the two are one again.

**Fires outside a building.** Once a second, `UDestructFireWorld` hands fuel's pool fires, fireballs and flash fires
to the buildings within their reach. A pool fire reaches as far as its flames give 5 kW/m² as a point source
radiating 30 % of its heat, and never less than 3 diameters plus its flame length plus 5 m. Each outside window and
door then takes the exposure on its outer face, set with `ZoneFire::setOutsideFire`:

- fuel's `surfaceExposure` for the pool fires;
- `fireballIrradiance` for each fireball, and the fireball's flame temperature inside one;
- a flash fire's front: 173 kW/m² (TNO Yellow Book) and 900 °C gas for the 2 s it burns at a point. A flash fire
  that reaches into a room through an open window or door lights it.

Faces below 2.5 kW/m² over the surroundings, with gas under 40 °C, are let go. That is well short of the 12 kW/m²
that lights wood with a pilot (Babrauskas). From there the zone model works as for a fire inside:

- the glass cracks and falls out by its own rules;
- once a window is open, the fire's radiation through it heats the fuel just inside;
- flames at the window (gas at 500 °C or more) light that fuel with a pilot.

**Blasts.** `ADestructBuilding::ApplyBlast`, the one entry for C4, BLEVEs and vapour cloud explosions, calls
`BuildingFire::blast`. That breaks each closed window whose side-on overpressure (Kinney & Graham) reaches the
pane's strength. Strengths are spread between 1 kPa, where the weakest panes go, and 6.9 kPa (1 psi), where nearly
all have gone (Clancey 1972, as tabulated by CCPS). Each window's strength is fixed by its index. A broken window lets
air into a fire later, as one the fire broke would.

**Inspect mode** adds a heated member's state to the readout, for any member warmed by 20 K or more or that has lost
strength: "fire: 106 C, strength 100 %, stiffness 99 % left". While any building has a room alight, the HUD shows "A
BUILDING IS ON FIRE" ("N BUILDINGS ON FIRE") among its mode lines.

**Flames.** Until the effects stream's flame and smoke volumes land, `UDestructFire::DrawFlames` shows the simplest
flames that say where a fire is. They are orange glows (`ADestructEffects::Glow`) redrawn every 0.2 s: round where a
growing room fire started, sized by its heat release, or across the whole floor once the room is fully involved; and
up the facade from each window with flames out of it, as long, as far out and as deep as Annex B has them.
`dc.Fire.StandInFlames 0` leaves them out, for whatever draws the flames instead. The flamethrower's stream and burning
thermite are drawn with the effects' flames and light (docs/effects.md, "Flames").

`tools/scripts/fire_outside.txt` (in `tools/test_game.sh`) lights 250 L of gasoline poured 1.5 m off the steel tower's
west wall. What it showed:

- The flames put 107 kW/m² on the nearest window.
- Its glass was out at 0.1 min, and the room behind was alight at 0.2 min.
- At 1 min, 4 rooms were burning (20.3 MW), the smoke at 301 °C.

`tools/scripts/fire_tools.txt` (also in the suite) checks the tools:

| Check | Got (2026-12-24) |
|---|---|
| The torch held from 0.6 m outside a ground-floor window of the steel tower | Glass out at 2 s, the room lit 1 s later, once |
| That fire 30 min on (office fuel, protection on) | 4 rooms burning, 21.4 MW, smoke 471 °C; protected steel 115 °C, the slab 418 °C |
| Inspect on a column of that room | "fire: 106 C, strength 100 %, stiffness 99 % left"; the HUD says a building is on fire |
| A 0.75 L Molotov thrown from 10 m at a first-floor window of the other tower | Broke it, burst in the room 0.9 s after the throw, the room alight; 1.0 MW at 5 min (EN 1991-1-2's medium t² growth) |
| One thrown at the ground | A gasoline pool fire |
| The torch on 20 L of spilt gasoline | Alight |
| The lance held up under the walk-up's ground-floor ceiling | The timber caught after 3 s, the room alight |
| The backpack flamethrower on a ground-floor window of the 30-storey tower from 6 m | Glass whole after 2.5 s, out after 3 s, a room behind it alight |
| It fired at the ground from 9 m | A burning pool of gasoline |
| Its 18 L | Gone in 7.2 s; fresh tanks after 10 s |

`tools/scripts/thermite.txt` (in the suite) has thermite, and the flamethrower on steel, the steel tower's fire
protection stripped:

| Check | Got (2026-12-24) |
|---|---|
| 0.75 kg on the corner ground column (box 300 x 300 x 10 mm) | 8.7 cm² melted, 92.5 % of the section left, 75 °C there |
| 5 kg up under a first-floor edge beam | 13.5 cm² melted (its whole flange), 70.2 % left, 676 °C there; it held its floor |
| 2 kg against the walk-up's timber | The room alight |
| 0.75 kg on the concrete tower's column | Nothing |
| A whole tank of the flamethrower (7.2 s) on another corner column | 44 °C |

So neither fells a steel tower's column by itself: the flamethrower is for windows, rooms and timber, and thermite takes
several charges, or light sections.

`tools/scripts/block.txt`'s C4 (5.5 kg TNT) broke 13 of the steel tower's windows and 35 of the 30-storey's.

### For the effects stream

`UDestructFire::Rooms(TArray<FFireRoomView>&)` gives, per room:

- its world box (cm), storey and phase;
- heat release inside it (W);
- the smoke layer's and the air's temperature (K);
- the layer's underside (world z, cm; the floor once one zone);
- the smoke's extinction (1/m: visibility about 3/K m) and emissivity;
- where its fire is.

`Openings(TArray<FFireOpeningView>&)` gives, per window, door and open bay line:

- its centre, normal (out of the room), width, sill and soffit (world);
- whether it is a window, to outside, and open;
- smoke out and air in (kg/s);
- the neutral plane, smoke out above it and air in below (world z);
- the flames out of it (Annex B), with heat release (W), length above the soffit (cm), how far off the wall their axis
  stands and how deep they are (cm; B.4.1 with a wall above the window), and temperature at the opening (K).

Holes between storeys are not in these views yet. Fuel's pool fires and fireballs are in `ADestructFuel::PoolFires()`
and `Fireballs()` (docs/fuel.md).

### For the fuel stream: heat on members

The call is `UDestructFire::For(Building)->AddExposure(Member, QInc, GasT, Hc)`:

- QInc: incident radiation, W/m², including σT_amb⁴ for the view the flames leave;
- GasT: the gas round the member, K;
- Hc: its convection coefficient, W/m²K.

Rules:

- **Holding.** An exposure holds until the next call for that member, for at most 2 s, so calling once a tick or
  once a second gives the same heat.
- **Several fires.** Several calls for one member in the same tick add up: radiation above the surroundings adds,
  and the hotter gas wins with its h_c (`dc::fire::combine`). Call once per member with fires already combined, or
  once per fire.
- **What it heats.** The exposure heats steel members, and concrete, brick and timber through their own face
  profiles. This is on top of any room fire round them.
- **Clock.** It counts in game time, the fuel world's. With `dc.Fire.Speed` above 1 the building fire runs faster
  than the fuel world, and an exposure's heat is spread over the fire time that passes with it: about the right
  heat, at a lower flux. Fuel's fires and the buildings' are only in step at speed 1.
- **Jumps.** When the fuel world jumps ahead (`fuelstep`), `ADestructFuel` calls `StepWith(seconds)` on each building
  it heated, so their fires keep up.
- **Read-back.** `MemberTemperatureC(Member)` reads the member's temperature back; `fuelinfo`'s watched member is
  this.

## Not modelled

- **Tensile membrane action** in floors (see above).
- **Concrete spalling.**
- **Strength lost for good after cooling.** Members take the strength of their temperature now. Steel getting most of
  its strength back as it cools is close to right, and the frame keeps any yielding it did. Concrete getting its
  strength back is not: real concrete keeps the loss from the hottest it reached. So collapses in the cooling phase
  of concrete buildings are missed.
- **Vertical spread through shafts and stairs.** Rooms are only the floor panels' bays, so the core's shafts and the
  stairs are rooms like any other.
- **Doors.** `BuildingFire` puts in none, so flats behind cross walls are cut off from each other except by the
  facade and fallen floors.
- **Sprinklers, firefighting and wind on the openings.**
- **Near-field flames in fully involved bays.** Rein's travelling-fire near field is not modelled: a fully involved
  bay's members see its zone temperature, and Annex C's local fire only while it is growing.
- **Roof holes and holes to the outside.**
- **Vehicle fires.** Vehicles don't burn yet. A crashed tanker's spill does, and spreads into a building as any pool
  fire does.
- **Hot work.** Cutting steel throws sparks and slag that can light things metres away; here the torch and lance
  light only what their flame is on.
- **An incendiary's head start.** A Molotov's gasoline in a room starts the room's t² growth from nothing, with no
  burst fireball and no fuel of its own. Thrown outside, its 0.75 L comes out as a 2 m pool of fuel's spill grid that
  burns out in seconds. A real splash would burn for 10 to 30 s over about a square metre.
- **The flamethrower's fuel in a room.** It lights the room, and the room's fire grows as from any other start. The litres
  of gasoline burning in there (tens of MW for as long as they last) are not added. Nor is fuel that stays on a roof.
- **The stream as fuel in flight.** The whole arc turns with the nozzle at once; a real stream trails behind it. Wind
  doesn't bend it.
- **Thermite on boats, tanks and vehicles.** Only on a building's members and floors.
- **Two charges on one member** each melt their own hole, but share one hot spot, which is then hotter than two apart
  would be.
- **Glass against what hits it.** A thrown bottle breaks any pane it meets; debris and the player don't break glass.
- **Mixed uses.** The use is the same throughout a building.
- **Speed.** The zone model takes about 0.12 ms per fire second for 64 bays (measured), and its cost grows with the
  number of rooms. Scaled, not measured, a 30-storey tower's 1080 rooms would take about 2 ms per fire second. When
  `firespeed` asks for more than a tick's 4 ms allows, the fire runs slower than asked and says so in the log. The
  10-storey tower's 160 rooms kept up with 60× speed in the scripted test.
