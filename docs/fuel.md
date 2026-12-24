# Fuel: tanks, spills, pool fires, BLEVEs and vapour clouds

The game's fuel physics (M3, docs/BUILD_PLAN.md; design in docs/DESIGN.md section 6). The models are in
DestructCore, `Source/DestructCore/{Public,Private}/Fuel/`, plain C++ checked by `core/tests/FuelTests.cpp`; the game
side is `ADestructFuel` (`Source/DestructGame/{Public,Private}/DestructFuel.*`). Every model is a published
engineering one; the sources are cited in the headers next to the code. Where a number is an estimate of ours it says
so there and below.

## What is modelled

| Part | File | Model |
| --- | --- | --- |
| Products | `FuelProducts` | Gasoline, diesel, Jet A, kerosene, crude, heptane, propane, butane: density, heat of combustion, Babrauskas burning rates, flash and boiling points, flammable limits, soot yield. Liquefied gases: Lee-Kesler vapour pressure, Rackett liquid density, Watson latent heat, virial (Abbott) vapour density, Brock-Bird surface tension. |
| Tanks | `Tank` | Vertical, horizontal and box compartments; holes anywhere drain by Bernoulli through an orifice, Q = Cd A sqrt(2 g h + 2 dP / rho), Cd 0.61 sharp-edged, 0.81 short tube; RK4 in time. |
| Spills | `Spill` | Shallow water on a height grid: finite volumes, HLL fluxes with Audusse hydrostatic reconstruction (lakes stay at rest on slopes), Manning friction (n 0.013, smooth concrete or asphalt) and laminar friction in thin films; the last 5 mm (TNO Yellow Book, CPR 14E: least pool thickness on flat concrete or asphalt) stays as a film. Evaporation by Mackay-Matsugu; liquefied gases boil off on the heat the ground conducts (Shaw and Briscoe). |
| Pool fires | `PoolFire` | Burning rate m'' = m''inf (1 - exp(-k beta D)) (Babrauskas); flame length by Heskestad (= EN 1991-1-2 Annex C), scaled by Thomas's wind correlation, tilt by the AGA correlation; surface emissive power by Mudan and Croce, capped so the flame radiates no more than the NISTIR 6546 radiant fraction 0.35 exp(-0.05 D); water-vapour transmissivity (Pietersen and Huerta); view factors by numerical integration over the tilted solid flame, checked against Mudan's closed forms; the Annex C plume temperature above the flame. |
| Heat on members | `PoolFire` | Per member the incident radiation (perimeter-averaged, so EN 1993-1-2's lumped A_m/V holds), the gas temperature round it and its h_c: in a flame 900 C at most (Annex C) with h_c 50 (EN 1991-1-2 3.2.3, a hydrocarbon fire), in the plume the Annex C temperature with h_c 25, elsewhere radiation only. |
| Pressurised tanks | `Bleve` | A lumped saturated tank (one liquid-vapour mixture, its internal energy raised by the fire): the wetted wall boils into the liquid, the wall over the liquid and its crown heat as plates; the boiling liquid swells (DIERS churn-turbulent drift flux) and wets more of the wall; relief valve sized by NFPA 58 (53.632 A^0.82 SCFM of air at 120 % of set), venting choked vapour, or froth by Fauske's equilibrium rate model (API 520 two-phase Kd 0.85) when the swell reaches it; ASME VIII-1 UG-27 wall; it ruptures when the hoop stress reaches the crown's strength at its temperature (EN 1993-1-2), or when its contents reach their critical point. |
| BLEVE | `Bleve` | Fireball diameter, duration and height (CCPS: D = 5.8 M^(1/3), t = 0.45 M^(1/3) under 30 t, 2.6 M^(1/6) above; H = 0.75 D), radiant fraction 0.27 P^0.32 (P in MPa), emissive power f M dHc / (pi D^2 t); the TNO correlations for comparison; blast from the expansion energy of the flashing liquid and the vapour (CCPS) as TNT (4.68 MJ/kg) times 1.8 for a surface burst; three fragments taking a fifth of the energy (an estimate). |
| Vapour clouds | `VapourCloud` | Gaussian puffs reflected at the ground with Briggs's open-country and urban sigmas; clouds denser than air slump first as a cylinder (van Ulden: dR/dt = 1.07 sqrt(g' H)) taking in air through the top (HEGADAS), and turn passive when their slumping falls below the friction velocity. Lit, the connected flammable region burns as a flash fire (front at 8 times the laminar burning velocity, an estimate); the part inside congested space explodes with W_TNT = 1.8 eta m dHc / E_TNT (CCPS TNT equivalence; eta 1 / 3 / 10 % for low / medium / high congestion, estimates in CCPS's 1-10 % range). |

## What is checked, and against what

`core/build/dc_tests Fuel` (28 tests). Against published data:

- Propane's vapour pressure at 20 C (NIST: 0.8364 MPa) and boiling point (-42.1 C), its liquid density (500.5 kg/m^3);
  butane's at 20 C and at -0.5 C: within 2-3 %.
- A tank draining through a hole follows Torricelli's law exactly (level and volume within 0.5 %).
- Burning rates follow Babrauskas; a large gasoline fire burns down 4.5 mm a minute (DESIGN.md: about 4).
- Heskestad's flame length equals EN 1991-1-2 Annex C's; Thomas's, fitted to other fires, agrees within 30 %.
- The numerical view factor matches Mudan's closed forms within 3 %, and the exact disc factor above the flame.
- Steel strength at temperature is EN 1993-1-2 table 3.1; choked flow is API 520's formula; Briggs's sigmas at 1 km.
- The shallow-water spill keeps its volume to 1e-6, holds a lake at rest in a bowl, follows Ritter's dam-break
  solution within 5-10 %, and spreads to the 5 mm film; lit at one end, the flame crosses a standing pool at its
  spread speed (1.5 m/s above the flash point, an estimate) in the game's 0.1 s steps as in 1 s ones.
- CCPS and TNO fireball correlations agree within 6 % (diameter) and 15 % (duration) from 1 to 100 t.

Against the model's own formulas only (transcription checks): the Annex C plume temperature, emissive power, flash
fraction, the NFPA 58 valve, the TNT equivalent of a BLEVE and a vapour-cloud explosion, puff mass fractions.

Model results, not validated against an experiment:

- **The LPG bullet in a fire** (2.5 m across, 11 m long, propane; `FuelTankInFire`), fully engulfed (900 C, h_c 50):
  half full, its relief valve opens after 221 s, the pressure reaches 23 bar g (135 % of set: the fire puts about
  three times the NFPA 58 design heat into the liquid), and it ruptures after 380 s with its crown at 523 C, 13.2 t
  left: a 137 m fireball for 10.6 s and 371 kg of TNT. 85 % full, the liquid swells to the valve, the tank runs
  liquid-full and its contents reach the critical point after 502 s (41 bar g): 17.6 t, a 151 m fireball, 609 kg of
  TNT. In a fire within the valve's design basis (500 C, h_c 25) it holds its set pressure for the hour.
- **Compared with RAX 201** (FRA, 1973: a 33,000 gal DOT 112A340W tank car of LPG in a JP-4 pool fire, ruptured after
  24.5 min): the model's 6-8 minutes is three to four times quicker. The test car was larger and its wall thicker,
  and the test fire's heat flux is not in the sources we could read; the model's engulfment (Annex C's 900 C flame
  everywhere round the tank) is at the hot end of what pool fires do. We have not tuned it to RAX 201. The test
  checks only a plausible range (3-40 min).
- Pool-fire heat on a steel column, spill spread on real ground, flash-fire extent and vapour-cloud explosion yields
  are not checked against experiments; the yields are estimates.

Not found: the TNO multi-energy method's blast curves (so VCEs use TNT equivalence), measured RAX 201 tank
parameters, and spill-depth data beyond the TNO minimum thickness.

## In the game

`ADestructFuel` (one in the world, spawned when a script or tool first needs it) holds the tanks, one spill grid per
product (0.5 m cells, 64 m across round the first tank of that product; the ground's heights traced from the world,
storage tanks standing in it as walls), its vapour cloud, the pool fires and fireballs. It steps them in 0.1 s steps
on the game clock.

- **Holing a tank**: the angle grinder, oxy-fuel torch and thermal lance cut a hole through the shell (5 mm, API 650's
  least for tanks under 15 m across; pressure tanks their ASME wall) at their steel cutting rates, 3 mm, 4 mm and
  4 cm wide; the hole grows as they work. The liquid jets out by Bernoulli and lands where its jet carries it.
- **Ignition**: the torch's and lance's flames light what pours out of the hole they cut; a C4 charge's fireball (about
  1 m plus a metre per cube root kilogram, an estimate) lights fuel it reaches; a BLEVE's fireball lights everything
  inside it; pool fires light vapour clouds that drift into them. Below their flash point fuels take a while to light.
- **Pool fires heat steel members** (see "Members" below) and pressurised tanks: each tank's wetted side (bottom
  and sides) and the side over its liquid (top and sides) take the mean exposure of those faces.
- **BLEVE**: the blast goes to the buildings, the debris and the player as a charge's does (`ApplyBlast`), with the
  fireball's radiation on members for its duration. Fragments are logged but not thrown yet.
- **Vapour**: spills that are not burning and vents that are not alight feed puffs (gathered for a second, starting at
  the upper flammable limit); a jet or relief vent in a flame burns as a jet fire (its radiation is not modelled yet).
  Every building's bounds count as medium congestion for vapour-cloud explosions.

### Road tankers and LPG trucks

`AddVehicleTank` puts fuel on the vehicles stream's tanker (`ADestructVehicle`, docs/vehicles.md). With a liquid fuel
each of its four compartments (the lattice's payload groups 0-3, front to back) is a horizontal cylinder; with a
liquefied gas one pressure tank runs the length of all four (an LPG truck), with its ASME wall and NFPA 58 valve.

- **Size** (estimates): a fuel tank is taken as round with about the area of the elliptical tank that fills 90 % of
  the lattice's 1.8 by 2.5 m section, 1.91 m across: 17.8 m3 of gasoline (13.2 t) at 90 %, near the 14 t the
  vehicles stream tested with. An LPG tank, round, fills 90 % of the narrower side: 1.62 m across and 6.9 m long,
  14.2 m3, 4.0 t of propane half full, with a 10.2 mm wall.
- **It moves with the truck**: each step the tank's centre and axes come from its nodes, and its holes go with it;
  liquid from a hole falls from where the hole is to the ground under it.
- **Its mass is the truck's payload**: as a compartment drains, `SetPayload` takes its fuel off the lattice's nodes.
- **Tools**: the grinder, torch and lance cut the compartment nearest the point they work on (the trace hits the
  truck's bump box), as on a storage tank.
- **Crashes tear it** (estimates): each beam of a compartment's shell, heads or bulkheads (a beam with an end on its
  nodes) that breaks tears 200 cm2 (a 3 cm split along a 0.6 m cell), up to 0.5 m2, where the lowest broken beam is;
  an LPG tank's wall, three to four times thicker, 50 cm2 a beam, up to 0.05 m2. A tear below the liquid drains it.
  Liquid thrown out by the impact itself (surge) is not modelled.
- **Checked** (`tools/scripts/tanker.txt`, headless):
  - **Holed with the lance:** the lance holes compartment 1 of a gasoline tanker 0.49 m up its side, 97 cm2.
    27.4 L/s pours out, the Torricelli flow for the head.
  - **Drained:** the compartment drains until 1.04 m3 is left, the volume below the hole. The truck's lattice is
    2662 kg lighter, the 2664 kg of gasoline that left it.
  - **The LPG truck beside it:** the fire lights and spreads under the LPG truck parked 6 m away. Its relief valve
    opens at 17.2 bar g after 161 s, and it BLEVEs after 273 s: 3.4 t of propane, an 87 m fireball, 93 kg of TNT.
  - **The crash:** a second tanker run at 80 km/h into the 10-storey tower's corner column crushes its cab 1.2 m.
    It breaks 17 beams round its front compartment and tears 0.34 m2 open, at the top of its front head. That is
    above the liquid, so none drains.

### Members: the heat interface with the fire stream

Agreed with the fire stream (docs/fire.md): per steel member, per fire step, an exposure `{qInc W/m^2 incident
radiation (including sigma T_amb^4 for the view the flames leave), gasT K, hc W/(m^2 K)}`, the net flux being EN
1991-1-2 (3.1)-(3.3) with eps_m 0.7; several sources combine by adding incident radiation above the ambient and the
hotter gas winning with its h_c. The fire stream's `UDestructFire::For(Building)->AddExposure(Member, QInc, GasT, Hc)`
holds each exposure until the next call for that member (2 s at most), and its member heating (EN 1993-1-2 4.2.5, also concrete and timber) weakens the frame.
`ADestructFuel::HeatMembers` gives it each member's exposure once a second, and in `fuelstep`'s jumps it steps the
building's fire along (`StepWith`). The temperature `fuelinfo` shows for the watched member is read back from it, so
the tower's sprayed fire protection counts: `tools/scripts/fuel.txt` strips it (`fireprotect 0 0`). Steel members
within twice a pool fire's diameter or flame length (the larger) plus 5 m, or 1.5 fireball diameters, are heated
once a second.

### For the effects stream

`ADestructFuel::PoolFires()` gives, per pool fire: the burning area's centre and bounding box, area, equivalent
diameter, flame length and tilt (radians from vertical, and the downwind direction), surface emissive power (W/m^2),
heat release rate (W) and the fuel's soot yield. `Fireballs()`: ground point, diameter, duration, age and emissive
power (the centre rises from D / 2 to 0.75 D: `Centre()`). `FlashFires()`: the cells the flame front went through,
the time it reached each, their size. Until the effects stream draws them, pool fires are stand-in glows through the
tilted flame and a fireball is one large glow; the spill is drawn as flat cells, dark where burning.

### Script commands

| Command | Does |
| --- | --- |
| `fueltank PRODUCT X Y DIAMETER HEIGHT FILL` | A storage tank on the ground (m; FILL a share of its height). |
| `lpgtank PRODUCT X Y LENGTH DIAMETER FILL YAW` | A pressure tank on saddles 0.6 m high. |
| `fueltanker PRODUCT X Y YAW FILL` | A road tanker loaded with it (a liquefied gas makes it an LPG truck); the `car` commands drive it. |
| `fuelload PRODUCT FILL` | Load the tanker the `car` commands drive (one `car crash tanker ...` made, say). |
| `aimtank TANK HEIGHT` | Look at the tank's shell HEIGHT m above its bottom, on the near side. |
| `fuelpour PRODUCT X Y M3` | Pour liquid on the ground. |
| `fuelignite X Y Z` | A burning match there. |
| `fuelstep SECONDS` | Step the fuel world that far at once: its fires, tanks and clouds, and the fires of the buildings they heat (the members weakened as they go, docs/fire.md). The frames don't move during the jump; a member that lost its strength gives way on the ticks after it. |
| `fuelwind SPEED TOWARD_YAW` | The wind (m/s at 10 m, toward degrees from +X): sets `dc.Wind.Speed` and `dc.Wind.Direction`, the one wind the fuel, dust and smoke follow (default 3 m/s toward 30 degrees; the fuel scripts set 2 toward 0). |
| `fuelwatch BUILDING I J STOREY` | Log that column's temperature with `fuelinfo`. |
| `fuelinfo` | Log tanks, spills, clouds and the watched member. |

Products: gasoline (petrol), diesel, jeta, kerosene, crude, heptane, propane (lpg), butane.

## Not done yet

Blasts and fireballs don't move or burn vehicles (a BLEVE leaves its truck standing, empty); a road tanker's own
tank isn't heated by a fire under it (its shell giving way over the liquid, as aluminium ones do); liquid thrown out
by a crash's surge; C4 placed on a tank; jet-fire radiation; BLEVE fragments thrown as debris; wind and weather from
the world; the player taking heat.
