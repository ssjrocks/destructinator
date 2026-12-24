# Tool settings

Hold Shift and turn the mouse wheel to change the setting of the tool in your hand: up for the bigger one, down for the
smaller. Each tool keeps its own setting while you use another. The wheel alone still changes tools, and in the crane's
cab Shift is still the hoist. With C4 in hand, Ctrl and the wheel set the detonator's delay.

The settings are the sizes the real tools come in, and what each one changes comes from makers' figures. The tool each
row of `kTools` describes (docs/game.md, "Tools") is one of its settings, and the one it starts on, so a player who never
touches the settings has the tools at the rates they had. Two limits are new, and hold for the defaults too: how deep a
grinder goes into concrete, brick and timber, and how thick a plate a torch tip cuts (both below).

| Tool | Settings (the default in bold) | What it changes |
|---|---|---|
| Hammer | 16 oz, **20 oz**, 28 oz framing, 4 lb club | how hard a blow lands, how often, and what it chips off |
| Sledgehammer | 8, 10, **11 (5 kg)**, 12, 16, 20 lb | the same |
| Jackhammer | SDS-plus, SDS-max, 11 kg, **30 kg** | concrete and brick broken out a second |
| Angle grinder | 4½", **5"**, 7", 9" | how fast it cuts, and how deep it can |
| Oxy-fuel torch | tips 000, 00, 0, 1, **2**, 3, 4, 5, 6 | the thickest steel it can cut |
| Thermal lance | 1/4" rod, **3/8" rod**, 5/8" bar | how fast it burns through |
| C4 | **1** to 16 blocks a click; detonators of **0** to 1000 ms | the charge's mass; when it goes off |
| Wrecking ball | 0.9, 1.8, **2.7**, 3.6 t | the ball's mass and size |
| Molotov | 0.33 L, **0.75 L**, 1 L bottles | the gasoline in it, its weight and how fast it leaves the hand |
| Flamethrower | light (9 L), **backpack (18 L)** | how much it fires a second, how far, and for how long |
| Thermite | **0.75**, 2, 5 kg | how much steel it melts and heats, and how long it burns |

The code is in `DestructTools.h`/`.cpp` (`DestructToolOptions`, `DestructToolWith`) and `ADestructCharacter`
(`SetToolOption`, `UseTool`). `dc.ToolPower` multiplies the cutting rates of every setting alike.

## Hammers and sledges

**This is a model: no measurements of head speed against head weight were found.** A swing puts about the same work W
into whatever it moves, the head and the arms (taken as 1 kg at the head), so a heavier head lands slower:
v = sqrt(2 W / (m + 1 kg)). Lifting the head for the next swing costs m g h more (h 0.4 m for a hammer, 1.2 m for a
sledge), and the swinger keeps up a steady power, so heavier heads also swing less often. W and the power come from the
default tools: 20 oz at 8 m/s twice a second, 5 kg at 10 m/s 0.7 times a second. What a blow takes off goes with its
energy.

| Head | Mass | Lands at | Energy | Swings a second | Blow | Material a second, against the default |
|---|---|---|---|---|---|---|
| 16 oz | 0.45 kg | 8.3 m/s | 16 J | 2.02 | 4.2 N·s | 0.87 |
| 20 oz (default) | 0.57 kg | 8.0 m/s | 18 J | 2.00 | 5.0 N·s | 1.00 |
| 28 oz framing | 0.79 kg | 7.5 m/s | 22 J | 1.97 | 6.5 N·s | 1.20 |
| 4 lb club | 1.81 kg | 6.0 m/s | 32 J | 1.83 | 11.9 N·s | 1.63 |
| 8 lb | 3.63 kg | 11.4 m/s | 235 J | 0.73 | 41.3 N·s | 0.99 |
| 10 lb | 4.54 kg | 10.4 m/s | 246 J | 0.71 | 47.2 N·s | 1.00 |
| 5 kg (11 lb, default) | 5.00 kg | 10.0 m/s | 250 J | 0.70 | 50.0 N·s | 1.00 |
| 12 lb | 5.44 kg | 9.7 m/s | 253 J | 0.69 | 52.5 N·s | 1.00 |
| 16 lb | 7.26 kg | 8.5 m/s | 264 J | 0.65 | 61.9 N·s | 0.98 |
| 20 lb | 9.07 kg | 7.7 m/s | 270 J | 0.62 | 70.0 N·s | 0.95 |

So a heavier sledge hits much harder (its impulse goes to the wall it strikes) but breaks out no more material in a
minute: the arms, not the head, are the limit.

## Breakers

| Setting | Tool | Impact energy | Blows a minute | Weight | Concrete an hour |
|---|---|---|---|---|---|
| SDS-plus | Bosch GBH 2-26 | 2.7 J | 4000 | 2.7 kg | 0.07 m³ |
| SDS-max | Bosch GSH 500 | 7.5 J | 2900 | 5.8 kg | 0.14 m³ |
| 11 kg | Bosch GSH 11 VC | 23 J | 1700 | 11.4 kg | 0.25 m³ |
| 30 kg (default) | Bosch GSH 27 VC | 62 J | 1000 | 29.5 kg | 0.40 m³ |

Material broken out goes with the impact power, energy times blow rate, as if breaking a cubic metre took the same
energy whatever the tool (Teale's specific energy). The 30 kg breaker's 0.4 m³ an hour is the game's own estimate from
before; the others follow from it. None of them does anything to steel.

## Angle grinders

| Disc | Tool | Input | Speed | Weight | Kerf | Cuts deep | Steel | Against the 5" |
|---|---|---|---|---|---|---|---|---|
| 4½" (115 mm) | DeWalt DWE4056 | 800 W | 11 800 rpm | 1.8 kg | 2.5 mm | 27 mm | 27 mm²/s | 0.89 |
| 5" (125 mm, default) | DeWalt DWE4157 | 900 W | 11 800 rpm | 2.1 kg | 2.5 mm | 33 mm | 30 mm²/s | 1 |
| 7" (180 mm) | DeWalt DWE493 | 2200 W | 8 500 rpm | 6.1 kg | 3 mm | 61 mm | 61 mm²/s | 2.04 |
| 9" (230 mm) | DeWalt DWE4579 | 2600 W | 6 500 rpm | 5.9 kg | 3 mm | 68 mm | 72 mm²/s | 2.41 |

An abrasive disc is taken to spend about the same energy on each cubic millimetre whatever its size, so the section cut a
second goes with the motor's power over the kerf's width.

**How deep.** A disc only goes in as far as it stands out past its flange and guard. In a solid section (concrete,
brick, timber) the grinder stops once it has gone that deep from every face; a wall it reaches from its two faces only.
So the 5" disc takes 36.7 % of a 180 mm wall and no more, and leaves the core of a 0.75 m concrete column. This holds for
the default disc too: before, the grinder could cut through any concrete, given time.

Steel is not limited, which is a simplification. The 10-storey tower's plates are up to 34 mm thick, about what the 5"
disc reaches, but the 30-storey tower's biggest columns are 86 mm plate, more than any disc here goes into from outside.
At real rates such a column would take the grinder hours anyway.

The depths are from other makers' machines of the same disc size: Metabo (27 and
33 mm), Bosch's GWS 18V-180 P (61 mm) and Hoffmann's WS 22-230 (68 mm). The 3 mm thickness of the 180 mm disc is assumed
to be the 230 mm one's; it wasn't confirmed.

## Cutting torch tips

Victor-style oxy-acetylene tips, from the Stoody/Victor chart (the speed is the middle of its range):

| Tip | Steel up to | Chart speed there | Cutting oxygen |
|---|---|---|---|
| 000 | 1/8" (3 mm) | 30 in/min | 22.5 ft³/h |
| 00 | 1/4" (6 mm) | 28.5 | 32.5 |
| 0 | 1/2" (13 mm) | 22 | 62.5 |
| 1 | 3/4" (19 mm) | 19 | 82.5 |
| 2 (default) | 1 1/2" (38 mm) | 15 | 155 |
| 3 | 2 1/2" (64 mm) | 11.5 | 232.5 |
| 4 | 3" (76 mm) | 10.5 | 295 |
| 5 | 5" (127 mm) | 8 | 437.5 |
| 6 | 8" (203 mm) | 5.5 | 550 |

A tip won't cut steel thicker than its rating; the HUD then says how thick the steel is and which tip it takes. The
thickness is the member's thickest plate (web or flange), a boat's deck or side plating (6 and 8 mm), or a tank's shell.
The default tip cuts everything in the 10-storey tower (up to 34 mm). The lower columns of the 30-storey tower, up to 86 mm,
need tips 3 to 5: before, the torch cut any thickness.

**A bigger tip doesn't cut faster.** On the chart, a given plate is cut at one speed, set by its thickness, and the tip
follows from the plate. In the game every tip cuts at the torch's one rate, 170 mm²/s of section (400 mm/min through
25 mm plate). The chart itself is slower than that on thin plate (about 40 mm²/s of section at 1/8") and faster on thick
(470 at 8"). Following it would have changed what the default tip does today, so it is left as a known simplification.
Oxygen isn't used up.

## Thermal lance rods

| Rod | Oxygen | Steel | Against the 3/8" |
|---|---|---|---|
| 1/4" (6 mm) | 7-7.5 ft³/min | 189 mm²/s | 0.63 |
| 3/8" (10 mm, default) | 11-12 | 300 mm²/s | 1 |
| 5/8" (16 mm) burning bar | 25-40 | 848 mm²/s | 2.83 |

The iron burns as fast as its oxygen lets it, and the heat is what does the cutting, so the rate goes with the oxygen
(the middle of each range). The rods' figures are Stoody's at 80 psi. The bar's is Lenco's at 90-150 psi, so part of its
lead is the higher pressure. Lenco's own table gives lower flows for the small rods (5-8 ft³/min for 3/8", 3-5 for 1/4"),
in about the same ratio. The note on the HUD says how long a rod lasts; in the game it doesn't run out.

## C4 and its detonators

A click places 1 to 16 M112 blocks (0.57 kg each) as one charge; 16 is what an M183 demolition charge assembly holds. The
blocks go side by side up the face, four to a layer. What the charge does is as docs/blast.md has it, for that mass.

**Delays.** Demolition charges are fired in sequence, so that each part of a building has begun to move before the next
is cut. Ctrl and the wheel choose the detonator on the charges you place next: 0 to 525 ms in steps of 25, then 600 to
1000 in steps of 100, the nominal firing times of Dyno Nobel's NONEL MS series. The right button fires all of them at
once, and each charge goes off when its own delay has run. The delay burns inside the charge, so one going off can't
cut off the next.

- Time runs with the simulation: slow motion slows the sequence, and pausing stops it.
- A charge goes off on the first frame after its time, so at 60 frames a second up to 17 ms late. Steps of 25 ms keep
  their order at 40 frames a second or more; below that, two may share a frame.
- A charge within 50 cm of one going off goes with it, whatever its delay (as blocks that close have always gone off as one).
- Real detonators scatter about their nominal time; these don't.
- A charge stays where it was placed if its member moves before it fires (within a second at most).

## Wrecking balls

| Ball | Mass | Across |
|---|---|---|
| 2,000 lb | 907 kg | 0.63 m |
| 4,000 lb | 1814 kg | 0.79 m |
| 6,000 lb (default) | 2700 kg | 0.90 m |
| 8,000 lb | 3629 kg | 0.99 m |

OSHA 1926.859(b) limits a ball to half the crane's rated load, at the boom length and lowest angle it is used at, and to a
quarter of the line's breaking strength, whichever is less. For this crane:

- It tips at 10,535 kg on the hook with its boom 0.30 rad (17 degrees) up (docs/crane.md). Load charts rate a crane on
  outriggers at 85 % of tipping (Tadano's TC 500-1 says so on each chart), 8.96 t; half of that is 4.48 t.
- A 5/8" rotation-resistant hoist line breaks at 50,000 lb (the same data sheet); a quarter is 5.67 t.

So up to 4.48 t is allowed, and the heaviest offered is 8,000 lb. The 2,000 lb steps are the game's choice. A ball is a
solid of the default's density, so its size follows from its mass. The hoist, its brake and the drum's drag are the
crane's and the same for every ball: 53 kN of pull and 79 kN of brake, sized for the default ball as before. (A Link-Belt
HTC-8650, a 50-ton truck crane, pulls 16,407 lb, 73 kN, at most.) A different ball is hung on when the crane is next brought
in, so choosing one and pressing on a wall brings the crane in again.

## Molotov bottles

| Bottle | Gasoline | Weight, full | Thrown at |
|---|---|---|---|
| 0.33 L (a beer bottle) | 0.33 L | 0.44 kg | 18 m/s |
| 0.75 L (a wine bottle, default) | 0.75 L | 1.0 kg | 15 m/s |
| 1 L | 1 L | 1.3 kg | 14 m/s |

The weights are the glass's (about 0.2, 0.45 and 0.55 kg) and the gasoline's at 0.74 kg/L. The speeds are a strong
overhand throw's, a little slower for heavier bottles. They are estimates, not from a source. What each does where it
lands is in docs/fire.md.

## Flamethrowers

| Setting | Gasoline | Fires | Leaves at | Lasts | Carries, aimed 10° up | Weight |
|---|---|---|---|---|---|---|
| light | 9 L | 0.5 L/s | 15 m/s | 18 s | 12 m | 14 kg |
| backpack (default) | 18 L | 2.5 L/s | 25 m/s | 7.2 s | 22 m | 31 kg |

The backpack is of the US Army M2's class: 4 US gallons (15 L) gone in about 7 s, 68 lb (31 kg) full, 20 m in use and 40 m
at most. This one holds a little more and carries 13 m held level, 22 m aimed a little up and 35 m at most, by the arc in
docs/fire.md. Its muzzle speed and the light one's figures are estimates, not from a source. Fresh tanks take 10 s (also
an estimate) and there is no end of them.

## Thermite charges

| Charge | Burns | Melts through steel plate 10 mm thick | 16 mm |
|---|---|---|---|
| 0.75 kg (default) | 40 s | a hole 8.7 cm across | 6.9 cm |
| 2 kg | 55 s | 14.2 cm | 11.2 cm |
| 5 kg | 75 s | 22.5 cm | 17.8 cm |

The smallest is the filling of an AN-M14 TH3 incendiary grenade: 26.5 oz (0.75 kg), which burns 40 s and goes through
1/2" (12.7 mm) of steel. By the heat balance in docs/fire.md, it melts a hole 7.7 cm across there. The bigger ones burn
longer with the cube root of their mass, which is an estimate. A charge lights 2 s after the click.

## On screen and in the hands

The tool card shows the setting next to the tool's name, with a line on what it is. The tool wheel shows each tool's. In the
hands, the hammer and sledge heads, the breakers, the grinder's disc and body, the lance's rod and the stack of C4 blocks
change with the setting, and so do the bottle, the flamethrower's nozzle and the thermite's canister; the torch's tips all look alike, and so does the crane's remote.

![Tool settings, from tools/scripts/tool_settings_shots.txt: the 4 1/2" and 9" grinders, the SDS-plus and 11 kg breakers, the 1/4" rod and the 5/8" bar, 16 blocks of C4, and the tool wheel with each tool's setting](images/tool-settings.jpg)

## Checked

`tools/scripts/tool_settings.txt`, in `tools/test_game.sh`, headless. It compares what was really taken off a member or put
into it ("DcTool: used ..." in the log), not the labels:

| Check | Expected | Got (2026-12-24) |
|---|---|---|
| 9" grinder against 4½", steel column | 2.71 times as fast | 2.71 |
| 5/8" bar against 1/4" rod, steel column | 4.48 | 4.48 |
| 30 kg breaker against SDS-plus, SDS-max and 11 kg, concrete wall | 5.74, 2.85, 1.59 | 5.7, 2.9, 1.6 |
| tip 00 on the 10 mm column and the workboat's 8 mm side | cuts nothing, asks for tip 0 | so |
| tip 2 on the column, tip 0 on the boat | cut | 17.0 cm² a second at ten times the rate; an 11 cm kerf |
| 5" disc in a 180 mm concrete wall | stops at 36.7 % | 36.7 %, and the 9" goes on |
| a 20 lb sledge's blow against an 8 lb one's | 1.69 times the impulse | 70.0 and 41.3 N·s |
| a 4 lb club hammer's against a 16 oz one's | 2.88 times, less often | 11.9 and 4.2 N·s; 5 blows and 6 in 3 s |
| 9" grinder against 4½" on a fuel tank | 2.71 times the opening | 18 and 6 cm² |
| Shift and the wheel, twice, with C4; the wheel alone, there and back | three blocks a click; tool 8, tool 7, still three | so; 1.71 kg goes off as one |
| charges on 0, 100 and 500 ms, and one on 1000 ms beside the first | off at 0, 100 and 500 ms, the last with the first | 0, 100, 500, 0 |
| 0.9 t and 3.6 t balls on two of the walk-up's front piers | each swings in at about 9 m/s and strikes; the heavier harder | 9.0 m/s both; 73 and 95 kN, a pier broken each |
| each size in the hands | at least half its parts in view, none cut by the near plane | so |

Not checked: how the settings feel to play, by hand. The keys were pressed through the game's own input, not on a
real mouse.

## Left out

- Wear: discs, chisels, tips and rods last for ever, and nothing runs out of oxygen or gas.
- Kickback, and the tools' weight on the player.
- The width of the grinder's kerf on tanks and boats stays 3 mm whatever the disc.
- The hammers have no setting for the claw or a chisel, and the breakers none for the bit.

## Sources

- Hammers, sledges: none found for the swing; the model above.
- Breakers: Bosch [GSH 27 VC](https://www.bosch-professional.com/gh/en/products/gsh-27-vc-061130A000),
  [GSH 500](https://www.bosch-professional.com/om/en/products/gsh-500-06113387L0),
  [GBH 2-26](https://www.bosch-professional.com/middle-east/en/products/gbh-2-26-dre-0611253703);
  [GSH 11 VC](https://www.lectura-specs.com/en/model/tools/power-tools-demolition-hammers-breakers-bosch/gsh-11-vc-11765661) (Lectura).
- Grinders: DeWalt [DWE4056](https://www.dewalt.ie/product/dwe4056-qs/800w-115mm-angle-grinder),
  [DWE4157](https://www.dewalt.ae/product/dwe4157-qs/125mm-900w-angle-grinder-slider-switch),
  [DWE493](https://dewalt.ae/product/dwe493-b5/180mm-2200w-angle-grinder),
  [DWE4579](https://www.dewalt.ae/product/dwe4579-qs/2600w-230mm-angle-grinder). Depths:
  [Metabo](https://www.metabo.com/t3/fileadmin/metabo/zentrale_Inhalte/010_maschinen/Winkelschleifer/PDF/Matrix_Metabo_WSBrushless_EN.pdf),
  [Hoffmann WS 22-230](https://hoffmann-group.com/BG/en/soltec/p/077155-4935431730), Bosch GWS 18V-180 P. Discs:
  [Bosch](https://www.bosch-diy.com/ae/en/p/cutting-disc-for-metal-straight-2762819).
- Torch tips and lance rods: Stoody/Victor catalogue pages
  [121](https://www.stoodyind.com/Catalogs/FISC/current/05catpg121.pdf) and
  [201](https://www.stoodyind.com/Catalogs/FISC/current/05catpg201.pdf); the burning bar,
  [Lenco](https://www.scribd.com/document/540734970/Burning-bar-oxylance-manual).
- Detonators: Dyno Nobel, [NONEL MS 1.1B technical data sheet](https://dynonobel.com/siteassets/product-hub/tech-info/ms11b.pdf).
- Flamethrower: [M2](https://en.wikipedia.org/wiki/M2_flamethrower) and
  [D-Day Overlord](https://www.dday-overlord.com/en/material/weaponry/m2-flamethrower/) for its fuel, weight, ranges and burn time.
- Thermite: [AN-M14 TH3](https://man.fas.org/dod-101/sys/land/m14-th3.htm) (FAS, after FM 23-30).
- Wrecking balls: [OSHA 1926.859](https://www.osha.gov/laws-regs/regulations/standardnumber/1926/1926.859);
  [Tadano TC 500-1](https://mediahub.tadano.com/m/1a3bfd34beb2cf80/original/doc_tadano_tc-500-1_datasheet_imperial_en.pdf);
  [Link-Belt HTC-8650](https://www.maximcrane.com/wp-content/uploads/2021/07/HTC-8650_50T.pdf).
