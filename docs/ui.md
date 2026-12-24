# The game's screens: menus, HUD, settings

Everything on screen is Slate built in C++: no widget assets, so the repository builds from code alone. The text is
the engine's Roboto (THIRD_PARTY_NOTICES.md); the panels, buttons and wheel are rounded boxes drawn by Slate.

![The screens, from tools/scripts/ui.txt: main menu, map picker, graphics settings; the key list, credits, pause
menu; the HUD in inspect mode with slow motion, the tool wheel, the spawn menu](images/ui-screens.jpg)

| File | What it holds |
|---|---|
| `Source/DestructGame/Public/DestructHUD.h`, `Private/DestructHUD.cpp` | the screen manager: which menu is open, pausing, input mode, notices, the tool wheel's state, what the HUD shows (`HudText`), and the hooks tests drive the UI with |
| `Private/DestructMenu.*` | `SDestructMenu`: one widget, rebuilt for each screen (main, map picker, settings, credits, pause, spawn, keys) |
| `Private/DestructHudWidgets.*` | `SDestructHudOverlay` (the HUD while playing) and `SDestructToolWheel` |
| `Private/DestructUIStyle.*` | colours, fonts, brushes and button styles |
| `Public/DestructUserSettings.h`, `Private/DestructUserSettings.cpp` | the settings: what each is, its choices, applying it, saving it |
| `Public/DestructProps.h`, `Private/DestructProps.cpp` | the props the spawn menu offers |
| `Public/DestructSpawn.h`, `Private/DestructSpawn.cpp` | `UDestructSpawner`: what the spawn menu offers, putting it where the player looks or saying why not, what the player has spawned and taking it away |
| `Public/DestructCity.h`, `Private/DestructCity.cpp` | the map registry's interface (`ListMaps`, `OpenMap`, `Get`), owned by the city-maps work (docs/maps.md); a stub with the same names until that lands |
| `Private/DestructGameMode.cpp` | the menu flow: start at the menu or in play, play a map, back to the menu, quit; the `ui` script commands |

## The flow

```
game starts ──► MAIN MENU (over a slow orbit of the test block; the world runs)
                 ├─ Play ─────────────► the city map picked last, or else the map behind the menu
                 ├─ Choose a map ─────► MAP PICKER: Test block, then every city map installed
                 │                        a card ──► plays it (the one behind the menu without loading it again)
                 ├─ Settings ─────────► SETTINGS (tabs: Graphics, Display, Controls, Keys, Tools, Simulation)
                 ├─ Credits ──────────► CREDITS
                 ├─ Report a problem ─► the F8 dialog
                 └─ Quit
playing ── Esc ──► PAUSE MENU (the world stops)
                 ├─ Resume (or Esc)
                 ├─ Settings ─────────► SETTINGS, still paused; Back returns to the pause menu
                 ├─ Report a problem
                 ├─ Back to the menu ─► opens the test block again, at the main menu
                 └─ Quit
playing ── B ────► SPAWN MENU (the world runs): a card puts it where you look; Remove last / all; B or Esc closes
playing ── F1 ───► KEYS (the world runs; from the pause menu, still paused): F1 or Esc goes back
playing ── T or middle mouse, held ──► TOOL WHEEL: point with the mouse, let go to take the tool
```

Where a map starts is decided at the game mode's first tick, after every actor's `BeginPlay` (the buildings are up
and the attract camera can frame them): at the main menu when the game starts without a script, or with `-DcMenu`;
in play when a script runs (`-DcScriptFile=`, `-DcScript=`), so tests start straight in the map as before. After a
change of map, only "Back to the menu" starts at the menu; any other map opening (a map card, a city map opened by its
loader) goes straight to play. The choice survives the change of map in a static (`GDcNextStart`), and so does a
script: it stops while the map changes and carries on from its next command on the new one.

The attract camera is a camera actor orbiting the buildings' bounds from about their roofs, once round in about two
and a half minutes. Play on the map behind the menu, untouched, just hands the view back to the player.

The pause menu pauses the world (`SetGamePaused`); the HUD and the game mode tick while paused (menus, notices and
scripts go on), and the Esc action triggers while paused. The other menus leave the world running: the main menu's
orbit shows buildings standing, and the spawn menu doesn't stop debris falling.

## Input

With a menu open the input mode is UI only: the mouse cursor shows, the menu's first button has the keyboard focus,
and Esc goes back one screen (the main menu has nothing behind it). Slate's own keys (arrows or Tab between
buttons, Enter to press) should work from that focus; only the mouse and Esc are tested. Closing the last menu returns to game-only input with the cursor hidden. The
F8 problem-report dialog keeps its own input mode while open; closing it returns to the menu it was opened from, or
to the game.

The tool wheel opens while its key is held. Mouse movement then aims the wheel instead of the view: it adds up from
the wheel's centre, held within 6 look units (about 85 mouse counts; look input is 0.07 a count, BaseInput.ini), and
within 2 (about 30 counts) of the centre it points at nothing, so letting go there keeps the tool in hand. The eight
tools sit clockwise from the top in their number order, each with its setting; letting go picks the one pointed at. 1-8
and the mouse wheel still pick tools directly. Shift and the mouse wheel change the setting of the tool in hand, Ctrl
and the wheel C4's detonator delay (docs/tools.md).

Mouse sensitivity and inverted look are applied where the look input turns the view
(`ADestructCharacter::ApplyLook`), so they act on every look the player makes and nothing else.

## The HUD

While playing (hidden under the menus, except notices):

- top left: the tool card (its number, name, setting, a line on what it is, and its status as it works: section cut, charge
  placed); under it chips for the modes that are on (time scale, structures frozen, free camera, in the crane,
  inspect); in inspect mode a panel with what the crosshair is on (building, distance, the member's role, section,
  grade, forces, utilisation, damage) and the key to the inspect colours (blue idle, green at half capacity, yellow
  at 80 %, red at capacity, magenta failed: `UtilisationLook` in `DestructBuilding.cpp`);
- top centre: notices, for four seconds (a prop spawned, settings reset);
- top right: frame time and the structural solver's cost (a setting);
- bottom: the main keys, and the version (with the update notice when a newer release is out).

## Settings

`UDestructUserSettings` is the engine's settings object (`GameUserSettingsClassName` in `Config/DefaultEngine.ini`),
so the engine loads it at start and applies the graphics settings before the first frame. Every change on the
settings screen takes effect at once and is saved to `GameUserSettings.ini` in the game's Saved folder
(`Saved/Config/<platform>/`); the slider saves when it is let go.

| Tab | Setting | What it changes |
|---|---|---|
| Graphics | Overall quality, then global illumination, reflections, shadows, view distance, effects, post-processing, textures, shading, foliage | Unreal's scalability groups (`sg.*`), Low to Cinematic |
| Display | Resolution, window mode | the window (fullscreen, borderless, windowed); resolutions are the display's own fullscreen modes and the common sizes up to the desktop's |
| Display | Upscaler / anti-aliasing | `r.AntiAliasingMethod`: TSR (upscales from the render scale), TAA, FXAA, off. It is also a project setting (DefaultEngine.ini), which outranks a game setting, so it is set as code sets it |
| Display | Render scale | the share of the output resolution rendered (100 to 33 %, `r.ScreenPercentage`), upscaled by TSR |
| Display | VSync, frame rate limit, frame and solver times | `r.VSync`, `t.MaxFPS`, the HUD's top right |
| Controls | Mouse sensitivity, invert mouse | the look rate (0.1 to 5 times Unreal's), up and down swapped |
| Keys | the key list | every action and its keys, read from the player's own input mapping; they can't be changed yet |
| Tools | Tool power | `dc.ToolPower`: tools cut at 1 to 100 times their real rate (docs/decisions.md) |
| Simulation | Debris pieces kept | the debris world's ceiling: beyond it the oldest pieces go (2500 to 20000) |
| Simulation | Debris threads | Jolt's worker threads (`dc.Debris.Threads`; auto: the CPU's threads less four, at most 16) |
| Simulation | Building motion per frame | how much building motion is simulated in one frame (1/60 to 1/15 s): a building that can't keep up runs slow rather than making frames longer (`ADestructBuilding::MaxSimPerFrame`) |

"Reset to defaults" puts every setting back. These are the simulation detail ceilings of DESIGN.md section 11 that
the game has today; ceilings for fire, fuel and vehicles join this tab as those systems arrive.

Scripted runs use the default settings and save nothing, so a player's settings never change a test or a benchmark,
and a test never changes the player's settings. `-DcUserSettings` makes a scripted run load and save as the game
does; the settings test runs that way with `-saveddirsuffix=UiTest`, which gives it a Saved folder of its own
(`Saved_UiTest/`). A script's `exec` (a console command) still outranks every setting.

## Map picker and credits

The map picker lists the test block, then every city map `ADestructCity::ListMaps()` finds (`maps/<id>.dcmap`,
docs/maps.md), with its name, area and size. A card plays it (a city map opens through `ADestructCity::OpenMap`, which brings its
own ground, light and player start); the last city map picked is what the main menu's Play starts next time (saved
with the settings), unless the game was started on a city map (`-DcMap=`), when Play plays that one.

The credits name the game and its licence, then every component in THIRD_PARTY_NOTICES.md (tools/test_game.sh checks
that each row of its table is on the screen), the engine content and font, and the art (made in code, docs/ASSETS.md).
When a city map is installed, the credits its file carries (© OpenStreetMap contributors under the ODbL, NYC Open
Data, USGS and the rest, docs/maps.md) are listed under Map data.

## Spawn menu

![The Vehicles tab; a vehicle of each kind and the tanks put down in the test block; a sedan put down on West 42nd
Street, Bryant Park; the key list (F1)](images/spawn-menu.jpg)

B opens it; four tabs, each a list of cards with real sizes, and Remove last and Remove all (`UDestructSpawner`):

- **Props**, with real dimensions and masses (`DestructProps.cpp` gives the sources): a 1 m concrete block (2400 kg),
  a precast floor slab (3 x 1.2 x 0.2 m, 1800 kg), a steel plate (2.4 x 1.2 m x 25 mm, 565 kg), a timber beam (4.8 m
  of 200 x 200 mm softwood, 81 kg) and a pallet of bricks (500 bricks, 1175 kg). A card drops the prop where the
  player looks, within 8 m, clear of what the view meets, as a loose debris piece (`ADestructDebris::AddPiece`): it
  falls, lands, piles and loads floors as debris does.
- **Vehicles** (docs/vehicles.md): the sedan, the box truck, the city bus, the gasoline tanker (its four compartments
  90 % full, 17.8 m3) and the LPG truck (propane, 80 % full).
- **Fuel** (docs/fuel.md): a vertical storage tank 6 m across and 6 m high, 80 % full (136 m3), of each liquid product
  (gasoline, diesel, Jet A, kerosene, crude oil, heptane), and pressure tanks (bullets 11 m long, 2.5 m across, on
  saddles 0.6 m high, 80 % full) of propane (LPG) and butane.
- **Ships**: the workboat in the test basin. Its card takes the player to the quay on the start's side, looking at it,
  and says what can be done to it (cut or blow holes in the hull below the waterline; they flood its compartments).
  On a city map it's greyed, with the reason: no water there.

Aircraft and People are greyed out until they arrive (DESIGN.md section 11).

A vehicle or tank goes where the player looks, up to 60 m away, on the ground there, side on to the player (a
vehicle's left, the driver's door, toward them) with its near side 1.5 m from them at least; looking at a wall puts it
in front of the wall. It doesn't go, and the notice says why, when:

- nothing is in reach ("look at the ground");
- any of its corners is over the basin ("vehicles and tanks stand on dry ground");
- the ground under its corners rises more than 0.4 m from its low side to its high side (a kerb under one side is
  fine), or 0.25 m for a tank, whose floor or saddles stand flat;
- something is in a box round it from 10 cm above the ground to its height: another vehicle, a tank, the boat, the
  crane, a city building (Unreal's collision), a building's members and slabs (a grid of lines 25 cm apart through the
  box in the debris world, which is all a building has), or over 200 kg of debris.

The notice after a vehicle says how to drive it: walk up to it and press G (within 5 m of its middle), W drives, S
brakes and then reverses, A and D steer, Space is the hand brake, G gets out. Within 5 m of a vehicle the HUD's hint
line starts with "G get in the sedan"; in one, the hint is the driving keys. The key list (F1, and Settings' Keys tab)
says the same.

Remove last takes away the last thing spawned that is still there (a prop that the debris world has since recycled,
or a tank that has burst, is skipped); Remove all takes away everything spawned. A vehicle goes with its load, and the
player is put out of it first. What a tank has spilt and what burns stay.

**City maps.** The debris world, where props, debris and the vehicles are, had only the test block's flat slab at
z = 0, while a city's streets lie metres above or below it (Bryant Park's terrain runs from 12 m below the origin to
4 m above it, Midtown's from 23 m below to 7 m above). On a city map that slab gives way to ground tiles 4 m square,
each a box fitted to the ground the city draws at its corners (traced against the city's meshes from 60 cm above the
terrain, so sidewalks and kerbs count), laid within 48 m of the player and 32 m of each vehicle as they move and
before anything is placed; past 24 000 tiles, those over 250 m from all of them go. A floor 100 m down catches what
gets past them. The test block's basin does the same with its own parts (its ground round the hole, quay walls, floor
and slipway), so what goes in sinks to the bed.

## Keys

F1 opens the key list over whatever is showing, and F1 or Esc goes back to it (from the pause menu it stays paused).
Development builds of Unreal bind F1 to F5 to view modes (F1 wireframe, F2 unlit, F3 lit, F4 detail lighting, F5
shader complexity, `DebugExecBindings` in the engine's BaseInput.ini); the character takes those five away from the
player's input when it sets up its keys.

## Testing

The `ui` script commands (listed in `DestructGameMode.h`) drive the screens as a player does and log what is on them
(`DcUI:` lines): `ui state`, `ui lines`, `ui press LABEL` (runs a button), `ui click LABEL` (a mouse click through
Slate's hit testing; needs a rendered frame), `ui key KEY` (`Shift+KEY`, `Ctrl+KEY` with that key held), `ui wheel open | aim DX DY | close`, `ui set KEY VALUE`,
`ui reset`, `ui settings`, `ui look DX DY` and `ui turned`, `ui notice TEXT`, `ui hint` (the hint line and the view
mode), `ui spawn ID` (a card's id: `prop0`-`prop4`, `sedan`, `truck`, `bus`, `tanker`, `lpgtruck`, `tank-gasoline` and
the other products, `lpgtank-propane`, `lpgtank-butane`, `boat`; a number is a prop), `ui spawnfail ID` (that it
can't, and why), `ui remove last|all`.

- `tools/scripts/ui_flow.txt` (run with `-DcMenu`): the game starts at the main menu; the map picker plays the test
  block without loading it again; Esc pauses and resumes; the wheel picks tools by direction and keeps the tool when
  let go in the middle; the HUD shows the tool, the inspect readout and the time scale; settings opened from the
  pause menu stay paused and the keys tab lists the keys; the spawn menu drops a concrete block into the debris
  world; the credits name every component; Back to the menu opens the test block at the main menu again with the
  script carrying on; Play plays.
- `tools/scripts/ui_settings_save.txt`, then `ui_settings_load.txt` in a new game: settings take effect at once
  (the engine's and the game's values are logged) and again after the restart; mouse sensitivity 2.5 turns the view
  2.5 times as far; at tool power 10 the grinder takes 7.8 % of the column's section in 3 s, ten times its 0.8 %.
- `tools/scripts/ui_spawn.txt`: F1 opens and closes the key list, and the view stays lit (no wireframe); the
  Vehicles tab's sedan stands on its four wheels where the camera looks, side on; beside it the hint says G gets in;
  G gets in, it drives off (35 m, 43 km/h in 3 s of full throttle) and G gets out; the Fuel tab's gasoline and LPG
  tanks and the two tankers hold their fuel (136 m3, 23.4 t of propane, the compartments, 6.2 t); all five vehicles
  stand; a diesel tank won't go round the tower's corner column, nor at the sky, nor onto the truck, and say so;
  Remove last takes the truck, Remove all the other six; Ships takes the player to the workboat's quay, and a car
  won't go in the basin.
- `tools/scripts/ui_spawn_city.txt` (Bryant Park): a sedan on West 42nd Street, 2.8 m below the origin, stands on the
  road (its cabin 0.45 m over it, as on the test block) and drives 33 m down it; a gasoline tank stands there; there's
  no boat.
- `tools/test_game.sh` runs them all and checks them by effect; `tools/scripts/ui.txt` takes a screenshot of every
  screen, offscreen (`tools/game.sh -DcMenu -DcScriptFile=$PWD/tools/scripts/ui.txt`).

## Not yet

- Keys can't be rebound (the list is read from the input mapping, so rebinding is a screen on top of it).
- No gamepad layout beyond Slate's own focus moves.
- The spawn menu has no aircraft or people yet, and only the one workboat (no boats to launch).
- Props are placed by the old rule (in front of what the view meets, within 8 m), not by the vehicles' and tanks':
  they don't refuse the basin or a spot inside a building.
- A tank stands level on the highest of its corners' ground: on a slope up to 0.25 m its low side stands a little
  off the ground.
