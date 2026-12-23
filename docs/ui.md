# The game's screens: menus, HUD, settings

Everything on screen is Slate built in C++: no widget assets, so the repository builds from code alone. The text is
the engine's Roboto (THIRD_PARTY_NOTICES.md); the panels, buttons and wheel are rounded boxes drawn by Slate.

![The screens, from tools/scripts/ui.txt: main menu, map picker, graphics settings; the key list, credits, pause
menu; the HUD in inspect mode with slow motion, the tool wheel, the spawn menu](images/ui-screens.jpg)

| File | What it holds |
|---|---|
| `Source/DestructGame/Public/DestructHUD.h`, `Private/DestructHUD.cpp` | the screen manager: which menu is open, pausing, input mode, notices, the tool wheel's state, what the HUD shows (`HudText`), and the hooks tests drive the UI with |
| `Private/DestructMenu.*` | `SDestructMenu`: one widget, rebuilt for each screen (main, map picker, settings, credits, pause, spawn) |
| `Private/DestructHudWidgets.*` | `SDestructHudOverlay` (the HUD while playing) and `SDestructToolWheel` |
| `Private/DestructUIStyle.*` | colours, fonts, brushes and button styles |
| `Public/DestructUserSettings.h`, `Private/DestructUserSettings.cpp` | the settings: what each is, its choices, applying it, saving it |
| `Public/DestructProps.h`, `Private/DestructProps.cpp` | the props the spawn menu offers |
| `Public/DestructCity.h`, `Private/DestructCity.cpp` | the map registry's interface (`ListMaps`, `OpenMap`, `Get`), owned by the city-maps work (docs/maps.md); a stub with the same names until that lands |
| `Private/DestructGameMode.cpp` | the menu flow: start at the menu or in play, play a map, back to the menu, quit; spawning a prop; the `ui` script commands |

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
playing ── B ────► SPAWN MENU (the world runs): a prop card drops it where you look; B or Esc closes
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

Props, with real dimensions and masses (`DestructProps.cpp` gives the sources): a 1 m concrete block (2400 kg), a
precast floor slab (3 x 1.2 x 0.2 m, 1800 kg), a steel plate (2.4 x 1.2 m x 25 mm, 565 kg), a timber beam
(4.8 m of 200 x 200 mm softwood, 81 kg) and a pallet of bricks (500 bricks, 1175 kg). A card drops the prop where the
player looks, within 8 m, clear of what the view meets, as a loose debris piece (`ADestructDebris::AddPiece`): it
falls, lands, piles and loads floors as debris does. The tabs for vehicles, ships, aircraft and people are there,
greyed out, until those arrive (DESIGN.md section 11).

## Testing

The `ui` script commands (listed in `DestructGameMode.h`) drive the screens as a player does and log what is on them
(`DcUI:` lines): `ui state`, `ui lines`, `ui press LABEL` (runs a button), `ui click LABEL` (a mouse click through
Slate's hit testing; needs a rendered frame), `ui key KEY` (`Shift+KEY`, `Ctrl+KEY` with that key held), `ui wheel open | aim DX DY | close`, `ui set KEY VALUE`,
`ui reset`, `ui settings`, `ui look DX DY` and `ui turned`, `ui notice TEXT`, `ui spawn N`.

- `tools/scripts/ui_flow.txt` (run with `-DcMenu`): the game starts at the main menu; the map picker plays the test
  block without loading it again; Esc pauses and resumes; the wheel picks tools by direction and keeps the tool when
  let go in the middle; the HUD shows the tool, the inspect readout and the time scale; settings opened from the
  pause menu stay paused and the keys tab lists the keys; the spawn menu drops a concrete block into the debris
  world; the credits name every component; Back to the menu opens the test block at the main menu again with the
  script carrying on; Play plays.
- `tools/scripts/ui_settings_save.txt`, then `ui_settings_load.txt` in a new game: settings take effect at once
  (the engine's and the game's values are logged) and again after the restart; mouse sensitivity 2.5 turns the view
  2.5 times as far; at tool power 10 the grinder takes 7.8 % of the column's section in 3 s, ten times its 0.8 %.
- `tools/test_game.sh` runs all three and checks them by effect; `tools/scripts/ui.txt` takes a screenshot of every
  screen, offscreen (`tools/game.sh -DcMenu -DcScriptFile=$PWD/tools/scripts/ui.txt`).

## Not yet

- Keys can't be rebound (the list is read from the input mapping, so rebinding is a screen on top of it).
- No gamepad layout beyond Slate's own focus moves.
- The spawn menu has props only; vehicles, ships and the rest come with their streams.
