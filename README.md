# F1 Hotlap (mini_laps)

A lightweight top-down time-trial racer in C++ with SDL2. Pick a circuit, drive laps, stay inside the track limits, and chase your best lap. Your best lap on each circuit is saved, and a ghost car replays it while you drive.

The whole game is one source file (`src/main.cpp`) with SDL2 as its only dependency. It has no image, font or sound assets: the engine note, tyre squeal, kerb rumble and impacts are all synthesised as you drive.

## Features

- Three circuits (Parkland, Coastline, Harbour), each with its own saved best lap, ghost and medal times
- Ghost cars for your best lap and for the built-in autopilot, plus a full replay of your best lap
- Sector timing with purple sectors, a live delta to your best lap and an ideal-lap time
- Track limits, DRS zones, wrong-way detection and an automatic gearbox with rev lights
- Racing-line overlay, minimap, skid marks and four camera modes
- Keyboard and gamepad support (with rumble), and a settings menu saved to `settings.cfg`
- Synthesised audio: engine, tyre squeal, kerbs, impacts and timing beeps
- Headless self-test that drives every circuit with an autopilot

## Tech stack

- C++17, single source file
- SDL2 (window, rendering, input, gamepad, audio)
- CMake 3.16+ (optional; plain `g++` and helper scripts also work)

## Project structure

```
src/main.cpp      The whole game: physics, circuits, rendering, audio, menus, self-test
CMakeLists.txt    CMake build (target f1_hotlap) and the ctest self-test
run.sh            Build-if-needed and launch on Linux/macOS
run.ps1           Build-if-needed and launch on Windows (fetches portable g++ and SDL2 if missing)
```

## Requirements

- A C++17 compiler (g++, clang++ or MSVC)
- SDL2 development files (e.g. `brew install sdl2` on macOS, `sudo pacman -S sdl2` / your distro's equivalent on Linux)
- CMake 3.16 or newer if you use the CMake build

## Build & run

```sh
cmake -S . -B build
cmake --build build
./build/f1_hotlap
```

Or without CMake:

```sh
g++ -std=c++17 -O2 src/main.cpp $(pkg-config --cflags --libs sdl2) -o f1_hotlap
```

Or use the script (it builds `build/f1_hotlap` when needed, then launches it; extra arguments are passed to the game and `CXX` selects the compiler):

```sh
./run.sh
```

On Windows, `run.ps1` does the same. If `g++` is not on `PATH` it downloads a portable MinGW-w64 g++ (WinLibs) and the SDL2 MinGW development files into `tools\` (no admin rights needed), builds `build\f1_hotlap.exe` and copies the required DLLs next to it:

```powershell
powershell -ExecutionPolicy Bypass -File run.ps1
```

Self-test (runs headless: on every circuit it checks the layout, then an autopilot drives 3 laps to check lap timing, sectors, the live delta, the ghost, medals and saving):

```sh
./build/f1_hotlap --selftest   # or: ctest --test-dir build
```

## Circuits

Pick a circuit on the title screen (←/→ or click a card, then Enter), or later from the top of the settings menu (Esc). Each one keeps its own best lap and ghost, shown on its card. While you choose, a demo car laps the highlighted circuit on the racing line.

| Circuit | Character |
|---|---|
| Parkland | The original: a mix of long sweepers, a hairpin and a fast back section |
| Coastline | Fast. Long straights and high-speed sweepers, nearly flat out on the right line |
| Harbour | Tight street circuit: right-angle corners and a chicane |

### Medals

Each circuit has four medal times, set from how fast the built-in autopilot lapped it:

| Medal | Target |
|---|---|
| Bronze | within 12% of the autopilot |
| Silver | within 6% |
| Gold | within 2% |
| Platinum | 1.5% *faster* than the autopilot |

Your medal and the time for the next one show in the timing panel and on the title screen cards. Earning a new medal flashes it on screen.

## Controls

| Action | Keyboard | Gamepad |
|---|---|---|
| Throttle | W / ↑ | RT |
| Brake / reverse | S / ↓ | LT |
| Steer | A D / ← → | Left stick |
| Handbrake (drift) | Space | A |
| DRS (hold in a DRS zone) | E | RB |
| Restart lap (back behind the line, timer cleared) | R / Enter | B / Start |
| Cycle camera mode | C | Y |
| Settings menu | Esc | Back |
| Cycle ghost: off / best lap / AI / both | G | |
| Toggle racing line | L | |
| Watch your best lap | V | |
| Pause | P | |
| Fullscreen | F11 | |

## Settings

Press **Esc** to open the settings menu; the game pauses while it's open. With the mouse, click `<` / `>` or scroll to change numbers, and click a row to toggle it. With the keyboard, use ↑/↓ to choose, ←/→ to change, and Enter to toggle. Changes are saved straight away to `settings.cfg` next to the executable.

| Setting | Range | What it does |
|---|---|---|
| Track | Parkland / Coastline / Harbour | Switching starts a fresh session on that circuit |
| Steering sensitivity | 50–150% | How far the wheels turn at full lock. Lower is calmer, higher is twitchier |
| Steering speed | 50–200% | How fast the wheel moves when you press or release a key |
| Gamepad deadzone | 0–30% | How much stick movement is ignored around the centre |
| Gamepad vibration | on/off | Rumble on kerbs, grass, slides and wall hits |
| Camera mode | Follow / Chase / Locked / Helicopter | See below (also cycles with C) |
| Camera zoom | 60–150% | Lower shows more of the track |
| Camera look-ahead | 0–150% | How far the camera leads the car in the direction you're going |
| Zoom out with speed | on/off | Pulls the camera back at high speed |
| Speed units | km/h / mph | |
| Sound volume | 0–100% | 0 turns the sound off |
| Racing line | on/off | Shows the fastest line ahead (also L). Green: accelerate, yellow: at the grip limit, red: brake |
| Ghost car | Off / Best lap / AI / Best + AI | Blue is your best lap; gold is the autopilot's lap (just quicker than gold-medal pace) |
| Minimap, skid marks | on/off | |
| Fullscreen, VSync | on/off | |
| Reset best lap | | Click or press Enter twice to wipe your record and ghost |

The menu also has Watch best lap, Resume and Quit.

### Replay

Press **V** (or pick *Watch best lap* in the menu) to watch your best lap on the current circuit, with sound, gear changes and sector times. It loops until you leave. Space pauses, ←/→ jump 3 seconds, C changes the camera, L shows the racing line, and Esc, R or V go back to driving. On a gamepad: A pauses, the D-pad seeks, and B leaves.

### Camera modes

- **Follow:** the default. North stays up, and the camera leads the car in the direction it's moving.
- **Chase:** the view rotates so your car always points up the screen, sitting low with the road ahead visible. This feels most like driving.
- **Locked:** the car stays fixed in the centre of the screen. There's no look-ahead and no zoom with speed.
- **Helicopter:** a high, wide view that shows the corners well in advance.

Camera zoom applies in every mode. Look-ahead and zoom out with speed apply where they make sense.

## HUD

The dash at the bottom shows speed, gear and throttle/brake bars. The 15 rev lights fill green, red, then blue as the revs rise, and flash blue at the shift point. The gearbox is automatic. The DRS light under the gear is dim outside a zone, outlined when DRS is available, and green when it's open.

## Rules

- You start on an out lap. Timing begins when you cross the chequered line.
- **Track limits:** kerbs count as track. If the car goes fully past the kerb, the lap is marked **INVALID** and doesn't count toward your record. Grass slows you down, and tyre walls stop you.
- Press R at any time to abandon the lap and start a fresh one from behind the line. A **WRONG WAY** warning flashes if you're heading backwards round the lap, and reversing over the line abandons the lap (cross it forwards again to start a new one).
- Each lap is split into 3 sectors (yellow lines). The sector deltas compare against your best lap: green is faster, red is slower. A sector time turns **purple** when it's the fastest you've ever driven that sector.
- A beep marks each sector and the line: one low beep if you were slower than your best lap there, two if faster, three rising notes for a purple sector, and a little fanfare for a new best lap.
- Once you have a best lap, the **DELTA** box at the top shows the live gap to it at your current spot on track (green means you're ahead).
- **IDEAL** is your theoretical best: the sum of your best-ever sectors.
- **DRS:** each circuit has DRS zones on its longest straights, marked by a dashed line with DRS painted on the track and shown green on the minimap. Hold E (RB) in a zone to open the rear wing for less drag and more top speed. It shuts as soon as you brake or the zone ends.
- Your best valid lap, its ghost and your best sectors are saved next to the executable, one file per circuit (`best_lap.dat` for Parkland, `best_lap_coastline.dat`, `best_lap_harbour.dat`). Reset the current circuit's record from the settings menu, or delete the file.

## Files written at runtime

All of these live next to the executable and are ignored by git:

- `settings.cfg`: settings from the menu
- `best_lap.dat`, `best_lap_coastline.dat`, `best_lap_harbour.dat`: best lap, ghost and best sectors per circuit

## Author

Developed by Adnan Waasi.
