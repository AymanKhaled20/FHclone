# Testing

```powershell
.\Tools\run_tests.ps1                    # purity check + build + every DriveSim test
.\Tools\run_tests.ps1 -Filter DriveSim.Unit
.\Tools\run_tests.ps1 -NoBuild           # skip the build
.\Tools\run_tests.ps1 -PreCmds "ds.robot.record 1"   # console commands before the tests (here: record robot telemetry)
```
The runner prints a pass/fail table and exits non-zero on any failure, or if no tests matched. Logs: `Saved/Logs/run_tests.log`; raw results: `Saved/TestReport/index.json`.

## What runs
| Step | What it checks |
|---|---|
| Header purity (`Tools/check_header_purity.py`) | `Source/DriveSimPhysics/Public/Sim/` has no engine includes, `CoreMinimal.h`, reflection macros or `UObject` |
| Build (`Tools/build.ps1`) | The editor target compiles, with no warnings from `Source/` |
| `DriveSim.Unit.*` | Pure-math tests (no world), fast; includes the vehicle parameter sanity check |
| `DriveSim.Smoke.*` | Map loading (Sandbox, ProvingGround) and world ticking |
| `DriveSim.Sim.*` | Vehicle simulation in a headless world: rest, free roll, determinism, frame-rate independence, telemetry recording, the hero car's data asset matching its cited values, and every robot manoeuvre (`DriveSim.Sim.Robot.*`, see `Docs/Physics/03-proving-ground.md`) |
| Python (`Tools/Analysis/tests`) | The Magic Formula reference model and tyre files being up to date; telemetry file I/O, CSV round trip, reference compare, plotting; vehicle JSON validation, unit conversions, and the reference sheet being up to date; proving-ground geometry and the manoeuvre files being up to date |

## Writing tests
- Tests live in `Source/DriveSimTests/Private/`: `Unit/` for math, `Smoke/` for worlds and maps.
- Name them `DriveSim.<Group>.<Name>` so the filters pick them up.
- `DSTestHelpers.h` has `NearlyEqual`, `WithinPercent`, and `FTestWorld` / `SpawnTestWorld()`: a throwaway game world with `Tick(dt)` and `TickFixed(seconds, dt)`.
  - The world begins play and simulates physics.
  - Each tick advances `GFrameCounter` and pumps game-thread tasks, as the engine loop does.
  - Destroying the world calls EndPlay first.
  - Always tick through these helpers, not `UWorld::Tick` directly: with a direct call, actors and physics tick only on the first frame.
- Simple tests use `IMPLEMENT_SIMPLE_AUTOMATION_TEST`; grouped ones use `BEGIN_DEFINE_SPEC` (see `Smoke/SmokeSpec.cpp`).

## Report cards
`Tools/Analysis/report_card.py rows.json --out Saved/ReportCards/<name>` turns `{test, target, result, tolerance | tolerance_pct, unit, source}` rows into a Markdown table plus a PNG, and exits 1 if any row is outside tolerance. The physics phases fill the rows from telemetry; Phase 7 runs the full suite. With `--run <file.dstl|latest> --reference <checks.yaml>`, the rows are computed from a telemetry recording instead (see `Docs/Physics/02-telemetry.md`).

## Known build quirk
UBT's cached makefile can miss a source file added or removed just before a build. `build.ps1` tracks the file list and discards the cached makefile when it changes, so the first build after adding or deleting a file is correct.

## Vehicle reference data
After editing `Data/Vehicles/<car>.json`:
```powershell
py -3 Tools\Analysis\validate_vehicle.py --sim --markdown Docs\Reference\911-carrera-992-2.md
.\Tools\Editor\run_editor_script.ps1 -Script Tools\Editor\scripts\import_vehicle_json.py
```
The first validates the file and regenerates the sheet's tables; the second rebuilds the data asset. `DriveSim.Sim.VehicleDefinition` fails if the asset is stale or missing.

## Tyre data
After editing a `.tir` in `Data/Tyres/`, or the car's tyre sizes:
```powershell
py -3 Tools\Analysis\derive_tyres.py                 # rewrite the hero car's per-axle .tir files
py -3 Tools\Analysis\magic_formula.py --reference    # rewrite Data/Tyres/reference/*.csv
.\Tools\Editor\run_editor_script.ps1 -Script Tools\Editor\scripts\import_vehicle_json.py
```
The Python tests fail on stale derived files or reference points; `DriveSim.Sim.VehicleDefinition` fails if the asset's copy of the tyre text is stale. `magic_formula.py --plot out.png --tir <file>` draws the Fx, Fy and friction-ellipse curves.

## Proving ground
After editing `Data/ProvingGround/layout.json`, regenerate the manoeuvres (`py -3 Tools\Tests\make_manoeuvres.py`) and rebuild the map (`proving_ground.py`). The full steps are in `Docs/Physics/03-proving-ground.md`. A failed `DriveSim.Sim.Robot.*` test logs a lateral-error trace (time, lateral error, steer, throttle, top speed) every 0.5 s.

## Controls (stand-in until Phase 9)
| Action | Keyboard | Gamepad (Xbox layout) |
|---|---|---|
| Steer | A / D or arrows | Left stick |
| Throttle | W / Up | Right trigger |
| Brake, and reverse from a stop | S / Down | Left trigger |
| Handbrake | Space | A |
| Next camera (`ds.cam`) | | Y |

The stick has a 10 % deadzone, a 1.6 response curve and speed-sensitive steering: full stick gives half lock at 160 km/h, and never less than 25 %. The values live in `Source/DriveSim/Public/Vehicle/DSPadMapping.h`. Any XInput controller works; a PlayStation pad needs Steam Input or DS4Windows.

## Play-tests
Launch the game windowed, and close it, with `Tools/play.ps1`:
```powershell
.\Tools\play.ps1 -Exec "ds.cam 1,ds.debug.forces 1,ds.robot bump_track kerb_run"
.\Tools\play.ps1 -Stop
```
- **Closing:** `-Stop` closes the window the way clicking X does. A forced kill tears down the GPU device abruptly, which can make a second display blink.
- **Frame cap:** the game and editor are capped at 60 fps (`t.MaxFPS=60` in `Config/DefaultEngine.ini`), and render at a trickle when the window is not in focus (`t.IdleWhenNotForeground`, set at startup in `Source/DriveSim/Private/DriveSimModule.cpp` because the engine refuses cheat CVars from ini files).
- **Quality:** play-tests default to Medium (`Config/DefaultGameUserSettings.ini`). At Epic, the GTX 1660 Ti runs at about 97 % and its 120 W limit even at 60 fps, which starves the Windows desktop: the mouse skips and a second display blinks. The cap alone does not prevent this. Phase 17 tunes the real presets.
