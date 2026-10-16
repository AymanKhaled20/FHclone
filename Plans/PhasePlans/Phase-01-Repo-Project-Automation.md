# Phase 1: Repo, project & editor automation

**Status:** ✅ Done (2026-10-16) · **Depends on:** Phase 0 · **Unlocks:** every other phase

## Goal
A clean git repo holding a three-module UE 5.8 C++ project, a headless editor scripting system (so Claude can do all editor work), and a one-command test runner.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 1.0 | `main` (initial commit) | gitignore, LFS, README, Plans | S |
| 1.1 | `feat/project-scaffold` | .uproject, modules, plugins, config | M |
| 1.2 | `feat/editor-automation` | `ds_editor.py`, script runner, first scripted map | M |
| 1.3 | `feat/test-harness` | Automation specs, unit-test framework, `run_tests.ps1` | M |

---

## 1.0 Initial commit on `main`
**Files**
- `.gitignore`: UE standard (`Binaries/ Intermediate/ Saved/ DerivedDataCache/ .vs/ *.sln`, except the `Plugins/*/Binaries` we choose to keep). `__pycache__/`, `Tools/**/out/`.
- `.gitattributes`: LFS for `*.uasset *.umap *.fbx *.obj *.glb *.wav *.ogg *.flac *.png *.jpg *.tga *.exr *.hdr *.psd *.tir *.bin`. Text normalisation for `*.cpp *.h *.py *.ini *.json *.md`.
- `README.md`: what the project is, how to build, the git workflow (copied from the MASTERPLAN), and the 🧑 steps.
- `Plans/MASTERPLAN.md` and `Plans/PhasePlans/*`, moved in from the session folder.
- `Docs/Toolchain.md`: versions from Phase 0.

**Steps**
1. `git init -b main`, then `git lfs install --local`.
2. Commit with the message `chore: initial repo, LFS rules, plans`.

## 1.1 `feat/project-scaffold`
**Files**
- `DriveSim.uproject` (EngineAssociation 5.8) with modules:
  - `DriveSim` (Runtime, Default)
  - `DriveSimPhysics` (Runtime, **PreDefault**, so it loads first)
  - `DriveSimEditor` (Editor)
  - `DriveSimTests` (DeveloperTool)
- Plugins: `ChaosVehiclesPlugin` (reference only), `Metasound`, `PCG`, `PythonScriptPlugin`, `EditorScriptingUtilities`, `GeometryScripting`, `ChaosCaching`, `GeometryCollectionPlugin`, `Niagara`, `EnhancedInput`, `GameInputWindows` (replaces `RawInput`, deprecated in 5.8), `CommonUI`, `ModelingToolsEditorMode`, `MassGameplay`, `MassAI` (for City Sample later), `GameplayCameras`, `AnimationWarping`, `MotionWarping`, `PoseSearch` (for Motion Matching later).
- `Source/DriveSim.Target.cs`, `DriveSimEditor.Target.cs` (IncludeOrderVersion Latest, BuildSettingsVersion Latest).
- `Source/DriveSimPhysics/DriveSimPhysics.Build.cs`: depends only on `Core`, `CoreUObject`, `Engine`, `PhysicsCore`, `Chaos`. The pure-math folder `Public/Sim/` must **not** include Engine headers (a header-check test enforces this).
- `Source/DriveSimPhysics/Public/Sim/DSUnits.h`: cm↔m, rad↔deg, km/h↔m/s, rpm↔rad/s conversions, all `constexpr`.
- `Source/DriveSim/`: empty `ADSGameMode`, `ADSPlayerController`.
- `Config/DefaultEngine.ini`:
  - Physics: `bTickPhysicsAsync=True`, `AsyncFixedTimeStepSize=0.002`, `bSubstepping=False`.
  - Rendering: Lumen GI and reflections on, Nanite on, TSR, Virtual Shadow Maps.
  - `r.RayTracing=False` (the 1660 Ti has no hardware RT).
  - Default map `/Game/DriveSim/Maps/Sandbox`.
- `Config/DefaultGame.ini`: project name and version 0.1.0.
- `Tools/build.ps1`: `Build.bat DriveSimEditor Win64 Development -Project=… -WaitMutex`, which fails on warnings coming from `Source/`.

**Steps**
1. Generate the project files: `UnrealVersionSelector /projectfiles` or `GenerateProjectFiles.bat -project=…`.
2. `Tools/build.ps1` compiles cleanly.
3. Launch the editor headless once (`UnrealEditor-Cmd DriveSim.uproject -run=pythonscript -script="print('ok')"`) to confirm the plugins load.

**Done when** a clean build plus the headless launch both succeed.
**Your checklist:** open `DriveSim.uproject` in the editor and confirm it opens with no "missing module" prompts.

**As built (2026-10-15):**
- `DriveSimTests` is added to the `.uproject` in 1.3, alongside its source, so this branch holds only the scaffold.
- The default map setting moves to 1.2, where `Maps/Sandbox` is created (setting it now would point at a missing map).
- Rendering targets DX12 SM6 (Nanite and Virtual Shadow Maps need it; the 1660 Ti supports it).

## 1.2 `feat/editor-automation`
**Files**
- `Tools/Editor/ds_editor.py`, a helper library wrapping `unreal`:
  - `load_or_create_level(path)`, `save_all()`
  - `spawn(actor_class, location_m, rotation_deg, label, folder)`, which takes metres and converts internally
  - `find_actor(label)`, `set_props(obj, **props)`, `delete_by_folder(folder)` (so scripts are **idempotent**: each script owns an outliner folder and rebuilds it)
  - `import_asset(src, dest_path, options)` for FBX, GLB, WAV, PNG and EXR, with preset options per type
  - `create_material_instance(parent, path, params)`, `create_data_asset(cls, path, json)`
  - `build_lighting_and_hlods()`, `capture_screenshot(camera_label, out_png, res)`
- `Tools/Editor/run_editor_script.ps1 -Script <path> [-Map <map>]`, which runs `UnrealEditor-Cmd … -run=pythonscript -script=… -unattended -nop4 -nosplash -NullRHI` (NullRHI is dropped for screenshot scripts). It returns a non-zero exit code on a Python exception.
- `Tools/Editor/scripts/sandbox_map.py`: builds `Maps/Sandbox`, a 1 km flat plane, SkyAtmosphere, directional light, SkyLight, a PlayerStart and a test cube grid. This is the first real scripted level and proves the pipeline.
- `Docs/EditorAutomation.md`: how to write a script, plus the idempotency rules.

**Done when** running `sandbox_map.py` twice gives an identical level (no duplicates), and a screenshot script produces a PNG.
**Your checklist:** open Sandbox, check it looks right and press Play (you'll get a default spectator pawn).

**As built (2026-10-15):**
- `build_lighting_and_hlods()` is deferred to Phase 14: Lumen needs no light baking, and HLODs only apply to World Partition maps.
- Added `scripts/dump_level.py` (actor manifest for the idempotency check) and `scripts/screenshot.py`.
- The default map is set to Sandbox here (moved from 1.1).

## 1.3 `feat/test-harness`
**Files**
- `Source/DriveSimTests/`: an Automation Spec base `FDSSpec` plus helpers `SpawnTestWorld()` and `TickWorldFixed(seconds, dt)`.
- `Source/DriveSimTests/Private/Unit/`: pure-math unit tests for `DriveSimPhysics` using `IMPLEMENT_SIMPLE_AUTOMATION_TEST` with the filter `DriveSim.Unit.*`. They are fast and need no world.
- `Source/DriveSimTests/Private/Smoke/SmokeSpec.cpp`: loads Sandbox, checks a PlayerStart exists, and ticks 120 frames.
- `Tools/run_tests.ps1 [-Filter DriveSim]`:
  1. Builds.
  2. Runs `UnrealEditor-Cmd DriveSim.uproject -ExecCmds="Automation RunTests DriveSim; Quit" -unattended -nullrhi -ReportExportPath=Saved/TestReport`.
  3. Parses `index.json` and prints a pass/fail table.
  4. Exits non-zero on failure.
- `Tools/Analysis/report_card.py`: a stub that reads a JSON of `{test, target, result, tolerance}` rows and writes Markdown plus PNG. Physics phases fill it in.
- **Header-purity test**: a Python script greps `Source/DriveSimPhysics/Public/Sim/**` for `#include "Engine/` or `UObject` and fails if found.

**Done when** `run_tests.ps1` runs the smoke and one sample unit test, both green, and a deliberately failing test makes the script exit non-zero (checked locally, not committed).

**As built (2026-10-16):**
- Smoke tests: the Sandbox map loads with exactly one PlayerStart, and a fresh test world ticks 120 fixed frames (2 s of game time). Ticking the Sandbox map itself waits for the first physics test in Phase 2.
- `run_tests.ps1` also runs the header-purity check first. The failure path was checked with a deliberately failing test (exit 1, message shown) and a probe engine include in `Public/Sim` (purity exit 1); both probes were removed.
- `build.ps1` now discards UBT's cached makefile when the source file list changes: without this, the first build after adding or deleting a file skipped it or failed.
- Tools use `py -3`: `python` on this machine is the Microsoft Store placeholder.

## Exit criteria
- [x] All merges are done on `main` (initial commit, scaffold, editor automation, test harness, plus two small fixes).
- [x] A fresh clone, `build.ps1` and `run_tests.ps1` all succeed (checked 2026-10-16; the LFS map restored correctly).
- [x] MASTERPLAN status for Phase 1 set to ✅.
