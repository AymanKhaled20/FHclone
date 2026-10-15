# DriveSim

A private, non-commercial open-world driving game in **Unreal Engine 5.8**, in the spirit of Forza Horizon. Physics, speed and crashes are validated against real published test data. The hero car is a Porsche 911 Carrera (992), and the city is built from Epic's City Sample.

The full plan is [`Plans/MASTERPLAN.md`](Plans/MASTERPLAN.md), with one implementation plan per phase in [`Plans/PhasePlans/`](Plans/PhasePlans/).

## Build
Requirements are in [`Docs/Toolchain.md`](Docs/Toolchain.md).

```powershell
.\Tools\build.ps1        # compile the editor target
.\Tools\run_tests.ps1    # build and run every automated test
```

## Git workflow
- `main` is always buildable and tested.
- **Every branch is cut from an up-to-date `main`. Never branch from a branch.**
- **One feature per branch**: `feat/<area>-<feature>`, or `fix/<thing>` for fixes.
- Lifecycle: `git switch main` → `git switch -c feat/...` → implement → compile → tests → play-test checklist plus evidence → **owner approves** → `git merge --no-ff` into `main` → delete the branch.
- Binary assets go through Git LFS (see `.gitattributes`).

## Editor work
All editor changes are made by Python scripts in `Tools/Editor/`, run headless. Every scene change is a reviewable, idempotent script.

## Owner-only steps
Signing in to Epic, Fab or asset stores, accepting licences, and buying assets are done by the owner, never automated.
