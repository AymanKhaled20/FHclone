# DriveSim

A private, non-commercial open-world driving game in **Unreal Engine 5.8**, in the spirit of Forza Horizon. Physics, speed and crashes are validated against real published test data. The hero car is a Porsche 911 Carrera (992), and the city is built from Epic's City Sample.

The full plan is [`Plans/MASTERPLAN.md`](Plans/MASTERPLAN.md), with one implementation plan per phase in [`Plans/PhasePlans/`](Plans/PhasePlans/).

## What works today (MVP, December 2026)
You can drive the 911 around a proving ground: a 3 km straight, a skidpad (half of it wet), a bump lane, kerbs, a 20 % hill, a jump ramp and a banked 400 m oval. Under the hood:
- **Custom vehicle physics** in its own pure C++ module, stepped at 500 Hz. Magic Formula tyres with temperature, wear, pressure and road surfaces; a turbocharged flat-six with an 8-speed PDK, clutches, differential and compliant half-shafts; per-axle suspension with anti-roll bars and wheels that have their own mass; hydraulic brakes whose pads fade when hot; drag, axle lift and the 992's active spoiler.
- **Driver aids that work like the real ones**: ABS and traction control read only what a car's sensors can know, and act through a modelled 4-channel brake modulator and the engine's ignition.
- **Validated against published data**: 0–100 km/h in 3.9 s (Porsche quotes 4.1), the quarter mile, gear top speeds, the WLTP fuel figure, the EPA coastdown drag, the skidpad's 1.10 g and more. 145 automated tests check it, and each subsystem has a report card in [`Docs/Physics/`](Docs/Physics/). Rows that don't match their target are marked open there, with the reason.
- **Placeholders, made in this repo** so nothing carries a third-party licence: a 911-shaped body generated from the car's real dimensions, and an engine sound synthesised from a flat-six's firing pulses.

Not built yet: crash damage, the cockpit, force feedback, weather, the open-world city, and the real car model and recorded audio. The plan covers them all.

```powershell
.\Tools\build.ps1
.\Tools\play.ps1         # opens the proving ground in a window; .\Tools\play.ps1 -Stop closes it
```

| | Keyboard | Gamepad |
|---|---|---|
| Throttle / brake | W / S (or arrows) | right / left trigger |
| Steer | A / D | left stick |
| Reverse | hold brake when stopped | hold left trigger when stopped |
| Handbrake | Space | A |
| Paddles: up / down | E / Q | right / left bumper |
| Automatic / paddles | M | |
| Camera | `ds.cam 0-3` in the console | Y |

ABS and traction control are on. The H-pattern gearbox with a clutch is `ds.gearbox 2` in the console (1–8, 0, R and Left Shift).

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
