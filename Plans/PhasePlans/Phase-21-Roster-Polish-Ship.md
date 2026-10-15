# Phase 21: Roster, polish & shipping

**Status:** ⏳ · **Depends on:** Phase 20 · **Unlocks:** v1.0

## Goal
Expand to **4–6 real cars**, each with its own reference sheet and green validation report card. Then:
- A car dealership.
- Onboarding for new players.
- A stability and memory bug bash.
- A packaged **Win64 Shipping** build tagged on `main`.

## 🧑 Your steps in this phase
- Pick the cars (suggested below) and **buy** the models and sound libraries from my shortlists (same process as Phases 11 and 13).

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 21.1 | `feat/cars-add-<car>` (one branch **per car**) | Reference sheet → data → model import → audio → validation | L each |
| 21.2 | `feat/game-dealership` | Dealership UI and car purchasing | M |
| 21.3 | `feat/polish-onboarding` | First-drive tutorial and assist recommendation | M |
| 21.4 | `feat/polish-bugbash` | Soak tests, crash fixes, memory leaks | L |
| 21.5 | `feat/release-packaging` | Shipping build, PSO cache, crash reporter, version tag | M |

> One branch per car keeps "one feature per branch". `feat/cars-roster-expansion` from the approved plan becomes several `feat/cars-add-*` branches.

---

## 21.1 `feat/cars-add-<car>` (repeated per car)
**Suggested roster** (covers each drivetrain layout, so the physics gets exercised):
| Car | Layout | Why |
|---|---|---|
| VW Golf GTI (Mk8) | FWD, front LSD | lots of public test data; torque steer and lift-off behaviour |
| Ford Mustang GT (S650) | FR, V8, manual | heavy, high torque, H-pattern manual showcase |
| Porsche 911 Turbo S (992) or Audi R8 | AWD supercar | AWD coupling, aero, high speed |
| Toyota Land Cruiser (J300) or GR Yaris | 4×4 / AWD rally | off-road surfaces, high CoG, rollover physics |
| Mazda MX-5 (ND) | FR lightweight | low grip, playful, easy to validate |

**Per-car checklist (the same pipeline as the 911):**
1. `Docs/Reference/<car>.md` and `Data/Vehicles/<car>.json`: cited data (Phase 2.3 process), including EPA road-load coefficients, magazine tests, WLTP and NHTSA/Euro NCAP crash data.
2. Tyre `.tir` files per fitment (Phase 3), drivetrain type (Phase 4: FWD, AWD coupling), suspension type curves (Phase 5), aero (Phase 6), aids configuration (Phase 7), crash zone curves (Phase 8).
3. Model shortlist, **you buy**, `import_car.py` (Phase 11) with the dimension check at ±1 %.
4. Cockpit systems mapping (Phase 12; differences such as a manual handbrake, a traditional cluster, or no rear-axle steer).
5. Audio shortlist, **you buy**, the pipeline (Phase 13).
6. **The Phase 7 validation suite (all 17 rows) is green for that car**, plus the Phase 8 crash card.
7. Added to the dealership and the save.

## 21.2 `feat/game-dealership`
Showroom (15.6): browse cars with the turntable, specs (the cited data!), test drive (temporary spawn on the proving ground), buy with credits (prices plausible relative to real MSRP, scaled to the economy), and delivery to the home garage.

## 21.3 `feat/polish-onboarding`
- First launch: a short **guided drive** (the 911 from the festival hub to the home garage) teaching the cockpit basics, the HUD and the satnav.
- A 2-minute **skill test** (proving-ground slalom, braking and skidpad) that recommends an assist preset (Phase 7.6) and gamepad steering assist level, which you can change later.
- Contextual tips (first fuel warning, first damage, first time on foot).

## 21.4 `feat/polish-bugbash`
- **Soak tests:** a 4-hour automated free-roam with robot drivers plus traffic (memory growth < 5 %, no crashes); 100 consecutive races; 500 enter/exit cycles; 200 save/load cycles.
- **Crash reporting:** the UE crash reporter is configured to write locally (no remote upload unless you ask), and symbols are kept with the build.
- Fix list triage: blocker / major / minor, tracked in `Docs/BugList.md` (or GitHub Issues if we add a remote).
- Final Phase 17 benchmark with everything on.

## 21.5 `feat/release-packaging`
- `Tools/release.ps1`: `RunUAT BuildCookRun -project=… -platform=Win64 -clientconfig=Shipping -cook -stage -pak -iostore -archive`, plus a **PSO cache** bundle (from 17.5 recordings) and **pak chunking** (base, city, countryside, cars) for faster patching.
- Version: `Config/DefaultGame.ini` ProjectVersion **1.0.0**; git tag `v1.0.0` on `main`; release notes generated from merge commits since the last tag (`Tools/release_notes.py`).
- Install folder layout and a launch test on a clean Windows user account.
- **Licence bundle:** `Docs/Assets/sources.md` and `Docs/Audio/sources.md` are checked complete (private, non-commercial use confirmed for every asset).

## Your play-test checklist
1. Drive each new car on the proving ground. Do they feel distinct, and does each report card pass?
2. Buy a car at the dealership.
3. Do a fresh-install first-launch flow with onboarding.
4. Play a long session on the packaged build.

## Exit criteria
- [ ] Every car's report cards green.
- [ ] Soak tests green, benchmark target met.
- [ ] `v1.0.0` tagged on `main`, and the packaged build runs on a clean account.
