# DriveSim: Master Plan

> This is the single source of truth for the project. Every phase has its own implementation plan in [`PhasePlans/`](PhasePlans/). We work from those files. When a decision changes, update this file and the affected phase plan **in the same branch** as the change.

---

## 1. Vision
A realistic open-world driving game in the spirit of Forza Horizon, built in **Unreal Engine 5.9**:
- **Physics that matches reality**: handling, speed, fuel use and crashes, each checked against cited real-world test data.
- **Photoreal graphics** within what a GTX 1660 Ti can render.
- **Authentic sound** from licensed recordings of the real cars.
- A **fully working modern cockpit**: mirrors, indicators, hazards, lights, wipers, cluster, infotainment and assists.
- An open world with the **full City Sample city** and a procedural countryside around it, explorable **by car and on foot**.
- A **clean game**: optimised so it runs smoothly on this PC, with no hitches or streaming pop-in.

## 2. Locked decisions
| Topic | Decision |
|---|---|
| Engine | Unreal Engine 5.9, C++ plus editor Python. |
| Vehicle physics | **Custom model** in the `DriveSimPhysics` module. Chaos is used only for the chassis rigid body and collisions. Pacejka MF tyres, full powertrain, suspension geometry, aero, fuel. |
| Physics rate | Async Physics Tick at 500 Hz, with internal ×4 substeps (2 kHz) for stiff subsystems. Deterministic. |
| Crash model | **Hybrid**: zone-based, energy-calibrated deformation (lattice WPO); detachable parts on Chaos constraints; mechanical damage that can seize or blow the engine. Calibrated to NHTSA NCAP data. |
| Hero car | **Porsche 911 Carrera (992)**, a real licensed model with a full interior. |
| Assets | Real brands are fine (private, closed-source project). **Paid or licensed first** when the licence allows private non-commercial use; free as a fallback. Every asset is logged in `Docs/Assets/sources.md`. |
| City | The **full City Sample Big City** (in your Fab library), migrated into DriveSim and optimised for this PC (cooked, compressed, streamed). |
| On foot | Third-person character with Motion Matching (Game Animation Sample) and a MetaHuman or crowd character. Enter and exit cars, ragdoll. |
| Who does what | **Claude does all the work, including the editor work** (headless editor Python scripts). **You** sign in, buy and accept licences, click launcher buttons, play-test and approve. |

## 3. Constraints
- **Hardware**: GTX 1660 Ti (6 GB, no hardware RT), 16 GB RAM, 404 GB free on C:.
  - **The GPU is the limit, not the CPU or RAM.** Cooked open-world games (Spider-Man 2 at 100+ fps on High) run well on this PC, so the game build has the memory and CPU it needs.
  - Rendering uses software Lumen (the 1660 Ti has no hardware ray tracing), Nanite and TSR, targeting **1080p at 60 fps on High**.
  - Epic's 64 GB recommendation for City Sample is for **editing** the uncooked city in the editor, not for playing it. Our editor scripts work on the city region by region and build HLODs with commandlets, so the editor never holds the whole city at once (Phase 14).
- **Safety rules**: Claude never enters passwords, buys anything, or accepts EULAs or licences. Those steps are always yours and are marked 🧑 in the phase plans.

## 4. Git discipline
1. `main` is always buildable and tested.
2. **Every branch is cut from an up-to-date `main`.** Never branch from a branch.
3. **One feature per branch.** Use `feat/<area>-<feature>`, or `fix/<thing>` for fixes.
4. Lifecycle: `git switch main` → `git switch -c feat/x` → implement → build → `Tools/run_tests.ps1` → send you the evidence and checklist → **your approval** → `git merge --no-ff feat/x` → push. **Merged branches are kept**, locally and on origin.
5. Git LFS covers binary assets. Commits are small and end with the co-author line.
6. Each phase plan lists its branches **in merge order**. A branch may depend only on branches already merged into `main`.

## 5. Definition of Done (every branch)
- [ ] Compiles: `Build.bat DriveSimEditor Win64 Development`, with zero warnings in our code.
- [ ] `Tools/run_tests.ps1` passes: unit, automation, and report cards where they apply.
- [ ] Evidence sent: screenshots, plots or a capture.
- [ ] Your play-test checklist is approved.
- [ ] Docs updated: this file, the phase plan's status, and `Docs/` where relevant.
- [ ] Merged with `--no-ff` and pushed; the branch is kept.

## 6. Phase index
| # | Phase | Plan | Depends on | Status |
|---|---|---|---|---|
| 0 | Toolchain | [Phase-00](PhasePlans/Phase-00-Toolchain.md) | none | ✅ Done (2026-10-15) |
| 1 | Repo, project & editor automation | [Phase-01](PhasePlans/Phase-01-Repo-Project-Automation.md) | 0 | ✅ Done (2026-10-16) |
| 2 | Physics foundation & validation lab | [Phase-02](PhasePlans/Phase-02-Physics-Foundation.md) | 1 | ✅ Done (2026-10-16) |
| 3 | Tyres & road contact | [Phase-03](PhasePlans/Phase-03-Tyres-Contact.md) | 2 | ✅ 3.1–3.5 merged |
| 4 | Powertrain & fuel | [Phase-04](PhasePlans/Phase-04-Powertrain.md) | 2, 3 | ✅ Done (2026-12-14) |
| 5 | Suspension, steering & brakes | [Phase-05](PhasePlans/Phase-05-Suspension-Steering-Brakes.md) | 3 | 🔨 5.1, 5.4, 5.5 merged |
| 6 | Aerodynamics & speed physics | [Phase-06](PhasePlans/Phase-06-Aero-Speed.md) | 4, 5 | 🔨 6.1 merged |
| 7 | Driver aids & handling validation | [Phase-07](PhasePlans/Phase-07-Driver-Aids-Validation.md) | 4, 5, 6 | 🔨 7.1, 7.2, 7.4 merged |
| 8 | Crash physics & damage | [Phase-08](PhasePlans/Phase-08-Crash-Damage.md) | 7 | ⏳ |
| 9 | Input & force feedback | [Phase-09](PhasePlans/Phase-09-Input-FFB.md) | 5 | 🔨 gamepad driving merged early (2026-10-17) for play-tests |
| 10 | Cameras & replay | [Phase-10](PhasePlans/Phase-10-Cameras.md) | 2 | ⏳ |
| 11 | Car assets & materials | [Phase-11](PhasePlans/Phase-11-Car-Assets.md) | 1 | ⏳ |
| 12 | Cockpit & vehicle systems | [Phase-12](PhasePlans/Phase-12-Cockpit-Systems.md) | 11, 7 | ⏳ |
| 13 | Audio | [Phase-13](PhasePlans/Phase-13-Audio.md) | 4, 8, 12 | ⏳ |
| 14 | World terrain & City Sample | [Phase-14](PhasePlans/Phase-14-World-Terrain-City.md) | 1 | ⏳ |
| 15 | Roads & environment | [Phase-15](PhasePlans/Phase-15-Roads-Environment.md) | 14 | ⏳ |
| 16 | Sky, lighting & weather | [Phase-16](PhasePlans/Phase-16-Sky-Weather.md) | 15 | ⏳ |
| 17 | Rendering & performance | [Phase-17](PhasePlans/Phase-17-Rendering-Performance.md) | 16 | ⏳ |
| 18 | UI | [Phase-18](PhasePlans/Phase-18-UI.md) | 12, 15 | ⏳ |
| 19 | On foot | [Phase-19](PhasePlans/Phase-19-On-Foot.md) | 12, 15 | ⏳ |
| 20 | Gameplay loop & economy | [Phase-20](PhasePlans/Phase-20-Gameplay.md) | 18, 19 | ⏳ |
| 21 | Roster, polish & shipping | [Phase-21](PhasePlans/Phase-21-Roster-Polish-Ship.md) | 20 | ⏳ |

Status values: ⏳ Not started · 🔨 In progress · ✅ Done.

### Dependency graph
```mermaid
graph LR
  P0[0 Toolchain] --> P1[1 Repo]
  P1 --> P2[2 Phys foundation] --> P3[3 Tyres]
  P3 --> P4[4 Powertrain]
  P3 --> P5[5 Susp/Steer/Brakes]
  P4 --> P6[6 Aero]
  P5 --> P6
  P6 --> P7[7 Aids+Validation] --> P8[8 Crash]
  P5 --> P9[9 Input/FFB]
  P2 --> P10[10 Cameras]
  P1 --> P11[11 Car assets] --> P12[12 Cockpit]
  P7 --> P12
  P12 --> P13[13 Audio]
  P8 --> P13
  P1 --> P14[14 Terrain+City] --> P15[15 Roads] --> P16[16 Weather] --> P17[17 Render/Perf]
  P15 --> P18[18 UI]
  P12 --> P18
  P15 --> P19[19 On foot]
  P12 --> P19
  P18 --> P20[20 Gameplay]
  P19 --> P20 --> P21[21 Ship]
```

**Parallel tracks.** Branches still merge one at a time in order, but the work can interleave:
- Physics (2 to 8)
- Car and cockpit (11, 12)
- World (14 to 17)

## 7. Repository layout (target)
```
DriveSim/
├─ DriveSim.uproject
├─ Config/                     DefaultEngine.ini, DefaultInput.ini, DefaultScalability.ini …
├─ Source/
│  ├─ DriveSim/                game module (pawns, systems, UI, gameplay)
│  ├─ DriveSimPhysics/         pure C++ vehicle sim (no UObjects) + UE glue component
│  ├─ DriveSimEditor/          editor-only tooling
│  └─ DriveSimTests/           automation specs + physics unit tests
├─ Content/DriveSim/           Cars/, Maps/, Audio/, UI/, Materials/, Input/, Characters/
├─ Data/
│  ├─ Vehicles/                per-car JSON tuning (source of truth, imported to DataAssets)
│  ├─ Tyres/                   .tir-style coefficient files
│  └─ Roads/                   road graph JSON
├─ Tools/
│  ├─ Editor/                  ds_editor.py + per-feature editor scripts
│  ├─ Analysis/                telemetry → plots/report cards (Python)
│  ├─ Audio/                   sample slicing pipeline
│  ├─ World/                   heightmap generator, road builder
│  └─ run_tests.ps1, build.ps1
├─ Docs/
│  ├─ Reference/               cited real-world data per car (911-carrera.md …)
│  ├─ Physics/                 equations & design notes per subsystem
│  ├─ Assets/sources.md        every asset + licence
│  └─ Audio/sources.md
└─ Plans/                      MASTERPLAN.md + PhasePlans/
```

## 8. Conventions
- **Units**: SI inside the physics (m, kg, N, s, rad). UE centimetres only at the boundary, converted through `DS::Units`.
- **Naming**: UE prefixes (`A`, `U`, `F`, `E`) plus a `DS` project prefix (`UDSVehicleSimComponent`). Physics math types live in namespace `DS::Phys`.
- **Data first**: every car's numbers live in `Data/Vehicles/<car>.json`, with a citation key per value pointing to `Docs/Reference/<car>.md`. No magic numbers in code.
- **Editor changes are scripts**: never hand-edit levels. Each scene change is a script in `Tools/Editor/` that can be re-run.
- **Every physics claim gets a test**: if a plan says "matches reality", there's a report-card row with a cited target and a tolerance.

## 9. Your steps (🧑), in the order they'll come up
| When | What you do |
|---|---|
| Phase 0 | Approve the installer prompts (UAC). Sign in to the Epic launcher, accept its EULA, and click **Install UE 5.8**. |
| Phase 2 | Approve the reference sources I cite (optional review). |
| Phase 11 | Choose and **buy** the 911 (992) model from my shortlist, then download it. |
| Phase 13 | Choose and **buy** the engine/Foley sound libraries from my shortlist. |
| Phase 14 | Click **Create Project** for City Sample in the launcher. |
| Phase 19 | Add **Game Animation Sample** (and MetaHuman assets, if used) from Fab to your library. |
| Every branch | Play-test the checklist and reply **approve** or with notes. |

## 10. Risks
| Risk | Impact | Mitigation |
|---|---|---|
| Editing the full city on 16 GB | Editor out of memory | Region-by-region editor scripts, World Partition loading regions, HLOD and cook through commandlets, a measured memory spike first (14.1). Fallback if a step still does not fit: a larger page file (your setting) or 32 GB RAM. |
| GTX 1660 Ti vs. City Sample's PS5 target | Low fps in the city | Software Lumen tuned for the city, texture and mesh budgets for 6 GB VRAM, city density scalability, a city-specific performance pass in Phase 17. |
| Custom physics complexity | Instability, slow progress | Pure C++ core with unit tests, telemetry, a staged report card, and deterministic replays to find bugs. |
| Reference data gaps | Cannot validate | Every number cited. Where data is missing, use a documented estimate flagged ⚠ in the reference sheet. |
| Real-car model quality | Missing interior or parts | Strict requirements checklist before you buy (Phase 11). |
| Licence drift | Problem if it ever goes commercial | `Docs/Assets/sources.md` logs every licence. |

## 11. Change log
| Date | Change |
|---|---|
| 2026-10-17 | **Full City Sample city** instead of a kit-built district: the RAM limit applies only to editing, so the editor work goes region by region and the city is optimised for this PC (Phases 14 and 17). The GPU is named as the real constraint; no RAM upgrade needed. Merged branches are kept, not deleted. |
| 2026-10-15 | Master plan created from the approved plan. Twenty-two phase plans written. |
| 2026-10-15 | Engine changed from UE 5.6 to **UE 5.8** (the version you installed). 7-Zip dropped (WinRAR is already installed). Python 3.13 used instead of 3.12 (already installed). |
| 2026-10-15 | Phase 0 done: VS 2022 17.14 (MSVC 14.44.35229), UE 5.8.3, Python 3.13. **The project must live on a short path** (for example `C:DevDriveSim`) because UE build paths exceed the 260-character Windows limit otherwise. |
| 2026-10-16 | Phase 1 done: three-module UE 5.8 project, headless editor scripting (Sandbox map), test harness (`run_tests.ps1`). Fresh clone builds and passes. Lessons: the editor rewrites the engine association to a machine ID; UBT can miss added or removed files (fixed in `build.ps1`). |
| 2026-12-14 | **MVP push.** Until the MVP is out, a branch merges once it builds and passes `Tools/run_tests.ps1`; the owner play-tests in bulk afterwards, and anything found goes on one bug-fix branch. Phase 4 done: PDK pull-away fix and report card (`Docs/Physics/11-powertrain.md`). |
| 2026-12-14 | **MVP reached.** Merged in this order: 5.1 suspension, 5.4 brakes, 5.5 modulator, 7.1 estimator, 7.2 ABS, 7.4 TCS, 6.1 aero; then a generated placeholder 911 body, a synthesised engine sound, and the ProvingGround as the default map. 145 tests pass. Taken out of order and recorded in their plans: 5.4 before 5.2/5.3, and Phase 7's aids before the rest of Phase 6. Open rows: 60–0 mph with ABS (39.3 m against 29.9 m; tyre data) and 0–160 km/h (8.67 s against 9.2 s; the powertrain's 100–160 km/h). Next: the owner's bulk play-test, then one bug-fix branch. |
| 2026-12-14 | Engine changed from UE 5.8.3 to **UE 5.9.0** (released 2026-12-10). No source changes were needed: the project compiled first time and all 145 tests pass. The scripts now find the engine through its `5.9` registry entry, not a hard-coded path. UE 5.8 uninstalled. |
