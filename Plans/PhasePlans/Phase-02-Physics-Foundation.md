# Phase 2: Physics foundation & validation lab

**Status:** ✅ 2.1 merged · ✅ 2.2 merged · ✅ 2.3 merged · ✅ 2.4 merged · ✅ **Phase 2 complete** · **Depends on:** Phase 1 · **Unlocks:** Phases 3–8, 10

## Goal
Build the skeleton that every later physics feature plugs into:
- A deterministic, fixed-step vehicle simulation running on the physics thread, driving a Chaos rigid-body chassis.
- Telemetry, a proving-ground map with robot drivers, and a cited reference sheet for the 911 (992) Carrera.

At the end of this phase a box-shaped car with **placeholder linear tyres** drives on the proving ground and logs telemetry. Later phases replace each placeholder with the real model.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 2.1 | `feat/phys-architecture` | Spike, sim core, chassis, async coupling, placeholder tyres | L |
| 2.2 | `feat/phys-telemetry` | Recorder, file format, analysis scripts, debug draw | M |
| 2.3 | `feat/phys-reference-data` | Cited 911 reference sheet, vehicle JSON schema, importer | M |
| 2.4 | `feat/phys-proving-ground` | Scripted test map plus robot drivers | L |

---

## 2.1 `feat/phys-architecture`

### Step 1: technical spike (time-boxed, result written to `Docs/Physics/00-architecture.md`)
Confirm on UE 5.8:
1. **Physics-thread callback.** A `Chaos::TSimCallbackObject<FDSSimInput, FDSSimOutput>` registered with the solver gets `OnPreSimulate_Internal` every async step (dt = 0.002 s). The engine's own `FChaosVehicleManagerAsyncCallback` is the reference implementation to read.
2. **Forces on the physics thread.** Forces and torques can be applied to the chassis' `FPBDRigidParticleHandle` from that callback.
3. **Scene queries from the physics thread.** Raycasts and sweeps against the world are needed for wheel contact.
   - Option A: the physics-thread query path, if available.
   - Option B (fallback): each game frame, gather a **local collision cache** of triangles within ~3 m of each wheel, then query it analytically on the physics thread.
4. **Determinism.** Two identical runs of the same input file must give identical positions after 60 s. This decides whether replays and ghosts can be pure re-simulation.

Any spike finding that changes this plan updates this file before coding continues.

> **Spike result (2026-10-16):** all four confirmed; details in `Docs/Physics/00-architecture.md`.
> - Scene queries use **option A**: world line traces from the physics thread, as Chaos Vehicles does. Option B isn't needed.
> - Determinism holds exactly: 0 m apart after 60 s and about 1.1 km of driving.
> - Two changes to this plan: the chassis must **never sleep**, and Unreal's default **linear damping is set to 0**.

### Step 2: pure sim core (`Source/DriveSimPhysics/Public/Sim/`, no UObjects)
| File | Contents |
|---|---|
| `DSMath.h` | Our own `FVec3d` and `FQuatd` (not `FVector` wrappers, because the purity rule bans engine headers), SI-unit typedefs, plus `Lerp`, `Clamp`, `SmoothStep` and `LookupTable1D/2D` (linear interpolation, clamped). |
| `DSVehicleParams.h` | `FDSVehicleParams`, the full static definition: chassis, wheels[4], tyre, engine, gearbox, diff, brakes, suspension, aero and fuel sub-structs. **Plain data only.** |
| `DSVehicleState.h` | `FDSVehicleState`: chassis kinematics (read from Chaos each step), wheels[4] (ω, steer angle, contact, slip, forces), plus engine, gearbox, fuel and damage states. |
| `DSVehicleInputs.h` | `FDSVehicleInputs`: throttle, brake, clutch, steer, handbrake, gear requests, aid settings, plus a **step index** for determinism. |
| `DSVehicleModel.h/.cpp` | `class FDSVehicleModel { void Step(double Dt, const FDSVehicleInputs&, const IDSContactProvider&, FDSForceAccumulator& Out); }`. It runs subsystems in a fixed order (below) with ×4 internal substeps. |
| `DSContact.h` | `IDSContactProvider::QueryWheel(i, Origin, Dir, Radius, Width) → FDSContactPatch` (point, normal, penetration, surface id). The Phase 3 multi-ray version replaces the single-ray placeholder. |
| `DSForceAccumulator.h` | A list of `(Force, WorldPoint)` and `Torque`, applied to the chassis at the end of the step. |
| `Subsystems/DSPlaceholderTyre.h` | Linear tyre: Fx = Cκ·κ, Fy = −Cα·α, clamped by μ·Fz. **Replaced in Phase 3**; it stays as a debug model. |
| `Subsystems/DSPlaceholderSuspension.h` | Linear spring and damper per wheel. **Replaced in Phase 5.** |
| `Subsystems/DSPlaceholderDrive.h` | Constant-torque rear drive and a brake torque. **Replaced in Phases 4 and 5.** |

**Fixed step order** (documented in `Docs/Physics/00-architecture.md`):
1. Read the chassis state from the physics thread.
2. Steering → wheel steer angles.
3. Contact query per wheel.
4. Suspension → Fz per wheel.
5. Aero forces.
6. Powertrain torque → driven wheels.
7. Brake torque requests (aids modulate them).
8. **Substep loop ×4 at 2 kHz:** tyre slip → tyre forces → wheel ω (implicit) → drivetrain coupling.
9. Sum forces at contact points plus aero.
10. Write the accumulator.

**Wheel spin integration (stiff, so implicit):**
`ω⁺ = (I·ω + dt·(T_drive − r·Fx(ω) − T_rr)) / I`, with Fx linearised about the current ω: `Fx ≈ Fx₀ + (∂Fx/∂ω)(ω⁺−ω)`.
- **Brake torque** is a friction torque with clamping: if `|T_brake| ≥ |the torque needed to stop ω this step|`, then ω⁺ = 0 and the wheel is *locked* (it doesn't oscillate around zero).
- Documented with derivation in `Docs/Physics/01-wheel-integration.md`.

**Chassis:** an `FDSChassisParams` holding mass, **inertia tensor** (from a component mass breakdown, see 2.3), CoG offset and collision box. Chaos integrates the rigid body; we never integrate the chassis ourselves.

### Step 3: UE glue (`Source/DriveSimPhysics/Public/Components/`)
- `UDSVehicleSimComponent` (on the pawn) does the following:
  - Owns the `FDSVehicleModel` and registers the sim callback.
  - Marshals inputs from the game thread to the physics thread (input queue stamped with step index).
  - Marshals outputs back from the physics thread to the game thread (latest state snapshot plus telemetry).
  - Exposes `GetState()` (interpolated for rendering) and `GetParams()`.
- `ADSVehiclePawn` has a root `UStaticMeshComponent` chassis (simulating physics, mass override, CCD on), 4 wheel visual components positioned from the sim state, and the `UDSVehicleSimComponent`.
- Interpolation: the game thread renders at the frame time between the last two physics states (Chaos async interpolation), so there's no jitter at any fps.

### Step 4: tests (`DriveSim.Unit.Phys.*` and `DriveSim.Sim.Arch.*`)
| Test | Asserts |
|---|---|
| Unit: lookup tables | 1D/2D interpolation is exact at knots and clamps outside. |
| Unit: wheel integrator | Free wheel with constant torque gives ω = T·t/I within 0.1 %. A brake-locked wheel stays at exactly 0, with no sign flipping over 10 s. |
| Unit: units | cm↔m, rpm↔rad/s and km/h↔m/s round-trip. |
| Sim: static rest | The car dropped from 0.2 m settles in under 2 s; resting Fz sum equals m·g ±0.5 %. |
| Sim: free roll | 50 km/h with no torque and no brake decelerates monotonically. |
| Sim: determinism | Two identical 60 s runs give a final transform difference of < 1e-6 m (if the spike confirmed determinism). |
| Sim: frame-rate independence | Rendering at 30, 60 and 144 fps gives identical physics results (physics is fixed-step). |

**Your checklist:** drive the box-car in Sandbox with the keyboard (temporary input). It accelerates, brakes, steers, and doesn't jitter when stopped.

**As built (2.1):**
- `Sim/Subsystems/DSWheelIntegrator.h` holds the implicit spin step on its own, so it can be unit-tested.
- One sim callback per vehicle; a shared manager is deferred until traffic needs it (Phase 20).
- The chassis transform uses Chaos async interpolation. Wheel visuals use the latest 2 ms snapshot.
- CCD is always on, rather than only above 30 m/s.
- `DS::Test::FTestWorld` now does what the engine loop normally does: begins play, advances `GFrameCounter`, enables physics and calls EndPlay. Without that, headless vehicle tests don't tick.
- The keyboard controls are W/S or the arrow keys, A/D steering, and Space for the handbrake. Hold S at a standstill to reverse.

---

## 2.2 `feat/phys-telemetry`
- `FDSTelemetryFrame`: about 150 float channels defined in `DSTelemetryChannels.def` (an X-macro, so names, units and indices stay in one place). Groups:
  - Time and step index.
  - Chassis: position, velocity, acceleration (body frame), yaw, pitch and roll rates.
  - Per wheel: ω, κ, α, Fz, Fx, Fy, Mz, travel, damper velocity, camber, temperature ×3, pressure.
  - Engine: rpm, torque, boost, throttle position; gear and clutch slip; diff lock torque.
  - Brakes: pressure ×4, disc temperature ×4.
  - Aero: drag, front and rear downforce.
  - Fuel: mass, flow.
  - Aids: ABS, TCS and ESC activity.
- `UDSTelemetryRecorder`:
  1. The physics thread writes frames into a lock-free SPSC ring buffer (1 s capacity).
  2. A game-thread task flushes to `Saved/Telemetry/<timestamp>_<tag>.dstl`.
  3. Format: binary with a channel-names header and float32 frames.
  4. Recording toggles with console `ds.telemetry 1` and automatically during tests.
- `Tools/Analysis/dstl.py`: loads to a pandas DataFrame and exports CSV.
- `Tools/Analysis/plot_run.py`: standard plots (speed–time, g-g diagram, slip–force scatter, rpm–time, temperatures).
- `Tools/Analysis/report_card.py` gains `compare(run, reference_yaml)`.
- Debug draw (`ds.debug.forces 1`): Fz, Fx and Fy arrows at each contact patch, a friction circle per wheel, the CoG marker, and the velocity vector.
- Live overlay (`ds.debug.graph 1`): rolling graphs of slip angle and slip ratio per wheel.

**Tests:** a 10 s recording at 500 Hz has exactly 5000 frames, the CSV round-trips, and recording costs < 0.05 ms per physics step.
**Your checklist:** drive with forces shown, then open the PNG plot I send.

**As built (2.2):**
- 125 channels. Those for subsystems that don't exist yet record 0.
- The ring holds 4096 frames (about 8 s, not 1 s), so a loading hitch doesn't drop frames.
- The step budget is enforced on the physics thread, so recordings are exact.
- The console command is `ds.telemetry start <tag> [seconds]` / `ds.telemetry stop`.
- The format, sign conventions and tools are described in `Docs/Physics/02-telemetry.md`.
- The reference checks are YAML: `report_card.py --run <file> --reference <yaml>`.
- Python unit tests run in `Tools/run_tests.ps1`.

---

## 2.3 `feat/phys-reference-data`
- `Docs/Reference/911-carrera-992.md`, the **cited reference sheet**. Each value has a source key such as `[PAG-spec-2024]`, `[EPA-TCL-2024]`, `[CD-test-2020]` or `[NHTSA-xxxx]`. Sections:
  - Dimensions: wheelbase, track front and rear, length, width, height, ground clearance.
  - Mass: kerb weight (EU and US), weight distribution F/R, fuel tank volume.
  - Engine: displacement, power at rpm, torque plateau, redline, dyno curve points (a digitised published dyno chart).
  - Transmission: 8-speed PDK ratios, final drive, top speed per gear.
  - Tyres: sizes front and rear (fitment), rolling circumference.
  - Aero: Cd, frontal area, spoiler deploy speeds.
  - Brakes: disc diameters, caliper pistons.
  - Performance: 0–100, 0–200, ¼ mile, 100–0, 200–0 if published, skidpad g, slalom; top speed.
  - Road-load: **EPA Test Car List A, B, C** (lbf, lbf/mph, lbf/mph², converted to SI).
  - Consumption: WLTP low, medium, high, extra-high and combined.
  - Crash: NHTSA or Euro NCAP data for the 992, or a documented comparable-mass proxy (⚠ flagged).
- **Estimates** (CoG height, inertia, roll centres, spring rates if unpublished) are marked ⚠ with the method shown (for example, inertia from a component mass breakdown, or CoG height from published tilt-table or SSF data).
- `Data/Vehicles/porsche_911_carrera_992.json` is the machine-readable twin, with `{value, unit, source}` for every field.
- `Data/Vehicles/schema.json` is the JSON schema. `Tools/Analysis/validate_vehicle.py` checks the units, ranges and that every number has a source.
- `UDSVehicleDefinition` (UDataAsset) plus an editor importer script `Tools/Editor/scripts/import_vehicle_json.py` that builds `FDSVehicleParams`.

**Tests:** validation of the JSON schema, a unit-conversion round-trip, and `FDSVehicleParams` built from the JSON passing its sanity checks (mass > 0, weight distribution sums to 100 %, and so on).
**Your checklist (optional):** skim the reference sheet and flag any source you don't trust.

**As built (2.3):**
- The hero car is the **992.2** Carrera Coupé (PDK, model year 2025: 290 kW / 394 PS, 450 Nm), the current model, not the 992.1. The files are named for it: `Docs/Reference/911-carrera-992-2.md` and `Data/Vehicles/porsche_911_carrera_992_2.json`.
- Every quantity is `{value | values, unit, source}` in the source's own units; `validate_vehicle.py` converts to SI. Proxies (992.1 weight split and spoiler speeds, Carrera T braking and skidpad, the EPA Cabriolet test car) carry `proxy` and show ⚠. Estimates use the `DS-EST` source, which requires `estimate: true` and a `method`.
- The reference sheet's tables are generated from the JSON (`validate_vehicle.py --markdown`); a Python test fails if they drift.
- No crash data was found for the 992; it is listed under gaps, for Phase 8 to fill or proxy.
- `UDSVehicleDefinition` stores the SI values the sim uses. The pure `DS::MakeVehicleParams()` (`Sim/DSVehicleSpec.h`) builds `FDSVehicleParams` from them on top of the placeholder tyre, suspension and drive, and `DS::CheckVehicleParams()` is the sanity gate. The sim component runs it at BeginPlay and logs any problem.
- `ADSVehiclePawn` uses `/Game/DriveSim/Vehicles/DA_Porsche911Carrera992_2` by default, falling back to the box car if the asset is missing.
- Cross-check: power-limited top speed from the derived drag and rolling resistance is 302 km/h against 294 km/h published.

---

## 2.4 `feat/phys-proving-ground`
**Map** `Maps/ProvingGround`, built by `Tools/Editor/scripts/proving_ground.py` (idempotent). Materials are placeholders until the Phase 14 City Sample import, then the script swaps in City Sample asphalt, markings and barriers.

| Area | Spec |
|---|---|
| Straight | 3.0 km × 20 m, flat, markers every 100 m, timing gates at 0/100/200/400 m and at ¼ mile (402.3 m) |
| Braking zone | 300 m at the far end plus run-off |
| Skidpad | **61 m (200 ft) diameter** circle, 10 m wide; one half dry and one half wet (physical material) |
| Slalom | 6 cones every 18 m |
| ISO 3888-1 double lane change | cone layout per the standard |
| Banked oval | 400 m radius, 10° banking |
| Kerbs | sawtooth and flat kerbs, rumble strips |
| Bump track | washboard (5 cm, 1 m wavelength), potholes (8 cm deep), sinusoidal road (10 cm, 20 m wavelength), single 5 cm step |
| Surfaces | gravel, grass, dirt and wet asphalt pads 100 × 100 m |
| Ramp | 15° jump ramp |
| Crash area | rigid wall (reinforced concrete), a crash sled rail, and car-to-car launch rails (used in Phase 8) |
| Hill | 20 % grade, 50 m long (parking-on-slope test) |

**Robot drivers** (`UDSTestDriver`, Source/DriveSim/Testing):
- **Open loop:** scripted input timelines from JSON (for example a full throttle step at t = 1 s, or brake at 100 km/h).
- **Speed hold:** PID on throttle and brake.
- **Path follow:** pure-pursuit steering on a spline, plus a PID on lateral error; used for skidpad, slalom and lane change.
- **Steer patterns:** step, ramp and sine-with-dwell (FMVSS 126), used in Phases 5 and 7.
- `Tools/Tests/manoeuvres/*.json` holds each test manoeuvre, referenced by the report card.

**Tests:** each robot completes its manoeuvre with the placeholder car without leaving the course; skidpad path-follow lateral error stays under 0.3 m RMS.
**Your checklist:** watch the recorded video of the robot running the skidpad, slalom and straight.

**As built (2.4):**
- **Layout and geometry.** The layout lives in `Data/ProvingGround/layout.json`. Meshes come from `Tools/World/pg_geometry.py` (standard library only, with Python tests) and are imported as OBJ by `proving_ground.py`, which finishes with ground-height self-checks.
- **Import pitfalls**, written up in `Docs/Physics/03-proving-ground.md`:
  - Interchange mirrors Y.
  - Nanite's fallback collision flattens fine bumps, so Nanite is off on these meshes.
  - Complex collision is one-sided, so every surface faces up.
- **ISO 3888-1 is secondary-sourced.** The standard is paywalled, so the dimensions in the layout are from secondary sources and noted there.
- **Surfaces are not read yet.** Physical materials (friction per surface) are assigned, but the tyre model does not read them until 3.4 (`feat/phys-surfaces`).
- **Crash area is visual.** The sled and launch rails are visual only until Phase 8.
- **Manoeuvres.** The JSON files are generated by `Tools/Tests/make_manoeuvres.py` from the layout (a Python test checks they are current). They are phase lists with path, zero, step or sine-with-dwell steer, and speed-hold, fixed-pedal or coast drive. Open-loop timelines are phases with a fixed steer and pedal.
- **Robot control** is pure C++ (`DS::Robot`): pure pursuit, plus a lateral PI scheduled by 1/v², plus yaw-rate damping.
  - The damping was needed because the placeholder car, on equal tyres front and rear, is directionally unstable above about 110 km/h. Phase 3's staggered tyres should fix the car itself.
  - The oval also starts with a part-throttle run-up, because full power on a curve spins the rear tyres.
- **Results on flat ground**, from `DriveSim.Sim.Robot.*`:
  - Skidpad RMS lateral error is 0.003 m (limit 0.3 m), max 0.27 m.
  - Slalom max is 0.43 m and lane change 0.26 m.
  - The oval at 120 km/h holds within 0.07 m.
- **Live demo instead of a video.** The video checklist item became a live demo: `ds.robot demo` in game (skidpad, slalom, lane change, straight).

## Risks
| Risk | Mitigation |
|---|---|
| Physics-thread queries unavailable | Option B local collision cache (designed in the spike). |
| Chaos is not deterministic across runs | Fall back to replays that record **state** at 50 Hz plus inputs, and ghosts from recorded transforms. |
| Missing published data | ⚠ estimates with a documented method, later adjusted only against *other* cited measurements. |

## Exit criteria
- [x] Every test in this file is green in `run_tests.ps1`.
- [x] The placeholder car drives all proving-ground areas under robot control and telemetry plots are produced (`ds.robot.record 1`, see `Docs/Physics/03-proving-ground.md`).
- [x] `Docs/Physics/00-architecture.md` and `01-wheel-integration.md` are written.
