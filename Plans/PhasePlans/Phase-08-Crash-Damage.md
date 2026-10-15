# Phase 8: Crash physics & damage (hybrid)

**Status:** ⏳ · **Depends on:** Phase 7 (and Phase 11 for the real mesh in 8.3–8.4; a placeholder mesh is used until then) · **Unlocks:** Phases 12, 13, 20

## Goal
Crashes that behave like reality:
- **Energy-calibrated deformation** that changes the car's shape and its collision.
- **Detachable parts.**
- **Mechanical damage that changes how the car drives**, including engines that **seize or blow** and stay dead until repaired at a shop.
- **Destructible props**, including small trees that snap while big trees stop you.

It's calibrated against **NHTSA NCAP** public crash data. Design notes go in `Docs/Physics/08-crash.md`.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 8.1 | `feat/crash-collision-model` | Zoned collision hulls, contact event pipeline, CCD | M |
| 8.2 | `feat/crash-energy-deformation` | Reduced-mass energy, crush curves per zone, accumulation | L |
| 8.3 | `feat/crash-visual-deformation` | Lattice → GPU texture → WPO, hull shrink | L |
| 8.4 | `feat/crash-detachable-parts` | Constraint-held parts, hinges, debris | L |
| 8.5 | `feat/crash-engine-thermal-failure` | Cooling and oil systems, overheating, seize and blow | L |
| 8.6 | `feat/crash-mechanical-damage` | Gearbox, suspension, steering, tyres, sensors, lights | M |
| 8.7 | `feat/crash-props-destruction` | Breakable props, size-based trees | M |
| 8.8 | `feat/crash-glass-paint` | Glass fracture, dent and scratch masks, paint chips | M |
| 8.9 | `feat/crash-calibration` | NHTSA calibration and report card | M |

> The approved plan's mechanical damage is split: engine thermal and failure (8.5) is a feature of its own because of its depth.

---

## 8.1 `feat/crash-collision-model`
- The chassis collision is rebuilt as **zones**, each a set of convex hulls tagged with a `ZoneId`:
  - Front bumper, front-left crumple, front-right crumple, hood/top-front, cabin (safety cell, very stiff), roof
  - Left and right doors/sills, rear-left and rear-right crumple, rear bumper, underbody (sump, exhaust)
- **Contact pipeline:** the Chaos collision event (physics thread) → `FDSImpact { zone, point, normal, impulse, relative velocity, other body mass and stiffness class }`. Impacts are aggregated per step (multi-contact) and queued to the damage system.
- **Other-body classes:** rigid static (walls, big trees, buildings), car (the other car's zone stiffness), breakable prop (8.7), soft (foliage, ignored), terrain.
- CCD on at speed (Phase 2) and **sweep-tested** at 300 km/h into a 20 cm wall: no tunnelling.
- **Chassis vs suspension:** wheel/kerb strikes on the tyre are handled by Phase 3/5; the chassis zones handle body contact.

**Tests:** impacts at every zone are classified correctly (spawned test projectiles); no tunnelling at 300 km/h; the event cost is under 0.1 ms for a 10-contact crash.

## 8.2 `feat/crash-energy-deformation`
- **Energy absorbed** per impact: `E = ½·μ_red·(Δv_n)²·(1 − e²)`, with `μ_red = m1·m2/(m1+m2)` (m2 = ∞ for rigid static) and e the effective restitution.
- **Per-zone force–crush curve** `F(x)`, piecewise (all values in `Data/Vehicles/<car>.json`, ⚠ initial values from the crash literature, then calibrated in 8.9):
  1. Bumper beam and foam: low force, ~0–10 cm, **elastic** for low-speed taps below ~8 km/h (no permanent damage).
  2. Crumple rails: plateau force (the main energy absorber), ~10–60 cm.
  3. Firewall / safety cell: a steep wall.
- Crush depth solved from `∫₀^x F dx = E_zone`. **Accumulation:** each zone stores permanent crush x_perm, and the next impact starts from there (crumpled metal is softer to start and stiffer as it compacts).
- **Restitution emerges:** the elastic portion (unloading slope of the curve) sets the rebound; the target is e ≈ 0.1–0.2 at high speed and higher at low speed. It's applied by modifying the Chaos contact response through a contact-modification callback (physics thread) so momentum stays conserved.
- **Load into the occupant/cabin:** the deceleration pulse is recorded at the CoG for the crash report and the camera shake (Phase 10). The g-force also feeds the hazard auto-on and an "airbag deployed" state (Phase 12).
- Each impact computes a damage report `{zone, ΔE, crush, severity}` that feeds 8.3–8.6.

**Tests**
- A rigid wall at 8 km/h does no permanent damage.
- Momentum is conserved in car-to-car contacts within 2 %.
- Energy: absorbed plus rebound kinetic energy equals initial kinetic energy within 3 % in head-on rigid-wall tests.

## 8.3 `feat/crash-visual-deformation`
- A **deformation lattice** per car: about 10 × 6 × 5 control points around the body (in car local space). Each zone's crush displaces nearby lattice points along the impact direction, with a radial falloff and **capped by the zone's permanent crush**, so the visual dent matches physics.
- Lattice displacement goes in a small **RGBA16F texture** (10×6×5 packed into a 2D atlas). The car materials (Phase 11 master paint, plus glass, lights and interior trim near the zones) apply **trilinear-sampled World Position Offset**.
  - Normals are recomputed from the WPO derivative (or tangent-space perturbation), so dents shade correctly.
  - Works with Nanite WPO (UE 5.8) and with skeletal or static meshes. Collision is not driven by WPO (next point).
- **Collision follows visuals:** zone hulls are scaled and translated by the zone's crush (rebuilt on the physics thread at most once per 100 ms). A crushed nose really is shorter, and the wheelbase-to-bumper distance changes.
- **Wheel arch intrusion:** if a front crush exceeds the arch clearance, the tyre rubs (an extra friction torque on that wheel plus audio) until repaired.
- **Repair** resets the lattice texture and hulls (Phase 20 shop).

**Tests**
- Lattice texture round-trip.
- After a 40 km/h frontal, the measured collision length shrink equals the computed crush ±5 mm.
- Captured images: side-by-side before/after shots at 3 severities (sent to you).
- Performance: WPO cost under 0.3 ms GPU at 1080p for the hero car.

## 8.4 `feat/crash-detachable-parts`
- Parts (from the Phase 11 import, which splits these meshes): front bumper, rear bumper, hood, trunk lid, 2 doors (the 992 is a coupe), 2 mirrors, rear spoiler, exhaust tips, number plates, and 4 wheels (extreme only).
- Each part is attached by a **Chaos physics constraint** (fixed while healthy), with:
  - `BreakForce`/`BreakTorque` (instant break).
  - **Damage-weakened strength**: accumulated zone damage reduces break thresholds.
  - **Hinge mode:** hood, trunk and doors switch from fixed to a limited hinge when the latch is damaged, so they swing and flap.
- Once detached: the part becomes a simulated body with its own mass and collision, physical material (plastic, metal or glass sounds), and despawns after 60 s once out of view (pooled).
- **Driving consequences:** a missing bumper changes aero (ΔCd), a lost mirror means no mirror view (Phase 12), a flapping hood blocks the cockpit camera view, and a detached wheel turns the hub into a scraping contact.
- Persistence: detached parts are recorded in the car's damage state (saved).

**Tests:** each part detaches at its threshold in a scripted impact; hinge mode swings within its limits; 30 detached parts cost under 1 ms on the physics thread; part state survives save/load.

## 8.5 `feat/crash-engine-thermal-failure` (seize/blow, needs a shop to fix)
**Cooling system model**
- Coolant temperature: heat in from the engine (∝ fuel energy × (1 − efficiency) × fraction to coolant). Heat out via the **radiator** = airflow (∝ vehicle speed plus fan) × effectiveness × (T_coolant − T_ambient). Thermostat opens at ~90 °C ⚠; electric fans switch on at a threshold.
- **Radiator health** 0–1 (front-zone crush damages it): lower health reduces effectiveness and causes a **coolant leak rate**, so coolant volume drops over time.
- **Oil:** oil temperature and level. A sump hit (underbody zone) causes an oil leak; low oil reduces oil pressure.

**Failure progression (stateful, deterministic, and it persists)**
| Stage | Trigger | Effects |
|---|---|---|
| 0 Normal | | |
| 1 Hot | coolant > 110 °C | gauge in the red, warning lamp |
| 2 Limp mode | > 120 °C or coolant < 50 % | ECU power limit (~40 %), CEL light, chime |
| 3 Overheat damage | > 130 °C sustained (integrated thermal stress) | knock and detonation, head gasket weakens: white steam (Niagara), misfire, power fluctuates |
| 4a **Seized** | thermal stress or oil starvation beyond threshold | sudden massive friction torque. The engine stops, the rear wheels can lock briefly if a gear is engaged (dangerous, as in reality). It won't crank. |
| 4b **Blown** | over-rev severity (Phase 4) beyond threshold, or detonation in stage 3 at high load | a bang (audio), rod through the block (a smoke and fire Niagara burst), **oil on the road** (a decal plus a slippery surface patch). The engine is dead. |

- **Oil-loss path:** oil level under the minimum → bearing wear integrates → seizure (4a).
- **A dead engine stays dead:** `EngineCondition = Seized | Blown` persists in the save. The starter only clicks (audio). Only a **repair-shop rebuild or replacement** resets it (Phase 20 economy), and the car must get there: tow truck, push (Phase 19 on foot) or roll downhill.
- Warnings precede failure, so a careful driver can stop. If you pull over and let it cool at stage 1–2, the engine recovers (no permanent damage below stage 3).

**Tests**
- Radiator at 0 % health, driving at 120 km/h: the timeline passes stages 1→2→3→4 in a plausible order and time scale, and the warnings appear before damage.
- Stopping at stage 2 and idling cools without permanent damage.
- A money shift at severity 1.0 gives a blown engine; at 0.3, valve damage (misfire) only.
- Seized and blown states persist across save/load, and the engine can't be started.
- Oil leak → seizure path works.

## 8.6 `feat/crash-mechanical-damage`
| Component | Damage source | Effect while driving |
|---|---|---|
| **Suspension** (per corner) | wheel/kerb impact above the threshold, side impacts at the wheel | **bent geometry**: camber and toe offsets (pull, uneven tyre wear), reduced travel. Severe: broken link, so the wheel tilts and the corner sags. |
| **Steering rack** | front-corner impact | off-centre steering wheel, increased play, reduced lock |
| **Gearbox** | big rear or underbody hits, clutch overheating (Phase 4), H-pattern grind events | slower shifts, missed shifts, gear lost (certain gears unavailable) |
| **Differential** | underbody and rear damage | whine (audio), LSD lock reduced |
| **Tyres** | sharp impacts, kerb strikes above the threshold, debris | **puncture** (Phase 3 leak model), sidewall burst on severe hits |
| **Wheels and rims** | kerb or pothole strikes | bent rim, so a vibration (FFB plus camera) and slow leak |
| **Brakes** | impacts at the wheels | a broken line on one wheel means no braking there (the car pulls) |
| **Sensors** | front/rear crush | parking sensors and radar (adaptive cruise) offline; wheel-speed sensor damage disables ABS/ESC on that corner with warning lights (Phase 12) |
| **Lights** | zone crush at the lamp positions | lamp out or flickering (Phase 12) |
| **Exhaust** | underbody/rear | louder or rattling (audio), small power loss |
| **Fuel tank** | severe front crush (992 tank at the front) | fuel leak (gauge drops), fire risk at extreme |

- All of it lives in `FDSDamageState` (serialisable, replicated into telemetry), with a **Damage settings** switch: Off (cosmetic only, no mechanical) / **Cosmetic+Light** / **Full (realistic)**.

**Tests:** a scripted impact per component produces the expected change in the physics parameter; the repair API restores each.

## 8.7 `feat/crash-props-destruction`
- **Breakable props:** lamp posts, sign posts, fences, bollards, bins, benches, bus-stop glass, barriers, traffic cones. They're **Chaos Geometry Collections** with realistic mass and **strain thresholds**.
  - Momentum exchange is real: a 200 kg lamp post costs the expected speed.
  - Bases snap at the anchor (an anchor field), with fractured pieces.
- **Trees by size:**
  - PCG and foliage instances store **trunk diameter**.
  - Diameter < ~15 cm, saplings, bushes and hedges: **breakable or flattenable**. On impact, the instance is swapped for a physics version that snaps at the trunk (a pre-fractured geometry collection or hinged-constraint trunk). The car loses energy based on the wood's bending strength × diameter³ (cubic: thin is easy, thick is hard).
  - Hedges and bushes flatten (bent mesh swap plus slowdown).
  - Diameter ≥ ~15 cm: **solid**, treated like a rigid static obstacle with full crash damage.
- **Buildings, walls, big rocks:** solid.
- **Persistence:** broken props respawn when out of view after N minutes (world streaming).

**Tests:** a 10 cm tree at 50 km/h breaks with a modest slowdown; a 40 cm tree stops the car with crash damage; a lamp post's Δv is within ±10 % of the momentum calculation; 50 simultaneous broken props stay under 2 ms on the physics thread.

## 8.8 `feat/crash-glass-paint`
- **Glass:** windscreen and windows have health. They crack progressively (a crack mask texture whose pattern is seeded at the impact point) and **shatter** past a threshold (a Chaos fracture plus Niagara shards). Shattered windows change interior audio (Phase 13).
- **Paint damage:** a **damage mask render target** per car (UV space). Contact points paint scratches (from sliding contact: direction and length) and dent highlights. **Paint chips** reveal primer and metal layers in the Phase 11 car paint material.
- **Dirt and mud** build-up from surfaces (Phase 3 surface tags), washed off by rain (Phase 16) or a car wash/repair.

**Tests:** the mask accumulates and resets on repair; a scratch from a 2 s wall scrape appears along the contact path; windscreen crack → shatter at the configured thresholds.

## 8.9 `feat/crash-calibration`
**Reference:** NHTSA NCAP frontal test, **56 km/h (35 mph) full-width rigid barrier**. Public NHTSA test reports and vehicle accelerometer traces are available.
- Use the 992 if tested; otherwise a documented **comparable-mass sports car proxy** (⚠ flagged in the reference sheet).

| Test | Measure | Target | Tolerance |
|---|---|---|---|
| 56 km/h rigid barrier | peak CoG decel (g) | NHTSA trace | ±15 % |
| 56 km/h rigid barrier | average decel / pulse duration | NHTSA trace | ±15 % |
| 56 km/h rigid barrier | max dynamic crush | NHTSA report | ±15 % |
| 8 km/h barrier | permanent damage | none | pass/fail |
| Car-to-car head-on, equal mass, 2 × 50 km/h | momentum conservation | — | ±2 % |
| Car-to-car, 2:1 mass ratio | post-impact Δv ratio | physics | ±5 % |
| Side pole (if NHTSA side-pole data available) | intrusion trend | report | qualitative |
| Static stability factor | T/2H | cited/computed | ±3 % |
| J-turn rollover (if SSF suggests possible) | tip-up threshold | consistent with SSF | qualitative |

- **Crash report card** with **pulse plots: our CoG deceleration trace against the NHTSA trace**, sent to you.
- Calibration knobs: only zone force–crush curve parameters (logged).

## Your play-test checklist
1. Drive into the proving-ground wall at 30, 60 and 100 km/h. Compare the damage and look at the crush.
2. Hit a lamp post, a small tree, and then a big tree.
3. Bang a front corner on a kerb hard and feel the car pull afterwards.
4. Damage the radiator, keep driving, and watch the warnings through to a seized or blown engine. Then confirm it won't start.
5. Read the crash report card (pulse plots).

## Exit criteria
- [ ] Every branch merged and the crash report card green.
- [ ] Phase 7's 17-row regression is still green (crash work must not alter handling when undamaged).
- [ ] `Docs/Physics/08-crash.md` is complete.
