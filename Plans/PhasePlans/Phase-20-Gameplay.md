# Phase 20: Gameplay loop & economy

**Status:** ⏳ · **Depends on:** Phases 18, 19 (and 8, 10, 12, 15) · **Unlocks:** Phase 21

## Goal
Turn the sandbox into a game:
- Races with ghosts.
- AI drivers that use **the same physics as you**.
- Living traffic that uses real signals and lights.
- Horizon-style skills.
- An **economy where fuel, repairs (including blown engines) and towing cost money**, with all car condition persisting in the save.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 20.1 | `feat/game-save-system` | Save architecture, car condition persistence, versioning | M |
| 20.2 | `feat/game-race-system` | Event definitions, start, checkpoints, timing, ghosts, results | L |
| 20.3 | `feat/game-ai-drivers` | Racing-line optimiser plus AI controller on full physics | L |
| 20.4 | `feat/game-traffic` | Mass Traffic integration, rules, signals, physics LOD | L |
| 20.5 | `feat/game-skills-speedtraps` | Skill chains, speed traps and zones, danger signs | M |
| 20.6 | `feat/game-economy-services` | Credits, fuel payment, repair shop, tow truck, tyres | M |
| 20.7 | `feat/game-free-roam` | Free-roam loop, discovery, festival hub, collectibles | M |

> `feat/game-save-system` is moved to the front because every other feature persists state through it.

---

## 20.1 `feat/game-save-system`
- `UDSSaveGame` (versioned with migration functions), with these parts:
  - **Profile:** credits, settings, unlocks, discovered locations, records.
  - **Garage:** each owned car with **tuning overlay, paint, mileage, fuel level, tyre wear, pad wear, battery state, full `FDSDamageState`** (zones, crush lattice, detached parts, engine condition such as Seized/Blown, mechanical faults) and its **world location** (where you left it).
- Autosave on events (race end, repair, garage) and every 2 minutes; 3 rotating slots for safety.
- The game should never lose the "your engine is blown" state by quitting.

**Tests:** round-trip every field; a version-N save loads in N+1 (migration test); corruption fallback to the previous slot.

## 20.2 `feat/game-race-system`
- **Event data** (`Data/Events/*.json`): type (sprint, circuit, point-to-point, drag on the airfield, time trial), route (road-graph edges plus checkpoints), laps, rolling or standing start, time of day and weather (optional forcing), traffic on/off, opponent class and count, entry fee and rewards, and allowed assists.
- **Flow:** start-line marker in the world (drive into it), preview, grid placement (respawns the player and AI), countdown with lights, race, results, rewards.
- **Timing:** checkpoints are volumes; lap time to 1 ms from physics step time (not frame time); sector splits; personal bests.
- **Cutting penalties:** off-route checks against the road-graph corridor, with time penalties.
- **Ghost:** your best run is recorded via the Phase 10 replay format and played as a translucent car, with a delta timer on the HUD.
- **Reset to track:** respawn on the road graph behind the last checkpoint (with a time penalty), never mid-air.
- **Rolling start:** AI and player are paced by a target speed until the line.

## 20.3 `feat/game-ai-drivers`
- **Racing line (offline, per event route):** `Tools/AI/racing_line.py`:
  - Minimum-curvature optimisation within road edges (quadratic programming on lateral offsets), then a **speed profile** from the car's **g-g envelope**, measured from the Phase 7 validation (forward-backward pass with acceleration and braking limits plus aero).
  - Output: `Data/Events/<event>.line.json`.
- **AI controller on full physics:** the AI car is the same `ADSVehiclePawn` with the same physics model (simplified physics LOD only when far away, 17.5).
  - Inputs: throttle, brake and steer from a **pure-pursuit plus PID** controller following the line, with speed tracking and **slip awareness** (backs off when tyre utilisation exceeds its skill limit). It uses the real gearbox in auto.
- **Skill parameters:** cornering utilisation (0.85–0.99 of grip), braking-point accuracy, mistake rate (random small errors), aggression (overtaking willingness), and reaction time.
- **Racecraft:** overtaking lanes (offset lines), defending, collision avoidance (sensor cones), drafting (uses Phase 6 slipstream), and recovery after spins (reverse and rejoin).
- **Rubber-banding:** optional, a mild skill modulation only (never physics cheats), and off in "Sim" difficulty.

**Tests:** the AI at skill 1.0 laps the proving-ground oval within 3 % of the theoretical optimum; 8 AI cars complete a race without stuck cars; no AI uses physics advantages (code review plus an assert that AI cars use the same params).

## 20.4 `feat/game-traffic`
- **City Sample Mass Traffic** on ZoneGraph lanes (city) plus generated lanes from the road graph (countryside).
- **Rules:** traffic lights (14.5 timings), stop and give-way at junctions, speed limits (graph), lane changes with **indicators** (Phase 12.3 logic on traffic cars), brake lights, headlights at night and in rain, and hazards when broken down.
- **Physics LOD:**
  - **Far:** Mass kinematic (cheap).
  - **Near (< ~150 m):** promoted to a full `ADSVehiclePawn` with simplified physics (fewer substeps), so crashes are real (Phase 8 damage, momentum).
  - **Close (< 40 m):** full physics.
- **Reactions:** brake for the player, honk, swerve within limits; after a crash, stop with hazards on.
- **Density** by time of day, area, weather and scalability (Phase 17).
- Traffic vehicles: City Sample cars plus licensed real cars where the roster allows.

**Tests:** 200 traffic agents within budget (Mass ≤ 2 ms; promoted cars ≤ 2 ms physics); no deadlocks at a 4-way junction over 30 minutes (soak test); traffic obeys red lights.

## 20.5 `feat/game-skills-speedtraps`
- **Skills** with a combo multiplier and chain timer:
  - **Drift** (slip angle > 15° at > 40 km/h; score ∝ angle × speed × time).
  - **Near miss** (passing traffic within 1 m at > 80 km/h).
  - **Air** (all wheels off the ground > 0.5 s; scored by distance).
  - **Drafting** (time in a slipstream), **clean racing**, **wreckage** (breakable props, Phase 8.7), and **burnout**.
  - **Crashing breaks the chain.**
- **Speed traps** (measured speed at a point), **speed zones** (average over a section), **danger signs** (jump distance from ramps), with leaderboards (local).

## 20.6 `feat/game-economy-services`
- **Credits:** earned from races, skills and traps. Spent on fuel, repairs, tows, tyres, cars (Phase 21), paint and tuning parts (optional).
- **Fuel** (Phase 4.2 plus 19.5): price per litre (station-specific); the pump meter; pay.
- **Repair shop** (15.6 plus 19.5):
  - Inspection gives an **itemised quote** from `FDSDamageState`: body panels by zone and crush, detached parts, glass, lights, radiator, suspension per corner, steering rack, gearbox, tyres and rims, brakes, and **engine: misfire repair / head gasket / full rebuild or replacement for Seized or Blown**.
  - Choose items to repair; a repair time (time skips, or the car is ready later and you walk around).
  - Prices are scaled to real-world part costs for the 992 (a plausible table in `Data/Economy/repair_costs.json`).
- **Tow truck:** call from the infotainment or phone. A **real tow truck drives to you** (traffic AI) and loads the car (attach animation), or a fade-to-black with a time skip (setting). The car is delivered to the chosen repair shop or garage for a distance-based fee.
- **Roadside assistance:** jump-start (12.1 battery), fuel delivery (10 l), tyre change (puncture).
- **Insurance** (optional, light): pay a premium, get repair discounts.

**Tests:**
- Blow the engine (8.5 test), then tow, then repair: the engine runs again and credits are deducted correctly.
- Partial repair leaves the unrepaired items as they were.
- Quote equals the sum of items.

## 20.7 `feat/game-free-roam`
- Start in the **home garage**. Discover roads (fog-of-war on the map), events, petrol stations and shops.
- The **festival hub** has event boards and a showcase.
- Collectibles (signs, viewpoints) and a photo challenge at landmarks.
- A first-session onboarding hook (Phase 21).

## Your play-test checklist
1. Race 3 events against the AI: are they fast and fair, with no cheating?
2. Drive in traffic downtown: lights, indicators, near-miss skill points.
3. Wreck the engine, call the tow truck, pay for the repair.
4. Quit mid-session, reload, and check car damage, fuel and location persisted.

## Exit criteria
- [ ] Every branch merged; soak tests green; Phase 17 benchmark re-run with traffic and AI.
