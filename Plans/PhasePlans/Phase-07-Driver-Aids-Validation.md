# Phase 7: Driver aids & full handling validation

**Status:** ⏳ · **Depends on:** Phases 4, 5, 6 · **Unlocks:** Phases 8, 12

## Goal
Implement the electronic chassis systems of a modern car (**ABS, EBD, BA, TCS, ESC**, plus launch control and auto-blip) the way real ones work:
- **Sensors:** they read only signals a real car has (wheel speeds, yaw rate, lateral and longitudinal acceleration, steering angle, pedal positions).
- **Actuators:** they act only through real actuators (the Phase 5 brake modulator and the engine ECU).

Then run the **full validation suite** and freeze the 911 handling model. Design notes go in `Docs/Physics/07-aids.md`.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 7.1 | `feat/phys-sensors-estimator` | Virtual sensors and vehicle-speed and slip estimator | M |
| 7.2 | `feat/phys-abs` | Slip-target ABS with surface adaptation | M |
| 7.3 | `feat/phys-ebd-ba` | Electronic brakeforce distribution and brake assist | S |
| 7.4 | `feat/phys-tcs` | Traction control: torque cut plus brake-based | M |
| 7.5 | `feat/phys-esc` | Yaw-rate stability control | L |
| 7.6 | `feat/phys-launch-autoblip-presets` | Launch control, auto-blip, assist presets | S |
| 7.7 | `feat/phys-validation-suite` | Full report card, one command | M |

> The approved plan's `feat/phys-abs-tcs` is split into separate ABS, EBD/BA and TCS branches for the one-feature rule.

---

## 7.1 `feat/phys-sensors-estimator`
- **Virtual sensors** sampled at a realistic ECU rate (100–200 Hz, configurable), with small noise and quantisation:
  - Wheel-speed sensors (tone ring, 48 teeth, quantised)
  - Yaw-rate sensor, lateral and longitudinal accelerometers
  - Steering-angle sensor, brake-pressure sensor (master cylinder), pedal positions
- **Estimator** (what the ECU believes):
  - **Vehicle reference speed** comes from wheel speeds (non-driven wheels when accelerating, the fastest wheel when braking) fused with longitudinal acceleration integration (simple complementary filter).
  - Per-wheel **slip estimate** and **friction-utilisation estimate**.
  - **Surface μ estimate** from recent peak slip events.
- Aids **never read the ground truth** from the sim. This is what makes them behave like real systems, including their limits on ice or on a jump.

**Tests:** on dry braking the estimated vehicle speed error is under 3 %, and the estimated μ converges within 1 s on ice versus asphalt.

**As built** (Docs/Physics/13-aids.md, as `07-aids.md` is the turbo): 250 Hz ECU; wheel speeds on the static rolling radius, accelerometers reading specific force; reference speed from the wheels fused with the accelerometer; μ from the acceleration during slip events. 2.3 % worst speed error in a firm stop; μ 0.92 on asphalt and 0.09 on ice 1 s into a stop. Noise and tone-ring quantisation are left out to keep runs deterministic. Aid switches live in `FDSVehicleInputs` (`bABS`, `TCSMode`).

## 7.2 `feat/phys-abs`
- Per-wheel state machine (classic Bosch-style phases): **Increase → Hold → Dump → Hold → Reapply (stepped)**.
  - Thresholds on estimated slip and wheel deceleration (−a and +a thresholds).
  - Cycle frequency emerges at ~6–15 Hz from the modulator pressure rates (not hard-coded).
- **Surface adaptation:** the target slip and reapply ramp adapt to estimated μ. On gravel a higher slip is allowed, since a gravel wedge helps stopping. On ice, softer reapply.
- **Select-low on the rear axle** for stability (standard practice) and individual control at the front.
- **Split-μ yaw moment build-up delay (GMA)** at the front, so the car doesn't spin on split-μ braking.
- Feedback: pedal pulse to FFB and rumble (Phase 9), the ABS lamp flashing on activation (Phase 12 cluster), and ABS faults from damage (sensor destroyed in a crash → ABS off plus a warning light).

**Tests**
- **100–0 km/h with ABS** gives the **cited stopping distance ±5 %** (final braking validation).
- Steering while braking keeps the car turning (locked wheels don't).
- **Split-μ stop** (left wheels on ice, right on asphalt): the car stays within a 3.5 m lane with the driver robot's correction limited to 90° steering (based on the ECE R13-H split-μ spirit).
- Gravel stopping with ABS beats ABS-off threshold braking by less on gravel than on asphalt (loose-surface behaviour).

**As built** (Docs/Physics/13-aids.md): Off → Dump → Hold → Reapply (0.8 of the lock pressure, then a μ-scaled ramp) on the estimated slip and wheel deceleration; select-low rear. 60–0 mph at full pedal 39.3 m (0.93 g) against 47.0 m threshold braking; with a quarter of the wheel the car turns 43.8° in 1.5 s against 0.7° locked. **Open:** the tested 29.9 m needs ~1.23 g; LMUX stays 1.0 (see the carried-in item). Not built: surface adaptation, split-μ yaw-moment delay (and its test), the gravel test, pedal pulse, lamp and faults.

## 7.3 `feat/phys-ebd-ba`
- **EBD:** before ABS engages, it limits rear line pressure so rear slip ≤ front slip (minus margin). This replaces a fixed proportioning valve.
  - It adapts automatically to load: fuel level, and a "passenger/luggage" mass setting used in the laden test.
  - Corner-dependent: it reduces inner-rear pressure in braking-in-turn.
- **Brake Assist (BA):** detects an emergency stop when pedal application rate exceeds a threshold and pedal travel exceeds a minimum. It builds pressure to the ABS threshold via the modulator boost, until the pedal is released below a threshold.

**Tests**
- Unladen versus **laden (+200 kg in the rear)** stop: the rear never locks first in either case, and the stopping distance difference is within the expected physics.
- Panic-stop robot input (fast, but only 60 % pedal) with BA gives near-full deceleration; with BA off it doesn't.

## 7.4 `feat/phys-tcs`
- **Engine intervention:** when estimated driven-wheel slip exceeds the target (μ-adaptive), retard ignition (fast, partial) then close the throttle (slower, deeper). The torque request goes to the Phase 4 ECU.
- **Brake intervention (EDL/ABD-style):** brake the spinning driven wheel via modulator *boost* to transfer torque across the diff (electronic diff lock), with brake-heat limits.
- **Modes:** On (tight slip target), **Sport** (more slip allowed, about 10–15 %), and Off (ESC still decides; see 7.5).

**Tests**
- **Wet launch:** with TCS On, 0–60 km/h on wet asphalt is quicker and wheelspin stays under target. With TCS Off: big wheelspin and a slower run.
- Split-μ pull-away: EDL braking lets the car pull away; with EDL off, the ice wheel just spins.

**As built** (Docs/Physics/13-aids.md): ignition cut by a PI law on the driven wheels' slip (the least-slipping wheel below 40 km/h, the most above), and EDL through the modulator's Boost below 40 km/h, both corrected for the turn's geometry by yaw rate. Split-ice 3 s pull-away 34.6 km/h against 10.6 km/h. Wet 0–60 km/h: no quicker (3.83 s both ways; the wet `.tir` gives about its peak force spinning) but mean slip 0.18 against 2.64. Dry 0–100 km/h 3.91 s (was 4.20 s without TCS). **Open:** 0–160 km/h 8.67 s against 9.2 s, rechecked after Phase 6 aero. Sport mode targets 0.18 slip; the throttle stage and the lamp are not built.

## 7.5 `feat/phys-esc`
- **Reference yaw rate** from a **linear bicycle model** using the car's understeer gradient (measured in Phase 5): `r_ref = V·δ/(L + K_us·V²)`, limited by `μ_est·g/V`.
- **Sideslip estimate** β from integrating lateral dynamics, with a drift-corrected observer.
- **Control:**
  - **Oversteer** (r > r_ref + band, or β large): brake the **outer front** wheel.
  - **Understeer** (r < r_ref − band): brake the **inner rear** wheel and reduce engine torque.
  - Gain scheduling by speed; dead-bands so it doesn't intrude in normal driving.
- **Modes** (matching how real Porsches behave): On / **Sport** (wider bands, PSM Sport-like) / **Off** (fully off, mirrors the real "PSM off"; the plan keeps the real-world fact that ESC re-engages under hard braking in some modes as a data flag).
- **ESC lamp** flashes when intervening; fault mode when sensors are damaged.

**Tests**
- **FMVSS 126 sine-with-dwell** (the official US ESC test): the robot steers at 0.7 Hz with a 500 ms dwell at increasing amplitudes from 80 km/h.
  - Pass criteria from the standard: yaw rate at 1.0 s after steer completion ≤ 35 % of peak, and at 1.75 s ≤ 20 % of peak.
  - Lateral displacement ≥ 1.83 m at 1.07 s.
  - With ESC Off the car should **fail** (showing the test is real).
- **ISO 3888-1 double lane change** at increasing entry speed: ESC On gets through at a higher speed without hitting cones.

## 7.6 `feat/phys-launch-autoblip-presets`
- **Launch control** (Sport Chrono-style): with the brake held and throttle pressed, rpm holds at the launch rpm. Releasing the brake modulates the clutch slip, with TCS at its launch slip target.
- **Auto-blip:** downshift rev-matching for H-pattern users (the PDK already does this).
- **Assist presets:**

| Preset | ABS | EBD/BA | TCS | ESC | Steering assist | Braking assist |
|---|---|---|---|---|---|---|
| Sim | On (real car) | On | Off | Off | Off | Off |
| Realistic (default) | On | On | On | On | Off | Off |
| Sport | On | On | Sport | Sport | Off | Off |
| Assisted | On | On | On | On | Gamepad counter-steer help | Off |
| Arcade | On | On | On | On | Strong | Auto-brake to suggested speed |

Arcade assists act as **driver inputs**. Physics is never altered.

**Tests:** a launch beats a no-launch-control 0–100 time and doesn't exceed the cited time by more than 5 %; each preset sets the expected flags.

## 7.7 `feat/phys-validation-suite`
- `Tools/run_validation.ps1` runs every manoeuvre in `Tools/Tests/manoeuvres/` on the proving ground, collects telemetry, and builds **`Saved/Reports/report_card.md` plus PNG plots**.
- It's also run by `run_tests.ps1 -Filter DriveSim.Validation` and gates merges for any physics-touching branch from here on.
- **Full table** (targets cited in `Docs/Reference/911-carrera-992.md`):

| # | Test | Target source | Tolerance |
|---|---|---|---|
| 1 | 0–100 km/h | manufacturer / magazine | ±5 % |
| 2 | 0–200 km/h | manufacturer / magazine | ±5 % |
| 3 | ¼ mile time / trap | magazine | ±5 % / ±3 % |
| 4 | Top speed | manufacturer | ±2 % |
| 5 | Coastdown road-load curve | EPA Test Car List | ±5 % |
| 6 | 100–0 km/h, ABS | magazine | ±5 % |
| 7 | Skidpad steady-state g | magazine | ±5 % |
| 8 | Slalom average speed | magazine (if available) | ±5 % |
| 9 | ISO 3888 lane-change max speed | plausibility vs class | range |
| 10 | FMVSS 126 sine-with-dwell | regulation criteria | pass/fail |
| 11 | Static stability factor T/2H | computed from cited track and ⚠ CoG | ±3 % |
| 12 | ABS split-μ stop | stays in lane | pass/fail |
| 13 | EBD laden vs unladen | rear never locks first | pass/fail |
| 14 | TCS wet launch | slip under target, faster than off | pass/fail |
| 15 | WLTP-phase consumption | WLTP | ±10 % |
| 16 | Per-gear top speeds | ratios | ±2 % |
| 17 | Parked on 20 % grade | < 1 cm/min | pass/fail |

- After merging, the **911 handling model is frozen**. Any later change to physics code must keep all 17 rows green (regression gate).

## Your play-test checklist (this is the big physics sign-off)
1. Drive the proving ground and a few laps of the oval on each assist preset.
2. Turn everything off (Sim) and try to drift on the skidpad, then turn ESC back on and feel it catch you.
3. Do a split-μ stop (the ice strip) at 100 km/h.
4. Read the full report card I send (17 rows).
5. **Approve the feel.** From here on, physics only changes if a test or you ask for it.

## Exit criteria
- [ ] Every branch merged and **all 17 report-card rows green**.
- [ ] You've approved the feel. The 911 data file is tagged `v1-validated`.

## Carried in from Phase 5.4
- **Longitudinal grip calibration (LMUX).** Threshold braking without ABS stops from 60 mph in 46.9 m against the tested 29.9 m (with ABS); the tyres' longitudinal peak is about 1.0 (LMUX 1.0), which also gives the published 0-100 km/h (with traction control). With ABS and TCS in, calibrate LMUX against both together: the ABS stop within 5 % of 98 ft and the TCS launch within 5 % of 4.1 s. If one value cannot meet both, record why (tyre data, test surface, the proxy car) in Docs/Physics/12-chassis.md.
  - **7.2:** with ABS, LMUX 1.0 stops in 39.3 m; LMUX ~1.3 would fit the 29.9 m but takes 0–100 km/h to 3.83 s against the published 4.1 s. LMUX stays 1.0 (the `.tir`) and the stop row stays open: a magazine test of a Carrera T on its own tyres against Porsche's figure for this car. Recorded in Docs/Physics/13-aids.md.
  - **7.4:** with TCS the launch is 3.91 s against 4.1 s, so it now wants less grip while the stop wants more. LMUX stays 1.0; both rows are recorded in 13-aids.md.
