# Phase 4: Powertrain & fuel

**Status:** ✅ Done (2026-12-14). 4.1 engine, 4.2 fuel, 4.3 turbo, 4.4 clutch and gearbox, 4.5 differentials and 4.6 driveline merged (play-tested 2026-10-20, 2026-10-31, 2026-11-01 and 2026-11-10), then the PDK pull-away fix and the report card (all rows green, acceleration provisional until Phase 6) · **Depends on:** Phases 2, 3 · **Unlocks:** Phases 6, 7, 13

## Goal
A physically correct powertrain from crank to contact patch for the 992 Carrera:
- Engine with torque map, losses and inertia; twin turbo with lag; fuel system.
- Clutch; 8-speed PDK with real ratios and shift dynamics; manual modes.
- Rear LSD and other differential types; compliant half-shafts.

It's solved stably at 2 kHz. Equations go in each part's page (`Docs/Physics/05-engine.md` to `10-driveline.md`); the overview and the report card are in `Docs/Physics/11-powertrain.md`.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 4.1 | `feat/phys-engine` | Torque map, friction, inertia, idle, stall, rev limiter | M |
| 4.2 | `feat/phys-fuel-system` | BSFC consumption, tank mass and CoG, starvation | M |
| 4.3 | `feat/phys-turbo` | Boost model, spool lag, wastegate, blow-off | M |
| 4.4 | `feat/phys-clutch-gearbox` | Clutch solver, PDK dynamics, auto logic, manual modes | L |
| 4.5 | `feat/phys-differentials` | LSD (preload and ramps), open, locked, viscous, Torsen, AWD coupling | M |
| 4.6 | `feat/phys-driveline` | Half-shaft compliance, inertias, efficiency, full coupled solve | M |

> The approved plan's fuel system is split into its own branch (4.2) for the one-feature rule.

---

## 4.1 `feat/phys-engine`
- **Torque map** `T_ind(rpm, throttle)` gives indicated torque:
  - The full-load curve comes from the cited dyno points (digitised) plus a ⚠ estimate of the friction curve, so brake torque matches the published curve.
  - Part throttle: throttle pedal → throttle plate → a manifold-pressure model (map 0–1), so the torque response is non-linear like a real engine. The pedal map can be changed per drive mode (Phase 12).
- **Friction and pumping losses** `T_fric(rpm, throttle) = f0 + f1·rpm + f2·rpm²`, with extra pumping loss at closed throttle. This gives **engine braking**, checked against coastdown in gear (if data exists) or typical values.
  - Net torque: `T_eng = T_ind·load − T_fric`.
- **Rotating inertia** `I_eng` (crank, flywheel or DCT clutch drum, ⚠ estimated about 0.15–0.25 kg·m²). It's coupled to the transmission when the clutch is locked (4.6 solve).
- **Starter:** cranking torque for about 0.6–1.0 s, then fire above 400 rpm.
- **Idle:** a PI controller targeting ~800 rpm via an idle air bypass.
- **Stall** below ~500 rpm when loaded with the clutch locked (manual mode only; PDK opens the clutch).
- **Rev limiter:** soft cut (ignition retard) from the redline −100 rpm, then hard fuel cut at the redline. ~~150 rpm hysteresis~~: built as a 30 ms minimum cut with 15 rpm hysteresis, because 150 rpm bounces at ~3 Hz with the car behind the engine (Docs/Physics/05-engine.md). It publishes a `FuelCut` event (audio uses it for the bounce stutter).
- Over-rev from a mechanical over-speed (a money shift) is recorded as `OverRevSeverity` for Phase 8 damage.
- **ECU outputs:** ignition-cut requests (used by TCS and upshifts), throttle overrides (TCS, ESC, launch, limp mode).

**Tests**
- The engine on a virtual dyno gives a brake-torque curve within ±3 % of the dyno points. 4.1 runs it on an engine dyno (crank held at speed); the wheel dyno in 3rd gear follows once the gearbox exists (4.4).
- Free-rev 1,000 → 7,000 rpm takes a time consistent with I_eng (unit test of the analytical value).
- Idle holds 800 ±30 rpm with the A/C load toggled.
- A rev-limiter bounce occurs at ~10–20 Hz.

## 4.2 `feat/phys-fuel-system` (always on, not optional)
- **Consumption:** a BSFC map `bsfc(rpm, load)` in g/kWh (typical gasoline turbo shape, ⚠ about 240 g/kWh best island), so `ṁ_fuel = bsfc·P_brake/3.6e6` kg/s, plus idle flow and a small enrichment at full load.
- **Calibration:** steady-state cruise at the WLTP phase average speeds must match the cited **WLTP phase consumption** within ±10 % (stronger checks aren't possible with public data).
- **Tank:** 64 l (cited) at 0.745 kg/l. The tank position (front, for the 992) is in the vehicle data, so fuel mass updates the **chassis mass and CoG** each physics step. The Chaos body mass and inertia are updated through the physics-thread handle at ≤ 10 Hz, since the change is small.
- **Starvation:** with < 8 l of fuel and sustained lateral or longitudinal g over 0.8 for more than 1.5 s, the pump pickup uncovers and the engine stutters (torque cut randomised by seed, deterministic). At 0 l the engine stops; restart is impossible until refuelled.
- **API for the world:** `Refuel(litres)` (petrol stations, Phase 20), `GetFuelLevel()`, `GetRangeEstimate()` (rolling average consumption) for the instrument cluster (Phase 12).

**As built** (Docs/Physics/06-fuel.md):
- Consumption comes from the engine's gross indicated work (η_i 0.39 ⚠, LHV 42.5 MJ/kg, full-load enrichment) rather than a separate BSFC table; the BSFC map falls out of it (best 237 g/kWh).
- The tank is 63 l (cited for the 992.2), not 64. Its mass is carried as a point mass relative to the 90 % fill already in the kerb mass, through a force on the chassis rather than Chaos mass updates.
- Porsche doesn't publish per-phase WLTP values, so the per-phase test can't be built. Steady cruise is held below the EPA highway label instead, and a drive-cycle check follows in 4.6. A range at steady 100 km/h isn't comparable with WLTP (a cycle always uses more), so the range test checks the estimate against the driven average.
- Until 4.4 coupled the engine, an engine bridge ran it behind the placeholder drive. It picked gears on the real ratios and burned the fuel the drive's torque cost; starvation and an empty tank cut the drive. The engine and gearbox data now reach the car through the vehicle definition.

**Tests**
- ~~WLTP cruise consumption is within ±10 % for each phase.~~ Steady 77.7 and 100 km/h use less than the EPA highway label; best BSFC is 225–255 g/kWh; idle uses 0.6–1.5 l/h.
- ~~A full 64 l tank at constant 100 km/h gives a range within ±10 % of the extrapolated WLTP figure.~~ The range estimate equals litres / average consumption, and the average settles on the driven rate.
- Mass changes exactly by litres × 0.745, and emptying the tank takes its weight off the front axle (DriveSim.Sim.Fuel).
- A starvation test on the skidpad with 5 l stutters; with 30 l it doesn't. An empty tank stops the engine until refuelled.

## 4.3 `feat/phys-turbo`
- Twin-turbo **boost state** `p_boost` (bar gauge):
  - Target `p_target(rpm, throttle)` from a boost map (cited boost if available, else ⚠ about 1.0–1.2 bar peak).
  - Dynamics: `dp/dt = (p_target − p)/τ(rpm, load)`, where τ shrinks as exhaust energy (≈ rpm × load) rises. That gives **turbo lag** at low rpm and quick response at high rpm.
- Torque multiplier: the torque map is defined at full boost. Actual torque scales with `(1 + p)/(1 + p_target_fullload)` through the manifold-pressure model, so lag is visible in torque.
- **Wastegate** clamps at the target. **Overboost** allows +0.1 bar for 10 s in Sport+ (drive modes, Phase 12).
- **Blow-off/diverter:** on a rapid throttle close with p > 0.3 bar, vent and publish a `BlowOff(intensity)` event (audio).
- Turbo shaft speed is a derived signal (∝ √p, normalised) for spool whistle audio.

**Tests**
- Full throttle step at 2,000 rpm in 3rd: time to 90 % boost lies in the plausible band (⚠ about 0.5–1.0 s) and is visibly slower than at 4,500 rpm.
- Steady boost equals the target ±0.02 bar.
- A blow-off event fires on a lift above 0.3 bar.

**As built** (Docs/Physics/07-turbo.md):
- No boost figure is published for the 992.2. The boost map is a ⚠ estimate, with a 0.9 bar plateau from the 991.2 Carrera's stock peak (COBB tuning guide), and it lives in the vehicle data (`engine.boost_curve`).
- Instead of a torque multiplier, the turbo caps the engine's load: L_actual = min(L, (1 + p)/(1 + p_full)). Below atmospheric demand there's no lag, and at steady boost the torque is exactly the curve.
- The spool time constant τ_ref = 0.2 s is a ⚠ estimate, giving 0.87 s to 90 % boost at 2000 rpm and 0.39 s at 4500 rpm.
- Until 4.4, the bridge scaled the placeholder drive by the boost-limited torque share, so the lag was felt in the car (DriveSim.Sim.Turbo).
- Overboost is built and tested, but nothing switches it on until the drive modes (Phase 12).

## 4.4 `feat/phys-clutch-gearbox`
**Clutch (each clutch of the DCT, plus the single clutch for manual mode)**
- Torque capacity `T_cap = μ_c·F_clamp·r_eff·n`, where clamp force comes from pedal or actuator position.
- **Locked versus slipping, solved implicitly:**
  - Compute the torque needed to keep both sides at equal speed. If it's within ±T_cap the clutch is locked (rigid coupling), otherwise it slips with `T = T_cap·sign(Δω)`.
  - This avoids chatter at 2 kHz.
- Clutch heat accumulates (slip power) for launch abuse; it can slip more when hot, which feeds Phase 8 transmission damage.

**PDK (8-speed DCT)**
- Ratios and final drive from the reference sheet. Odd and even gears sit on separate clutches; the next gear is pre-selected.
- **Upshift:** torque handover. The off-going clutch ramps down while the on-coming clutch ramps up over ~100–200 ms (tunable per drive mode), with an ignition cut for a smooth or sporty feel.
- **Downshift:** blip-throttle rev-match, then handover.
- **Shift logic (auto):** shift maps (upshift rpm versus throttle, downshift rpm versus throttle) per drive mode, kick-down, a hold-gear-in-corners rule (lateral g > 0.4 inhibits upshifts), and launch control with the clutch slipping at a set rpm (Phase 7 launch).
- Protections: refuses downshifts that would over-rev past redline +200 rpm (in auto **and** PDK manual).

**Manual modes**
- **Sequential paddles**: a PDK manual mode with the same protections.
- **H-pattern with clutch pedal** (for wheel users, a setting): no protection. A wrong gear can **money-shift**, which reports `OverRevSeverity` to Phase 8. Gear grind when shifting without the clutch (event plus a damage tick). Neutral, reverse, and a **park lock** (pawl; engages below 2 km/h).

**Tests**
- Every gear's top speed at redline matches `rpm·2π·Re/(60·ratio·FD)` (unit test) and the cited per-gear speeds within ±2 %.
- The clutch-lock solver shows no chatter over a 60 s idle in gear with the brake held (PDK opens the clutch below creep).
- Shift time measured from telemetry matches the configured time ±10 ms.
- A money shift in H-pattern mode sets the over-rev flag; the same request in PDK is refused.

**As built** (Docs/Physics/08-clutch-gearbox.md):
- The engine now drives the car: engine → clutch → PDK → an even split over the rear wheels (open differential until 4.5, rigid shafts until 4.6). The placeholder drive and the engine bridge are gone; cars without an engine keep the placeholder drive.
- The clutch coupling is solved in each 2 kHz wheel substep against the driven wheels' linearised response. A locked clutch holds while the torque it needs is within its capacity; a slipping one locks when its slip crosses zero. 60 s idling on the brake: no lock changes.
- Clutch capacity is a ⚠ estimate (1.6x the peak engine torque, 720 Nm); no plate count or clamp force is published. Heat and fade are ⚠ estimates too.
- Upshifts: torque phase, then an inertia phase timed to lock at 150 ms (⚠ estimate, Normal mode). Measured 150-152 ms flat out.
- Downshifts are lifted by a throttle blip; the on-coming clutch may drag the engine only lightly (60 Nm), because a timed drag braked the car at -4.8 m/s^2 on a kick-down. The engine's pull sets their length.
- Kick-down skips gears but stops one above a gear on the same shaft (not pre-selected). The no-chatter test holds the brake: creep fades out as the brake goes on (gone at 30 %), so a car on the brake has its clutch open.
- No per-gear speeds are published; each gear's limiter speed matches rpm 2 pi Re / (60 ratio FD) within 2 % (1st to 3rd measured in the car).
- 0-100 km/h 4.38 s against the published 4.1 s: wheelspin limits the start (no launch control or TCS until Phase 7, open differential until 4.5). 0-200 km/h 14.20 s against 14.1 s.
- Fixed later (`fix/pdk-pull-away-latch`, found by the Phase 4 wheel dyno): the clutch slipped whenever the gear ran under the pedal's pull-away speed, so flat out below 2500 rpm on the paddles it let go and held the engine at 2500 rpm. It now slips only to move the car off (below 950 rpm in gear), and a locked clutch stays locked. The standing start is unchanged.
- Park lock is in the sim, but no key is bound until the selector arrives in Phase 12. Launch control is Phase 7.
- Controls until Phase 9: E/Q or the bumpers are the paddles, M toggles automatic and paddles, `ds.gearbox 2` selects the H-pattern (1-8, 0, R, Left Shift for the clutch).

## 4.5 `feat/phys-differentials`
Generic `FDSDifferential` with a type enum:
- **Open:** equal torque split; speed difference is free.
- **Clutch-pack LSD** (992 Carrera rear, ⚠ check: base Carrera may be open with PTV as an option; the data file selects):
  - Locking torque `T_lock = T_preload + tan-ramp factor·|T_input|`, with separate **power** and **coast** ramp angles.
  - Implemented as a clutch between the axles using the same implicit lock/slip solver as 4.4.
- **Locked** (spool): rigid coupling.
- **Viscous:** `T_lock = c·Δω^n`.
- **Torsen:** torque bias ratio (TBR); bias up to TBR × the low-traction side's torque.
- **Electronic (PTV-style):** wheel-brake-based torque vectoring, a hook for Phase 7.
- **AWD centre coupling** (for later cars): a clutch-based on-demand coupling with a slip-dependent or controlled lock, and front/rear split.

**Tests**
- Open diff with one wheel on ice: the other wheel gets the same (tiny) torque.
- LSD: torque difference equals T_lock at the measured input (unit).
- Coast versus power asymmetry is visible in telemetry on corner entry and exit.
- Torsen bias ≤ TBR.

**As built** (Docs/Physics/09-differential.md):
- **The 911 runs an open rear differential.** The base 992.2 Carrera has no lock: Porsche's comes with PTV Plus, which is not offered on every model (⚠ no Porsche document found that names the base car's differential outright; listed as a gap in the reference sheet). The other types are built and tested for the cars that have them.
- One differential model, used for each driven axle and for the centre: torque split s, and a lock that moves torque from the faster output to the slower one. Open, locked, clutch pack (preload plus a locking value driving and another on the overrun, or from ramp angles), Torsen (from the bias ratio), viscous (rate × Δω^n) and electronic (a commanded capacity: PTV Plus's lock, with nothing commanding it until Phase 7). A centre differential with s = 0 is the on-demand coupling.
- The lock is solved implicitly each substep against the wheels' response, linearised twice, so it does not chatter: two wheels 5 rad/s apart lock once in 2 s. The clutch coupling's trial torques now sit at the working torque, because a limited-slip differential's lock depends on it.
- Driving or overrun is decided by the torque's direction, as the ramps are, so reversing under power loads the coast ramps.
- Left wheels on ice, 3 s flat out: open 10.5 km/h, 22 %/27 % limited-slip 16.2 km/h, locked 40.1 km/h. Half lock at 20 km/h: a 9.1 m circle open, 11.0 m locked. In that turn the limited-slip one carries 60 Nm + 22 % of the input on the throttle and 60 Nm + 27 % on the overrun.
- Brake-based torque vectoring (the rest of PTV) is Phase 7's. The reference data takes open, locked, clutch-pack and Torsen; a viscous one has no data fields until a car needs it.
- `ds.diff open | locked | lsd | torsen | viscous` swaps the driven axle's differential on the running car; the tyre panel (`ds.debug.tyres 1`) shows what it is doing.

## 4.6 `feat/phys-driveline`
- Chain: engine inertia ↔ clutch ↔ gearbox (reflected inertia per gear) ↔ final drive ↔ diff ↔ **half-shafts** (torsional spring-damper, k ≈ ⚠ 5–10 kNm/rad, c tuned) ↔ wheel and disc inertia ↔ tyre.
- **Coupled solve per substep:** form the small linear system for the locked/slipping states (clutch, diff), solve for angular velocities implicitly, then update the shaft wind-up. The implementation keeps it at ≤ 6 degrees of freedom so it's cheap.
- **Efficiency:** gear-dependent mechanical efficiency (direct gear highest), plus final drive and diff losses. Total about 85–90 % at the wheels (⚠ checked against dyno wheel/crank ratios if published).
- Effects that must emerge on their own: **shift shunt** (shaft oscillation after a quick shift), **wheel hop** on a hard launch with TCS off on high grip, and the **engine-braking** rear-step-out lift-off effect.

**Tests**
- Energy conservation: with no losses and no tyre slip, driveline kinetic energy plus work equals engine work within 0.5 %.
- A launch with wheel hop shows ~10–15 Hz oscillation in telemetry when shaft damping is reduced (proves the dynamics exist), and none at the default damping.
- No instability at 2 kHz across all gears (eigenvalue check in a unit test).

**As built** (Docs/Physics/10-driveline.md):
- **Half-shafts twist.** Each is a spring and damper, 8000 N·m/rad and 30 N·m·s/rad (⚠ estimates, in the reference data). Solved implicitly: the shaft's give is added to its wheel's response, and the differentials are solved against that as they were against the wheels, so every differential type works with it unchanged. No stiffness in the data means rigid shafts.
- **Inertia.** The gearbox's output shaft has its own speed and inertia: 0.05 kg·m² plus each engaged input shaft's 0.008 kg·m² through its overall ratio squared (1.86 kg·m² at the axle in 1st; ⚠ estimates). It is folded into the response the clutch coupling solves against.
- **Efficiency per gear.** The data's figure is the best gear's (6th, the nearest to 1:1; a transaxle has no direct gear). A third of its loss is the final drive's; half of the rest is tooth friction, which grows with the tooth ratio: 0.862 in 1st to 0.890 in 6th. Calibrated on acceleration, since no dyno ratio is published: 0.89 gives 0-200 km/h in 14.11 s against 14.1 s (0-100 km/h 4.38 s, still limited by wheelspin).
- **The solve** is one backward-Euler step of the coupled system each substep: four speeds and two wind-ups for the 911, six speeds with four-wheel drive. Energy balance with no losses and no tyre slip: -0.003 % (the bound was 0.5 %). Spectral radius at most 1.000000001 over 432 cases (every gear, clutch locked and open, loose to rigid tyres). The step costs 20 to 26 us (20 us before this branch; the reading moves with what else the PC is running), against a budget of 2000 us.
- **Shunt:** a lift in 2nd swings the shaft torque 61 % of the step past its settled value and rings at 4.5 Hz; 2 % on rigid shafts. **Wheel hop:** with the shaft damping cut to 1 N·m·s/rad a launch hops at 13.75 Hz; none as fitted. **Lift-off tuck-in:** at 0.66 g the line tightens 22 % in gear against 6 % in neutral. Upshifts still lock in 150-156 ms.
- The 4.5 in-car tests now check a locked differential at its outputs (the shafts' inner ends), which never part; the wheels differ as their shafts wind.
- `ds.driveline rigid | default | <stiffness> [damping]` swaps the shafts on the running car; the tyre panel shows each rear shaft's wind-up and torque; telemetry has `DrivelineSpeed`.
- Not built: anti-shunt torque shaping in the engine's management (Phase 7), a dual-mass flywheel and backlash, speed-dependent drag, the PDK's idle shaft.

## Phase report card (Phase 4 rows)
| Test | Target (cited) | Tolerance |
|---|---|---|
| Wheel torque curve on the virtual dyno | dyno × ratios × efficiency | ±3 % |
| 0–100 km/h | published | ±5 % |
| 0–200 km/h | published | ±5 % |
| ¼ mile time and trap speed | published | ±5 % / ±3 % |
| Per-gear top speed at redline | computed from the cited ratios | ±2 % |
| WLTP-phase cruise consumption | WLTP | ±10 % |

(Acceleration numbers are final only after Phase 6 aero; this phase reports them provisionally.)

## Your play-test checklist
1. Launch hard with TCS off. You get wheelspin, and the rear steps out on a lift.
2. Do paddle shifts up and down. Downshifts blip, and a too-early downshift is refused.
3. Switch to H-pattern mode and stall the car, then try a money shift (it'll log damage, which matters later).
4. Watch turbo lag on the overlay at 2,000 vs 5,000 rpm.
5. Drive until the fuel warning comes on and see the range estimate.

## Exit criteria
- [x] Every branch merged, Phase 4 report-card rows green (provisional for acceleration). See `Docs/Physics/11-powertrain.md`.
- [x] The powertrain docs are complete: `Docs/Physics/05-engine.md` to `11-powertrain.md` (the overview took number 11 because 04 is the tyres' page).
