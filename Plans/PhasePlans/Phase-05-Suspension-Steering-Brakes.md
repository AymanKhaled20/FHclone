# Phase 5: Suspension, steering & brakes

**Status:** 🔨 5.1 suspension and 5.4 brakes merged (2026-12-14; 5.4 ahead of 5.2-5.3 for the MVP, depending on neither) · **Depends on:** Phase 3 · **Unlocks:** Phases 6, 7, 9

## Goal
Replace the placeholder suspension and brakes with:
- **Suspension:** a per-corner model with progressive springs, 4-way dampers, bump stops, anti-roll bars and unsprung mass.
- **Geometry:** kinematic curves, roll centres, anti-dive and anti-squat.
- **Steering:** a full steering system with aligning torque for force feedback.
- **Brakes:** a hydraulic brake system with thermal fade and a **per-wheel modulator**, which every Phase 7 electronic aid acts through.

Equations go in `Docs/Physics/12-chassis.md` (05 is the engine's page).

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 5.1 | `feat/phys-suspension` | Springs, dampers, bump stops, ARBs, unsprung mass | M |
| 5.2 | `feat/phys-geometry` | Kinematic curves, roll centres, anti-dive and anti-squat | M |
| 5.3 | `feat/phys-steering` | Rack, Ackermann, aligning torque, assist, rear-steer option | M |
| 5.4 | `feat/phys-brakes` | Hydraulics, bias, handbrake, disc thermal and fade | M |
| 5.5 | `feat/phys-brake-modulator` | 4-channel hold, dump and boost valve model for the aids | S |

> The modulator is its own branch (5.5) because Phase 7's ABS, EBD, BA, ESC and TCS all depend on it.

---

## 5.1 `feat/phys-suspension`
- **Unsprung mass** per corner (wheel, tyre, hub, brake, ~½ the links, ⚠ estimated ~40–50 kg) is a **1-DOF vertical body** along the suspension axis, integrated at 2 kHz.
  - Unsprung mass sits between the tyre vertical spring (Phase 3) and the suspension spring/damper.
  - This gives real **wheel hop** at ~10–15 Hz and correct kerb and pothole response.
- **Spring:** wheel rate = spring rate × motion ratio². Linear or progressive via a lookup table; preload and ride height.
- **Damper:** 4-way, as a force-versus-velocity lookup with separate **low-speed** and **high-speed** bump and rebound (knee velocity ~0.1 m/s). The damper motion ratio is applied.
- **Bump stops:** progressive (cubic) beyond the bump-stop gap. **Top-out** (rebound stop) and a hard limit with a high-stiffness contact so the wheel never passes through the body.
- **Anti-roll bars:** front and rear, `F = k_arb·(travel_L − travel_R)`, with links via motion ratio. Disconnectable for the 4×4 later.
- **Ride frequencies** are checked in a unit test: ⚠ about 1.5–2.0 Hz front and rear for a sports car, derived from rates in the data (data estimated from published ride height and frequency targets when spring rates aren't published).

**Tests**
- Static ride height ±2 mm of the data.
- Heave and pitch natural frequencies from a free-response test fall in the data range.
- A 10 cm drop: the body settles with the configured damping ratio (≈0.3 heave).
- Wheel hop is present when the damper is removed (proves the unsprung DOF exists).

**As built** (Docs/Physics/12-chassis.md):
- Per-axle suspension, rates at the wheel: 29 / 77 kN/m (1.64 / 1.83 Hz), 4-way digressive dampers at 30 % (bump) and 50 % (rebound) of critical, progressive bump stops, anti-roll bars of 26 / 13.5 kN/m (~1.8 °/g, 45 % front), unsprung mass 42 / 48 kg. All ⚠ estimates in the reference data, with their methods.
- The wheel is a mass between the suspension and the tyre, solved implicitly with the spring, damper, bump stop and tyre, four sub-steps per physics step (2 kHz) so wheel hop is not numerically damped. With no unsprung mass it is exactly the massless corner of Phases 2-4.
- The body takes the suspension's push plus the wheel's weight along the axis and the tyre's load across it; the push comes from the wheel's momentum.
- Ride height within 0.4 mm of the data; heave 1.64 Hz with 0.23 of critical damping; quarter-car body and wheel-hop frequencies match their formulas; wheel hop dies with the dampers and rings without them.
- Knock-on: the puncture's pull direction is no longer asserted (the bars shift load off the flat corner; a flat's sidewall losses wait for Phase 8), the soft-shaft launch hops at 10 Hz, and the limited-slip differential's overrun test needs fewer slipping steps.

## 5.2 `feat/phys-geometry`
- 992: **MacPherson strut front, multi-link rear**, modelled as **kinematic curves** rather than solving links.
  - Per corner, versus travel (lookup): camber, toe, track change, caster, and the contact point lateral shift.
  - Plus static camber, toe and caster settings (exposed for Phase 18 tuning).
- **Roll centre heights** (front and rear, varying with travel) split lateral load transfer into a **geometric** part (through the links, instant) and an **elastic** part (through springs and ARBs, delayed). Lateral tyre forces are applied at the roll-centre height for the geometric component.
- **Anti-dive (front) and anti-squat (rear)** percentages, so longitudinal load transfer partly goes through links. This sets pitch under braking and acceleration.
- Camber gain feeds the tyre camber in the MF model (Phase 3), and the toe change gives **bump steer** and **roll steer**.

**Tests**
- Steady-state roll gradient (deg/g) on the skidpad falls in a plausible range (⚠ ~1.5–2.5 °/g for a 911, refined against any published value).
- Pitch under 1 g braking falls in a plausible range.
- Load transfer sum check: ΔFz_total = m·a·h_cg/track within 1 % (statics unit test).

## 5.3 `feat/phys-steering`
- **Rack:** steering-wheel angle → rack travel → wheel angle through the **steering ratio** (variable-ratio table if cited) and lock angle. The 992 has an optional rear-axle steer, so the data flag selects.
- **Ackermann:** a percentage between parallel and 100 % Ackermann, as an inner/outer wheel angle table.
- **Steering column dynamics:** the steering system has inertia, friction and a rack spring (the rack is a 1-DOF body), so steering responds to forces rather than being kinematically forced. This is required for realistic force feedback.
- **Aligning torque at the rack:** `T_rack = Σ_front (Mz_tyre + Fy·mechanical_trail + Fz·kingpin_offset·sin(kingpin)…)`.
  - Mechanical trail comes from caster and kingpin geometry (5.2).
  - **Pneumatic trail collapses at the grip limit**, so the wheel goes light when the front tyres saturate. This is the key understeer cue in Phase 9.
- **Power assist:** an EPS assist map versus speed and driver torque (lighter when parking, heavier at speed), configurable per drive mode.
- **Rear-axle steer (option):** opposite phase below ~50 km/h, same phase above, up to ±2° (⚠ check against the data).
- **Inputs:** a gamepad sets a target steering angle through a steering controller (assist curves in Phase 9). A wheel provides angle directly, with torque output to FFB.

**Tests**
- Step steer at 100 km/h: yaw rate rise time and overshoot are recorded, checked against the bicycle-model prediction and a plausible range.
- **Understeer gradient** from a constant-radius ramp test falls in the plausible range for a rear-engined car (near neutral, slight understeer).
- Rack torque drops at least 30 % when front slip angle passes its peak (the "light wheel" check).

## 5.4 `feat/phys-brakes`
- **Hydraulics:** pedal force → booster (gain, with brake-assist hook) → master cylinder pressure `p_mc`. Each wheel's line pressure comes through the **modulator** (5.5; pass-through for now) and the proportioning/bias valve.
- **Torque per wheel:** `T_b = p_line·A_piston_total·μ_pad(T_disc)·r_eff·2` (two friction faces).
  - Piston areas and disc diameters from the cited spec (992 Carrera: front 6-piston, rear 4-piston ⚠ check against the data).
- **Bias:** the static front/rear bias valve (adjustable in tuning) gives the base split. EBD (Phase 7) varies it dynamically through the modulator.
- **Handbrake:** an electronic parking brake acting on the rears. On the 992 it's an EPB, so it's not a rally lever by default (setting: "hydraulic handbrake" for drift fun).
- **Disc thermal:** one lumped mass per disc. Heat in = braking power `T_b·ω`; cooling = convective `h(V)·A·(T − T_amb)` + radiative.
  - Pad μ versus temperature: a curve with an operating window (~150–600 °C ⚠). Above it, **fade**: μ falls and pedal pressure rises for the same deceleration.
  - The temperature drives the glowing disc material (Phase 11) and brake smoke.
- **Brake dust and wear:** pad wear accumulates (persistent, repairable) and minimally affects μ.

**Tests**
- 100–0 km/h: stopping distance matches the cited value within ±5 % (with the Phase 7 ABS stub off, so the robot driver uses threshold braking; the final check happens in Phase 7 with ABS on).
- 10 repeated 200→50 km/h stops: disc temperature rises and stopping distance grows measurably (fade).
- The brake-locked wheel stays exactly locked (Phase 2 integrator) with no oscillation.

**As built** (Docs/Physics/12-chassis.md):
- Pedal to line pressure (120 bar at full pedal, 0.03 s lag), caliper torque p·A·μ·r·2 per wheel, a road pad's friction against disc temperature (window 150-500 °C, fading above), one lumped iron disc per wheel heated by the friction power and cooled by speed-dependent convection and radiation. Telemetry fills `BrakePressure` and `DiscTemp`.
- Balance 58 % front at equal pressure, set for the 911's 64 % rear weight. ⚠ bores, disc masses, pad friction and line pressure are estimates in the reference data.
- Fade: ten 200-50 km/h stops take the discs to 617 °C and the last stop 7 % past the best.
- **Open:** threshold braking without ABS stops from 60 mph in 46.9 m against the tested 29.9 m (with ABS). Fitting it with the tyres' longitudinal grip breaks the published launch; Phase 7 calibrates both with ABS and TCS.
- Knock-on: the robot's curved stops and the fuel test's cruise use half the pedal they did.

## 5.5 `feat/phys-brake-modulator`
- A 4-channel hydraulic modulator. Each channel has valve states **Apply (pass-through), Hold, Dump, Boost** (pump pressure for ESC and TCS without the driver braking).
- First-order pressure dynamics with realistic rates (⚠ ~100–200 bar/s build, faster dump), so ABS cycling is physically limited, not instant.
- API for Phase 7: `RequestChannel(wheel, state, targetPressure)`, with arbitration priority ESC > ABS > EBD > TCS > driver.
- **Pedal feedback:** the channel activity drives FFB pedal pulse (for load-cell pedals) and controller trigger rumble (Phase 9).

**Tests:** step pressure response rates match the config, Hold keeps pressure constant, and Dump reaches 0 within the configured time.

**As built** (Docs/Physics/12-chassis.md): `Sim/Chassis/DSBrakeModulator.h`. Apply follows the master cylinder through the 0.03 s line lag (up to an aid's target), Hold keeps the pressure, Dump falls with a 0.012 s lag (to a target), Boost pumps at 150 bar/s to a target or the 100 bar relief valve. The inlet's check valve releases Apply, Hold and Dump whenever the driver lifts. `FDSVehicleModel::GetBrakeRequests().RequestChannel(wheel, client, valve, target)` each step; ESC > ABS > EBD > TCS > driver. The wheel state carries the winning client and valve for the pedal-pulse and lamp hooks (Phases 9, 12). ⚠ rates are typical ESC-unit figures. With no aid the line behaves exactly as 5.4 built it.

## Phase report card (Phase 5 rows)
| Test | Target | Tolerance |
|---|---|---|
| 100–0 km/h (threshold braking, no ABS) | published 100–0 | ±5 % (final check with ABS in Phase 7) |
| Ride frequencies | data | ±5 % |
| Roll gradient | plausible / cited | range |
| Understeer gradient | plausible / cited | range |
| Fade test, 10 stops | distance increases | qualitative pass |

## Your play-test checklist
1. Hit the bump track at 60 and 120 km/h. The car is composed, wheels follow the road, and there's no jitter.
2. Brake hard from 200 km/h ten times. You feel the fade, and the discs glow on the debug overlay.
3. On the skidpad, push past the limit and watch the "light steering" signal on the overlay. With a wheel, you'd feel it.
4. Try a slalom. Roll and pitch should look and feel natural.

## Exit criteria
- [ ] Every branch merged and Phase 5 rows green.
- [ ] `Docs/Physics/05-chassis.md` is complete.
