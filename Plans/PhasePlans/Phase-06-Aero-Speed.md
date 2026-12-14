# Phase 6: Aerodynamics & speed physics

**Status:** ⏳ · **Depends on:** Phases 4, 5 · **Unlocks:** Phase 7

## Goal
Make the car's speed match reality:
- **Aero:** drag and lift with a correct application point, plus the active spoiler.
- **Environment:** air density from altitude, temperature and weather, plus wind.
- **Slipstream:** drafting behind other cars.

This is validated by a **coastdown test against EPA road-load coefficients** (the strongest public proof of real-world speed physics), plus top speed and high-speed acceleration. Equations go in `Docs/Physics/06-aero.md`.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 6.1 | `feat/phys-aero` | Drag, axle lift, pitch moment, active spoiler | M |
| 6.2 | `feat/phys-environment-air` | Density from altitude and temperature, wind field | S |
| 6.3 | `feat/phys-slipstream` | Wake model, drafting, dirty air | M |
| 6.4 | `feat/phys-speed-validation` | Coastdown fit vs EPA, top speed, high-speed accel report | M |

---

## 6.1 `feat/phys-aero`
- Relative air velocity `V_rel = V_car − V_wind` in the body frame. Yaw angle β from its direction.
- **Drag:** `F_d = ½·ρ·Cd(β, spoiler)·A·|V_rel|²` along −V_rel, applied at the aero centre of pressure.
- **Lift/downforce per axle:** `F_zf = ½ρ·Clf·A·V²` and `F_zr = ½ρ·Clr·A·V²`, applied at the axle positions. A road car typically has slight lift, which the spoiler reduces.
- **Side force and yaw moment versus β** (small, linear): makes crosswind effects plausible.
- **Pitch and ride-height sensitivity** (optional table `Cl(ride_height)`), off for the 992 and available for future high-downforce cars.
- **Active rear spoiler** (992):
  - Positions retracted, eco or high (or the published spoiler stages) at the cited deployment and retraction speeds.
  - Each position has its own ΔCd and ΔClr. It also extends as an **airbrake** under heavy braking if the car supports it (data flag).
  - Animation state is exported for the Phase 11 mesh.
- **Underbody/cooling drag:** included in Cd; radiator blockage from Phase 8 damage adds a small ΔCd hook.
- **Values:** Cd and frontal area are cited. Lift coefficients are ⚠ estimates from published downforce or lift statements, then checked by the high-speed stability feel only, never tuned against lap times.

**Tests**
- Unit: F_d at 100 km/h, ρ = 1.225 equals the hand-calculated value.
- The spoiler deploys at the cited speed ±2 km/h, with hysteresis.
- Crosswind at 15 m/s side gives a small, plausible yaw disturbance (driver correction under ~5° of steering).

**As built** (Docs/Physics/14-aero.md, as `06-aero.md` is fuel): drag on the EPA coastdown's Cd·A at a centre of pressure 0.10 m above the CoG; lift per axle (⚠ estimated Cl·A 0.06 / 0.09 m²); the spoiler's eco (90 km/h) and performance (170 km/h) stages with 20 km/h of hysteresis and ⚠ estimated lift and drag changes. Not built: crosswind side force and yaw moment, ride-height sensitivity, airbrake, damage ΔCd. The crosswind test waits for 6.2's wind.

## 6.2 `feat/phys-environment-air`
- **Air density** `ρ = p/(R_specific·T)`:
  - `p` from altitude via the barometric formula (the map's Z plus a configurable base altitude).
  - `T` from the weather/time-of-day system (Phase 16; until then a constant 15 °C).
  - A humidity correction (small) from weather.
- **Engine air density effect:** naturally aspirated power ∝ ρ (hook for other cars). Turbo engines compensate up to wastegate limits, so the 992 loses less (configurable).
- **Wind field:** a global wind vector plus gust noise (Perlin) from weather, with sheltering inside tunnels and between buildings via a simple volume (`ADSWindShelterVolume`).

**Tests:** ρ at sea level, 15 °C = 1.225 ±0.001; at 1,500 m about 1.06; drag scales linearly with ρ.

## 6.3 `feat/phys-slipstream`
- Every car publishes a **wake** behind it: a cone with length ~15 car lengths (about 70 m) and half-angle ~8°. The velocity deficit decays with distance, `Δv/V ≈ k·(L/x)^n` ⚠ (literature-based empirical form).
- A following car samples the wake at its nose:
  - Reduced dynamic pressure gives **lower drag**: up to ~30 % at 1 car length, ~10 % at 3–5 lengths (⚠ literature ranges, documented).
  - Slight front downforce loss, so the front goes light in close follow.
- Effects stack through a sum of overlapping wakes (capped).
- Cost: spatial hash of nearby cars (≤ 8 considered).

**Tests**
- At 200 km/h, 10 m behind a lead car, measured drag force is about 20–30 % lower (within the configured model).
- Pull-out-and-pass speed gain shows in telemetry.
- No effect beyond the cone.

## 6.4 `feat/phys-speed-validation`
**Coastdown (the key reality test)**
1. The robot drives to 130 km/h on the 3 km straight, shifts to neutral, and coasts to 15 km/h. There's no wind and ρ is set to the EPA test standard conditions.
2. Record v(t), and compute `F(v) = −m_eff·dv/dt`, with m_eff including rotating inertia (wheels, driveline in neutral).
3. Fit `F = A + B·v + C·v²` (least squares, Python) and compare with the **EPA Test Car List target coefficients** for the 992 Carrera (converted lbf→N, mph→m/s).
4. Acceptance: the coefficients reproduce the EPA road-load force curve within **±5 % over 20–120 km/h** (individual coefficients can trade off, so the **curve** is compared).
5. If it fails, the only knobs allowed are Cd (within its published tolerance), tyre rolling resistance (within a plausible band) and driveline drag in neutral. Each change is logged in `Docs/Physics/06-aero.md`.

**Top speed:** a full-throttle run on the straight (plus the oval if the straight is too short; the oval banking is accounted for) reaches the cited top speed within ±2 %, in the cited gear.

**High-speed acceleration:** 100–200 km/h and 0–200 km/h within ±5 %. These are now final for the Phase 4 provisional rows.

**Outputs:** coastdown plot (model vs EPA curve), a v–t chart for top speed, and report-card rows. All of them are sent to you.

## Phase report card (Phase 6 rows)
| Test | Target (cited) | Tolerance |
|---|---|---|
| Road-load curve (coastdown fit) | EPA A, B, C | ±5 % from 20 to 120 km/h |
| Top speed | manufacturer | ±2 % |
| 0–200 km/h | published | ±5 % |
| 100–200 km/h | published or derived | ±5 % |
| Spoiler deploy speed | manufacturer | ±2 km/h |

## Your play-test checklist
1. Run flat-out on the long straight. Note the top speed on the HUD and when the spoiler deploys.
2. Follow a robot car at 200+ km/h to feel the draft pull, then pull out to pass.
3. Look at the coastdown plot I send: our line against the EPA line.

## Exit criteria
- [ ] Every branch merged and the coastdown and top-speed rows green.
- [ ] `Docs/Physics/06-aero.md` with the calibration log.
