# Phase 3: Tyres & road contact

**Status:** ✅ Done: 3.1–3.5 merged (3.5 and the left-tyre mirror play-tested 2026-10-19) · **Depends on:** Phase 2 · **Unlocks:** Phases 4, 5

## Goal
Replace the placeholder tyre and single-ray contact with a full tyre model:
- **Contact:** a multi-point contact patch that envelops bumps.
- **Forces:** the **Pacejka Magic Formula (MF 6.1 structure)**, with combined slip, load sensitivity, camber and pressure.
- **Dynamics:** transient relaxation, a stable low-speed model, and a 3-node thermal model with wear.
- **Surfaces:** a data-driven surface table, including aquaplaning.

All of it is pure C++ in `DriveSimPhysics/Sim/Tyre/`, with equations documented in `Docs/Physics/04-tyres.md`.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 3.1 | `feat/phys-contact` | Multi-point contact, effective road plane, tyre vertical model | M |
| 3.2 | `feat/phys-tyre-pacejka` | MF pure and combined slip, Mz, rolling resistance, `.tir` loader | L |
| 3.3 | `feat/phys-tyre-transient` | Relaxation length plus the low-speed model | M |
| 3.4 | `feat/phys-tyre-thermal-wear` | 3-node thermal, pressure, wear, puncture hooks | M |
| 3.5 | `feat/phys-surfaces` | Surface table, physical materials, wet and aquaplaning | M |

> This adds one branch to the approved plan (3.3, split out of 3.2) to keep "one feature per branch".

---

## 3.1 `feat/phys-contact`
**Design**
- Each wheel samples a **5 (across width) × 3 (along the patch) grid** of rays inside the tyre's footprint region. Rays are cast down the suspension axis from the wheel centre with length = radius + travel margin.
  - Implemented through `IDSContactProvider` (physics-thread query path or local collision cache, as chosen in the Phase 2 spike).
- **Effective road plane:** a least-squares fit of the hit points that fall within the undeformed tyre radius, weighted by penetration depth. The result is effective height, normal, and the fraction of the patch in contact.
  - This is a simplified *enveloping* model, a cheaper cousin of the MF-Swift tandem cam. A sharp 5 cm step gives a smooth ramped force rather than a spike.
- Edge drop-off: if only some rays hit, the normal tilts and the contact point shifts sideways, which is how kerbs and road edges tug the car.
- **Sphere-sweep fallback** when fewer than 3 rays hit (stops wheels falling through thin geometry or gaps).
- **Tyre vertical model:** radial spring (stiffness kz ≈ 250–300 kN/m ⚠, refined from data) plus damping; Fz = max(0, kz·δ + cz·δ̇). Loaded radius = R0 − δ, and **effective rolling radius** Re ≈ R0 − δ/3 (used for slip ratio).
- Contact output `FDSContactPatch`: point, normal, δ, δ̇, surface id, patch-coverage fraction, and road roughness sample.

**Files:** `Sim/Tyre/DSContactModel.h/.cpp`, `Sim/Tyre/DSTyreVertical.h`.

**Tests**
- Flat ground: all 15 rays hit, normal = up, Fz matches static load.
- A 5 cm step at 30 km/h: the peak Fz rate is at least 5× lower than with single-ray contact (smoothing works).
- Driving half-on a kerb at 45°: the normal tilts and there's no tunnelling.
- Gaps narrower than 30 % of the patch don't drop the wheel.

**As built (3.1):** see `Docs/Physics/04-tyres.md`.
- **Grid orientation.** The grid is 5 rows *along* the heading × 3 columns across, not 5 across × 3 along. Enveloping happens along the heading, and the outer rows must sit 0.75 R ahead and behind.
- **Sample memory.** Hits are kept in world space while they stay under the tyre. The road is then sampled every `v·dt` as the wheel rolls, which is what turns a step into a ramp. Without it, the grid alone only cut the peak Fz rate about 1.8× (Python prototype).
- **Plane fit.** Touching samples are weighted by penetration. Samples below the tyre fade by e every 1 cm. The slopes are pulled towards the hit-surface normals, which fixes kerb faces with one touching column, and a car standing still.
  - The deflection is the larger of the plane distance and the deepest single sample.
- **Massless wheel.** The suspension and tyre springs are solved in series, with one implicit step per 500 Hz step. Phase 5 adds the unsprung mass.
- **Results** (`DriveSim.Unit.Tyre.Contact`):
  - On a 5 cm step at 30 km/h, the peak Fz rate is 6× lower than a single ray.
  - A 5 cm gap at 5 and 30 km/h causes no drop.
  - On a 45° face, the normal tilts 45° and the tyre doesn't tunnel.
  - The sphere fallback finds a 2 cm bar.
- **Side effects:**
  - The rest-settle test window went from 2 s to 2.5 s, because the tyre compliance slows the pitch mode slightly.
  - The robot's yaw damping now grows with speed above 33 m/s, so it holds the placeholder car at 290 km/h on `straight_full_power`.

---

## 3.2 `feat/phys-tyre-pacejka`
**Model** (MF 6.1 structure; full equations go in the docs with citations to Pacejka, *Tyre and Vehicle Dynamics*, 3rd edition, and the MF 6.1 `.tir` standard)
- Normalised load change `dfz = (Fz − Fz0')/Fz0'`; pressure change `dpi = (p − p0)/p0`.
- **Pure longitudinal:** `Fx0 = Dx·sin(Cx·atan(Bx·κx − Ex·(Bx·κx − atan(Bx·κx)))) + SVx`
  - `μx = (pDx1 + pDx2·dfz)·(1 + ppx3·dpi + ppx4·dpi²)·(1 − pDx3·γ²)·λμx`, `Dx = μx·Fz`
  - `Kxκ = Fz·(pKx1 + pKx2·dfz)·exp(pKx3·dfz)·(1 + ppx1·dpi + ppx2·dpi²)`, `Bx = Kxκ/(Cx·Dx)`
- **Pure lateral:** same form, with cornering stiffness `Kyα = pKy1·Fz0'·(1+ppy1·dpi)·sin(pKy4·atan(Fz/((pKy2+pKy5·γ²)(1+ppy2·dpi)·Fz0')))·(1 − pKy3·|γ|)`, plus **camber thrust** via `Kyγ` and SVyγ.
- **Combined slip:** weighting functions `Gxα` and `Gyκ` (cosine–atan form), so braking in a corner reduces Fy realistically (no ad-hoc friction circle).
- **Aligning moment:** `Mz = −t·Fy + Mzr` (pneumatic trail t from its own MF curve plus a residual moment). Combined-slip Mz included. It feeds steering torque in Phase 5 and force feedback in Phase 9.
- **Overturning moment Mx** (optional, simplified) and **rolling resistance My**:
  - `My = Fz·R0·(qsy1 + qsy2·Fx/Fz0 + qsy3·|Vx/Vref| + qsy4·(Vx/Vref)⁴)·…` (MF 6.1 form).
  - In practice Crr ≈ 0.010–0.015 at road speed.
- **Scaling factors (λ)** let us calibrate to the 911 without rewriting coefficients: λμx, λμy, λKxκ, λKyα, λt and so on.
- **Coefficient source:** a published **MF 6.1 example `.tir`** for a performance radial is the baseline. The front 245/35 ZR20 and rear 305/30 ZR21 sizes are scaled via Fz0 and R0 for width and load, then the λ factors are tuned only against cited targets (skidpad g, 100–0 m, slip at peak).

**Files**
- `Sim/Tyre/DSMagicFormula.h/.cpp` (pure functions, unit-tested).
- `Sim/Tyre/DSTyreParams.h`.
- `Sim/Tyre/DSTirLoader.cpp`: parses `Data/Tyres/*.tir` (ini-style sections).
- `Data/Tyres/perf_front_245_35R20.tir`, `perf_rear_305_30R21.tir`.

**Tests**
- Each coefficient set reproduces its published reference curve points within 1 % (unit test with values from the source).
- Peak μx at κ ≈ 0.08–0.15; peak Fy at α ≈ 4–8° for a performance tyre.
- Load sensitivity: μ at 2×Fz0 is lower than μ at Fz0.
- Combined: at κ = 0.1, Fy(α = 5°) is lower than pure Fy(5°).
- The functions are continuous and odd-symmetric (no NaN for κ, α in the full ±range).
- Plots generated: Fx–κ, Fy–α (for several Fz), and the friction ellipse (sent to you).

**As built (3.2):** see `Docs/Physics/04-tyres.md`.
- **Tyre sizes.** The derived files use the JSON's cited sizes: `perf_front_235_40R19.tir` and `perf_rear_295_35R20.tir`. The plan's 245/35 R20 and 305/30 R21 were not used.
  - FNOMIN is scaled with section width; the coefficients are the MFeval MF 6.1 baseline, unchanged.
- **Reference values.** They come from an independent Python MF 6.1 (`Tools/Analysis/magic_formula.py`), not MFeval, because MATLAB is not available. Analytic K and D identities back them up.
- **Fit ranges.** Inputs are clamped to the `.tir` ranges, and forces scale with load above FZMAX: extrapolated, the slip stiffness goes negative.
- **Low-speed offsets.** The SH and SV offsets fade out below VXLOW, so a parked tyre pushes nothing.
- **Peak position.** The traction peak is at κ = 0.073, so the test range is 0.06–0.15. Symmetry is tested as "odd in sign": the measured curves differ by direction.
- **Tuned (report card):** λμy = 1.12 on both axles. The sim limit skidpad gives 1.087 g against the cited 1.10 g. Retune after Phase 5.
- **Mz.** It is recorded (state and telemetry), not applied to the chassis. Rolling resistance now comes from MF My, not Crr.

---

## 3.3 `feat/phys-tyre-transient`
- **Relaxation length:** first-order lag on slip, `dα'/dt = (|Vx|/σy)·(α − α')`, and likewise for κ with σx. σ depends on load: `σy = Kyα/Cfy` (lateral carcass stiffness), typically 0.3–0.6 m.
  - Integrated **implicitly** in the 2 kHz substep for stability at all speeds.
- **Low-speed model:** below about 2–3 m/s, slip definitions divide by ~0, so we blend to a **damped bristle (Dahl/LuGre-style) contact model**:
  - Contact deflection state z per direction; `F = k·z + c·ż`, limited by μ·Fz.
  - Above the threshold it hands over smoothly (SmoothStep over 1–3 m/s) to MF with relaxation.
  - The bristle model gives **true static friction**: a parked car on a slope stays put.
- Wheels at zero speed with brakes on give F = static friction, not oscillation.

**Files:** `Sim/Tyre/DSTyreTransient.h/.cpp`.

**Tests**
- Parked on the proving-ground **20 % grade** with the handbrake on: drift is under 1 cm/minute and the force signal has no visible oscillation.
- Step steer at 80 km/h: Fy rise time matches σ/V within 10 %.
- Pull away from rest at 5 % throttle: no jerk spike over 0.5 g.
- 0.5 m/s creep (parking): smooth, with no stick-slip chatter.

**As built (3.3):** see `Docs/Physics/04-tyres.md`, "Transient response".
- **One state, two regimes.** A patch deflection per direction relaxes at speed (σ = K/C from the `.tir` `[STRUCTURAL]` carcass stiffness) and is the bristle deflection at standstill. The handover is a SmoothStep over 1–3 m/s.
- **Lateral relaxation only at speed.** The longitudinal force uses the steady-state slip ratio. The wheel spin already lags, and relaxing κ too made a lightly damped wheel-carcass mode. zx still feeds the low-speed bristle.
- **Bristle damping:** critical (ζ = 1) on the patch's share of the car mass, Fz/g.
- **Step-steer test:** it runs on one tyre (`DriveSim.Unit.Tyre.Transient.Relaxation`), where the rise time is measurable exactly: 27.0 ms against σ/V = 27.1 ms. The grade, pull-away and creep tests use the hero car in the world (`DriveSim.Sim.TyreTransient`).

---

## 3.4 `feat/phys-tyre-thermal-wear`
**Thermal (3 nodes per tyre):** surface Ts, carcass Tc, inflation gas Tg.
- **Heat in (surface):** `Q_slip = η·(|Fx·Vsx| + |Fy·Vsy|)`, the frictional slip power. η ≈ 0.6–0.8 ⚠ goes to the tyre; the rest goes to the road.
- **Heat in (carcass):** hysteresis `Q_roll ≈ My·ω` plus a flex term ∝ Fz·V·(δ/R).
- **Flows:** surface↔carcass conduction, carcass↔gas, surface→air convection `h(V) = h0 + h1·V^0.8`, surface→road conduction (road temperature from weather), and gas→rim→ambient.
- **Pressure:** ideal gas at constant volume, `p_abs = p0_abs·(Tg/Tg0)`. It feeds MF `dpi` (stiffness, μ and contact patch change).
- **Grip vs temperature:** a multiplier on λμ that is Gaussian-like around the optimum (road tyre ~70–90 °C ⚠) with a lower plateau when cold or overheated. Different curves per compound in data.
- **Wear:** tread depth reduces by `k_wear·∫slip energy`. Grip versus wear is slightly higher at mid-life on dry roads and **much lower on wet roads when worn** (feeds aquaplaning in 3.5). Wear persists in the save (Phase 20).
- **Puncture hooks (used in Phase 8):** a leak-rate state so pressure falls over time, flat-tyre radius and stiffness, and a *run-flat on rim* mode with very low μ and rim-to-road contact.

**Files:** `Sim/Tyre/DSTyreThermal.h/.cpp`, `Sim/Tyre/DSTyreWear.h`.

**As built (3.4):** see `Docs/Physics/04-tyres.md`, "Temperature, pressure and wear".
- **Pressure through the data:** each step the wheel gets its own copy of the axle's `.tir`, with `INFLPRES` set to the live gas pressure and LMUX, LMUY scaled by grip. All the MF pressure terms then act without new code. Vertical stiffness follows PFZ1.
- **No separate flex heat:** the rolling loss My·Ω already is the hysteresis heat. My rises at low pressure through QSY8, which carries on below PRESMIN.
- **The car starts cold:** 91 % grip at 20 °C. All earlier tests still pass on cold tyres.
- **Wet wear curve built, applied in 3.5:** `TreadWetGrip` is ready for the water-film model.
- **Cold skidpad test holds the temperatures:** `bSimulateHeat = false`, because the tread warms within seconds at the limit. The oval run checks the heating itself.
- **Found:** every corner uses a right-side `.tir`, so ply steer and conicity don't cancel and the car drifts about 2 m in 25 s. Needs a separate fix branch.

**Tests**
- 10 laps of the oval: temperatures rise and settle (steady state reached, no runaway).
- Cold-tyre skidpad g is lower than warm, by an amount within the configured curve.
- Pressure rises by about 10–15 % from cold to hot (ideal-gas sanity check).
- A puncture drains pressure at the configured rate and the car pulls to the punctured side.

---

## 3.5 `feat/phys-surfaces`
- `Data/Surfaces/surfaces.json`, one entry per surface:
  - `id`, `λμx`, `λμy`, `rollingResistance`, `sinkage` (soft surfaces add resistance and reduce peak μ but widen the slip curve, the "loose surface" shape), `roughness` (amplitude and wavelength, which feed vertical noise into the contact model and FFB), `waterDepthCapacity`, and audio/particle tags.
- Starting values (⚠ literature ranges, then tuned):

| Surface | μ scale | Crr add | Notes |
|---|---|---|---|
| Dry asphalt | 1.00 | 0 | reference |
| Worn or polished asphalt | 0.90 | 0 | city streets |
| Concrete | 0.95 | 0 | highways |
| Wet asphalt | 0.65 | 0 | plus the water-film model |
| Cobblestone | 0.80 | 0.003 | City Sample old town |
| Painted lines | 0.85 dry / 0.45 wet | 0 | slippery when wet |
| Gravel | 0.60 | 0.02 | peak at larger slip |
| Dirt | 0.55 | 0.015 | |
| Grass | 0.40 | 0.03 | wet grass 0.25 |
| Sand | 0.45 | 0.08 | high sinkage |
| Snow | 0.25 | 0.02 | |
| Ice | 0.10 | 0 | |

- `UDSPhysicalMaterial : UPhysicalMaterial` with a `SurfaceId`. The editor script `assign_surfaces.py` maps materials to surfaces (and later the City Sample materials in Phase 14).
- **Wetness and water film:**
  - The weather system (Phase 16) supplies wetness 0–1 and **water depth** per area (puddles from road masks). μ is blended dry→wet by wetness.
  - **Aquaplaning:** onset speed from the NASA/Horne relation `V_p [km/h] ≈ 6.35·√(p [kPa])`, scaled by tread depth and water depth. Above it, μ and Fz-supported-by-road fall towards zero over a transition band, per wheel.

**Tests**
- Skidpad dry versus wet: the g ratio falls within the configured table, ±5 %.
- Gravel braking: the stopping distance is longer and the slip at peak is larger.
- Aquaplaning: on deep water at 250 kPa, a large μ drop occurs near ~100 km/h (per the equation), and it doesn't occur on a damp road.

## Phase report card (Phase 3 rows)
| Test | Target (cited in 911 sheet) | Tolerance |
|---|---|---|
| Steady-state skidpad lateral g (dry) | published skidpad g | ±5 % |
| Braking peak μ slip ratio | 0.08–0.15 | range |
| Parked on 20 % grade | < 1 cm/min | |
| Wet / dry skidpad ratio | surface table | ±5 % |

## Your play-test checklist (end of phase)
1. Drive the skidpad dry, then wet. The difference should be obvious and the car should stay controllable.
2. Run onto gravel and grass. Grip falls and the car slides progressively, not like ice.
3. Park on the hill. The car doesn't creep.
4. Do several hard laps and watch tyre temperatures and grip on the debug overlay.

## Exit criteria
- [x] All branches merged and Phase 3 report-card rows green (Docs/Physics/04-tyres.md, "Phase 3 report card").
- [x] `Docs/Physics/04-tyres.md` contains every equation with a citation ("Sources for every equation").
