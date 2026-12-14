# Tyres: road contact, vertical model and Magic Formula forces

Phase 3 replaces the placeholder tyre one piece at a time. This doc covers what is built so far:
- **3.1:** how each wheel finds the road (`FDSContactModel`);
- **3.1:** how the tyre carries load (`DSTyreVertical.h`);
- **3.2:** the Magic Formula 6.1 forces and moments (`DSMagicFormula.h`);
- **3.3:** the transient response: relaxation length and the low-speed bristle model (`DSTyreTransient.h`).
- **3.4:** temperature, pressure, wear and punctures (`DSTyreThermal.h`, `DSTyreWear.h`).

3.5 adds a section for surfaces.

## Contact patch (`Sim/Tyre/DSContactModel.h`)
Each wheel builds an `FDSContactPatch` once per 500 Hz step. The patch carries:
- **Point:** the patch centre on the road.
- **Normal:** the normal of the effective road plane.
- **Deflection:** the tyre's radial deflection at the current wheel centre. A negative value is a gap between tyre and road.
- **Diagnostics:** ray hits, samples used, and a flag for the sphere fallback.

The tyre forces act at the point, along the plane: `n·Fz + forward·Fx + right·Fy`.

### 1. Ray grid
- **Layout:** 5 rows along the wheel heading × 3 columns across the tread, so 15 rays.
  - Rows sit at `0, ±0.375 R, ±0.75 R`. Columns sit at `0, ±0.8 × half width`.
- **Casting:** the rays go down the suspension axis. Each starts half a radius above the wheel centre and reaches 1.5 R + 0.1 m.
- **Queries:** they go through `IDSContactProvider::Raycast`. In game that is `LineTraceSingleByChannel` on the physics thread.
- **Why 5 rows and 3 columns:** the plan had it the other way round (5 across the width, 3 along). Along the heading is where enveloping happens. The outer rows must sit far enough ahead (0.75 R) that a sample on top of a 10 cm step first appears *below* the tyre surface, so its effect on the tyre starts at zero. Three columns are enough to fit the lateral slope.

### 2. Sample memory
- **What is kept:** every hit is remembered in world space while it stays under the tyre. A sample is dropped when it is more than R ahead or behind, outside the tread width, older than 0.25 s, or within 1 cm of a newer hit.
- **Why it matters:** as the wheel rolls, a sample found by the front row slides back continuously under the tyre. The road under the patch is therefore sampled about every `v·dt` (1.7 cm at 30 km/h), not only at the five rows.
- **The step case:** this memory is what turns a step into a ramp. Without it, each row crossing the edge would change the patch in one step.
- **Teleports:** moving the wheel more than 1 m in one query clears the memory.

### 3. Penetration of a sample
Take a sample at wheel-frame `(x, y, z)`, with the wheel centre at the origin and z up the suspension axis. Its penetration into the undeformed tyre is

`pen = z + √(R² − x²) − shoulder(y)`

Here `shoulder(y)` rounds the last 3 cm of each tread edge. A positive value means the road is inside the tyre.

### 4. Effective road plane
- **The fit:** `z = a + b·x + c·y` by weighted least squares.
- **Weights for touching samples:** `pen + 10⁻⁴`, so the part of the road the tyre presses on dominates.
- **Weights for samples below the tyre:** `10⁻⁴ · e^(pen / 1 cm)`. They fade smoothly, so a sample entering or leaving the grid far below the tyre changes nothing.
- **Slope prior:** the slopes are pulled towards the mean slope of the hit surfaces, as if those normals were samples 1 cm apart.
  - When touching samples span more than that, the geometry decides: a step tilts the plane backwards and pushes the wheel back.
  - When they don't, the hit normals decide. Examples are one column on a kerb face, or a car standing still with only the centre row touching.
  - On any uniform surface the two agree and the plane is exact.
- **Deflection:** the larger of two values.
  - **Plane distance:** `R − distance(wheel centre, plane)`.
  - **Deepest sample:** `max(pen) · n_z`. This stops sharp features (a kerb edge, a post) from slipping between the plane and the tyre.
- **Why it doesn't jump:**
  - Weights and penetrations change continuously as samples slide.
  - A ray that suddenly sees a different height starts with a negligible weight.
  - The two deflection terms are each continuous.

### 5. Sphere-sweep fallback
- **When:** fewer than 3 of the 15 rays hit. Examples are a thin rail, a wheel hanging off an edge, or a gap under most of the grid.
- **How:** the wheel sweeps a sphere of radius R down the same axis.
- **Result:** the touch point becomes the contact point, the normal runs from it to the wheel centre, and the deflection is R minus their distance.

## Tyre vertical model (`Sim/Tyre/DSTyreVertical.h`)
- **Spring-damper:** a radial spring-damper between road and wheel centre, `Fz = max(0, kz·δ + cz·δ̇)`, and zero once δ ≤ 0 (lift-off).
  - Defaults: kz = 280 kN/m (a performance road tyre at road pressure is 250–300 kN/m), cz = 300 N·s/m.
- **Loaded radius:** `R0 − δ`. This is the moment arm of Fx on the wheel.
- **Effective rolling radius:** `R0 − δ/3`, which is used for the slip ratio.
- **Damping source:** most of the vertical damping comes from the suspension damper.

## Corner vertical solve
- **Series springs:** the suspension spring and the tyre spring act in series through a massless wheel. Phase 5 adds the unsprung mass and wheel hop.
- **Force balance:** the suspension force equals the tyre load's component along the suspension axis:

  `Ks·c + Ds·ċ = n_z·(kz·δ + cz·δ̇)`, with `δ = D − n_z·c`

  - `c` is the compression.
  - `D` is the deflection the tyre would have at full extension: the road input, from the patch.
- **Integration:** `SolveCornerVertical` (in `Subsystems/DSPlaceholderSuspension.h`) takes one implicit Euler step for c, which is stable at any step size.
- **Branches:**
  - If the result would pull the tyre off the road, the wheel is airborne. The spring then extends it against its damper.
  - Compression never goes below 0 (top-out).
  - The bump stop is linearised about the current region.
- **Forces on the chassis:**
  - The tyre load acts along the plane normal at the patch centre.
  - Its component along the suspension axis is exactly the suspension force.
  - The rest stands for the load carried by the suspension links, which Phase 5 models.

## Tests (`DriveSim.Unit.Tyre.Contact`)
The ground in these tests is analytic: `z = H(x, y)`, ray-marched, with normals from the height gradient. The rig is a quarter car (375 kg on one corner) using the same corner solve.

| Test | Result |
|---|---|
| Flat ground | 15 hits, normal up, deflection exact. With the full car on flat ground, the four loads sum to m·g within 0.2 %. |
| 20 % slope, standing | The normal tilts back by atan 0.2, and the deflection equals R minus the distance to the plane. |
| 5 cm step at 30 km/h | Peak Fz rate: 1.4 MN/s with the grid and memory, against 8.4 MN/s for one ray. That is 6× lower (target ≥ 5×), and the peak load is 11.7 kN against 20.5 kN. |
| 5 cm gap, 15 cm deep (under 30 % of the ~19 cm patch) | At 5 and 30 km/h the load and the wheel height are unchanged. |
| 45° kerb | Half on the kerb, the normal tilts away from it. On the face, the normal is at 45°. Rolling along the face, the tyre settles at weight / cos 45° and stays above it. |
| Transverse 2 cm bar with no other ground | No ray hits. The sphere fallback finds the bar, and the normal points from the bar to the wheel. |
| Memory | Samples accumulate while rolling; a teleport clears them. |

## Telemetry
New channels:
- **`TyreDeflection_*`:** in metres, from 3.1.
- **`Fz_*`:** now the tyre's radial load.
- **`Travel_*`:** still the suspension compression.

## Cost
- **Per wheel per step:** 15 line traces and a fit over at most 256 samples (typically about 100 at 30 km/h).
- **Per second:** 30,000 traces for one car at 500 Hz.
- **Profiling:** the frame-budget pass is Phase 17.

## Magic Formula 6.1 forces (`Sim/Tyre/DSMagicFormula.h`)
Steady-state tyre forces and moments use the MF 6.1 equations. Source: Pacejka, *Tyre and Vehicle Dynamics*, 3rd ed. (2012), sec. 4.3.2 and appendix 3. Equation numbers below are from that appendix. The structure is the same as MFeval 6.1.

**Not modelled yet:**
- Turn slip: every ζ = 1.
- The overturning moment Mx.
- The transient response is a separate layer: see [Transient response](#transient-response-simtyredstyretransienth).

### Coefficients (`DSTyreParams.h`, `DSTirLoader.cpp`)
- **Format:** `ParseTir` reads the ini-style `.tir` standard.
  - `[SECTION]` headers, `KEY = value $comment` lines, and `$` / `!` comment lines.
  - Quoted strings are skipped.
  - Only FITTYP 61 or 62 is accepted.
  - UNLOADED_RADIUS, WIDTH, NOMPRES and FNOMIN are required.
- **Struct:** members are named after their `.tir` keys. Keys the file leaves out keep the struct's defaults: λ = 1, and LMUV = 0.
- **Files:**

| File | What it is |
|---|---|
| `Data/Tyres/MagicFormula61_Paramerters.tir` | Baseline: MFeval's MF 6.1 example, 255/55 R20 (`Data/Tyres/SOURCES.md`) |
| `perf_front_235_40R19.tir`, `perf_rear_295_35R20.tir` | Hero car, from `Tools/Analysis/derive_tyres.py` |

- **Derived files:** the sizes are the JSON's (Porsche technical data), not the plan's 245/35 R20 and 305/30 R21.
  - UNLOADED_RADIUS, WIDTH, ASPECT_RATIO, RIM_RADIUS and RIM_WIDTH come from the size.
  - FNOMIN = 6752 N × width / 255 mm: 6222 N front, 7811 N rear.
  - The coefficients are unchanged. The λ factors in `derive_tyres.LAMBDAS` are the only tuning: λμy = 1.12 on both axles (see Calibration).
- **The vehicle asset** stores the `.tir` text (`TyreTirFront/Rear`), so it cooks into a packaged build. `import_vehicle_json.py` reads the derived files into it.
  - `DriveSim.Sim.VehicleDefinition` fails if the stored text differs from the file.
  - `MakeVehicleParams` selects `EDSTyreModel::MagicFormula` when both axles parse. The box car keeps the linear placeholder tyre.

### Inputs and ranges
- **Fit ranges:** Fz, κ, α, γ and p are clamped to the fit's `[*_RANGE]` sections.
  - Above FZMAX, the forces and moments are evaluated at FZMAX and scaled by Fz/FZMAX. Extrapolated, the load terms break: at 2.9 Fz0, pKx1 + pKx2·dfz < 0 turns the slip stiffness negative.
  - Beyond KPUMAX, dFx/dκ is 0, because the tyre is saturated.
- **Low-speed fade:** the offsets SHx, SVx, SHy, SVy and SVyκ fade in with ½(1 − cos(π|Vx|/VXLOW)) below VXLOW (1 m/s).
  - These offsets are conicity, ply steer and the zero-slip SVx (−64 N). Left in, they would push a parked car.
  - With the fade, a tyre at rest pushes nothing.

### Equations
**Base quantities** (4.E1–4.E8):
- Fz0′ = λFz0·FNOMIN
- dfz = (Fz − Fz0′)/Fz0′
- dpi = (p − NOMPRES)/NOMPRES
- γ* = sin γ
- α* = tan α. The sim passes α measured from |Vx|, so the sgn(Vx) factor is already in.
- λ*μ = λμ/(1 + λμV·Vs/LONGVL)
- λ′μ = 10λ*μ/(1 + 9λ*μ)

**Pure longitudinal** (4.E9–4.E18):
- κx = κ + SHx, SHx = (pHx1 + pHx2·dfz)·λHx
- Cx = pCx1·λCx
- μx = (pDx1 + pDx2·dfz)(1 + ppx3·dpi + ppx4·dpi²)(1 − pDx3·γ²)·λ*μx
- Dx = μx·Fz
- Ex = (pEx1 + pEx2·dfz + pEx3·dfz²)(1 − pEx4·sgn κx)·λEx, at most 1
- Kxκ = Fz(pKx1 + pKx2·dfz)·exp(pKx3·dfz)(1 + ppx1·dpi + ppx2·dpi²)·λKx
- Bx = Kxκ/(Cx·Dx)
- SVx = Fz(pVx1 + pVx2·dfz)·λVx·λ′μx
- Fx0 = Dx·sin(Cx·atan(Bx·κx − Ex(Bx·κx − atan Bx·κx))) + SVx

**Pure lateral** (4.E19–4.E30):
- Kyα = pKy1·Fz0′(1 + ppy1·dpi)(1 − pKy3|γ*|)·sin(pKy4·atan((Fz/Fz0′)/((pKy2 + pKy5·γ*²)(1 + ppy2·dpi))))·λKy. This is negative in ISO-W.
- SVyγ = Fz(pVy3 + pVy4·dfz)γ*·λKyγ·λ′μy
- Kyγ0 = Fz(pKy6 + pKy7·dfz)(1 + ppy5·dpi)·λKyγ
- SHy = (pHy1 + pHy2·dfz)·λHy + (Kyγ0·γ* − SVyγ)/Kyα
- SVy = Fz(pVy1 + pVy2·dfz)·λVy·λ′μy + SVyγ
- αy = α* + SHy
- Cy = pCy1·λCy
- μy = (pDy1 + pDy2·dfz)(1 + ppy3·dpi + ppy4·dpi²)(1 − pDy3·γ*²)·λ*μy
- Dy = μy·Fz
- Ey = (pEy1 + pEy2·dfz)(1 + pEy5·γ*² − (pEy3 + pEy4·γ*)·sgn αy)·λEy, at most 1
- By = Kyα/(Cy·Dy)
- Fy0 = Dy·sin(Cy·atan(By·αy − Ey(By·αy − atan By·αy))) + SVy

**Combined slip** (4.E50–4.E67):
- Fx = Gxα·Fx0, with:
  - Gxα = cos(Cxα·atan(Bxα·αs − Exα(Bxα·αs − atan Bxα·αs))) / (the same expression at αs = SHxα)
  - αs = α* + SHxα
  - Bxα = (rBx1 + rBx3·γ*²)·cos(atan(rBx2·κ))·λxα
  - Cxα = rCx1, Exα = rEx1 + rEx2·dfz, SHxα = rHx1
- Fy = Gyκ·Fy0 + SVyκ, with:
  - Gyκ of the same cos form in κs = κ + SHyκ
  - Byκ = (rBy1 + rBy4·γ*²)·cos(atan(rBy2(α* − rBy3)))·λyκ
  - Cyκ = rCy1, Eyκ = rEy1 + rEy2·dfz, SHyκ = rHy1 + rHy2·dfz
  - SVyκ = DVyκ·sin(rVy5·atan(rVy6·κ))·λVyκ, where DVyκ = μy·Fz(rVy1 + rVy2·dfz + rVy3·γ*)·cos(atan(rVy4·α*))

**Rolling resistance** (4.E70), applied to the wheel as a torque opposing its spin. This replaces the placeholder's Crr·Fz·R:
- My = R0·Fz0′·λMy·(qsy1 + qsy2·Fx/Fz0′ + qsy3|Vx/LONGVL| + qsy4(Vx/LONGVL)⁴ + (qsy5 + qsy6·Fz/Fz0′)γ²)·(Fz/Fz0′)^qsy7·(p/NOMPRES)^qsy8
- Equivalent Crr: 0.0106 at Fz0 and 20 m/s. The EPA coastdown fit gives 0.011.

**Aligning moment** (4.E31–4.E49, 4.E71–4.E78). Mz = −t·Fy′ + Mzr + s·Fx, with:
- **Trail:** t = Dt·cos(Ct·atan(Bt·αt,eq − Et(Bt·αt,eq − atan Bt·αt,eq)))·cos α
- **Residual moment:** Mzr = Dr·cos(atan(Br·αr,eq))
- **Equivalent slip angles:** αt,eq = sgn(αt)·√(αt² + (Kxκ/Kyα)²κ²), and the same for αr,eq.
  - αt = α* + SHt, with SHt = qHz1 + qHz2·dfz + (qHz3 + qHz4·dfz)γ*
  - αr = α* + SHy + SVy/Kyα
- **Trail curve:**
  - Bt = (qBz1 + qBz2·dfz + qBz3·dfz²)(1 + qBz4·γ* + qBz5|γ*|)·λKy/λ*μy
  - Ct = qCz1
  - Dt = Fz(R0/Fz0′)(qDz1 + qDz2·dfz)(1 − ppz1·dpi)·λt·sgn Vx·(1 + qDz3|γ*| + qDz4·γ*²)
  - Et = (qEz1 + qEz2·dfz + qEz3·dfz²)(1 + (qEz4 + qEz5·γ*)(2/π)·atan(Bt·Ct·αt)), at most 1
- **Residual moment curve:**
  - Br = qBz9·λKy/λ*μy + qBz10·By·Cy
  - Dr = Fz·R0·((qDz6 + qDz7·dfz)·λr + ((qDz8 + qDz9·dfz)(1 + ppz2·dpi) + (qDz10 + qDz11·dfz)|γ*|)γ*·λKzγ)·λ*μy·sgn Vx·cos α
- **Fy′:** Gyκ·Fy0, both evaluated at γ = 0. It has no SVyκ.
- **s:** s = R0(ssz1 + ssz2·Fy/Fz0′ + (ssz3 + ssz4·dfz)γ*)·λs

### Sim frame (`EvalMagicFormulaTyre`)
The sim's wheel frame has y to the right. ISO-W has y to the left. So the wrapper:
- passes α_ISO = −atan(Vy/max(|Vx|, LowSpeedBlend));
- returns Fy = −Fy_ISO and Mz = −Mz_ISO (+ turns the wheel right).

κ = (ωR − Vx)/max(|Vx|, LowSpeedBlend). This steady-state wrapper only drives a tyre whose `.tir` has no carcass stiffness. Otherwise the transient model wraps the Magic Formula, below.

The implicit wheel-spin integrator (`01-wheel-integration.md`) gets dFx/dω = max(dFx/dκ, 0)·R/max(|Vx|, LowSpeedBlend). Here dFx/dκ is a central difference of the combined Fx (h = 10⁻⁴), so it is about 0 past the peak and the integrator's friction clamp takes over.

Camber is 0 for now. Phase 5 adds the geometry, and mirrors the left-side tyres' conicity and ply steer.

Mz is recorded (`Mz_*` telemetry, `FDSWheelState::Mz`) for steering torque (Phase 5) and force feedback (Phase 9). It is not applied to the chassis: about 100 N·m, against yaw moments in the thousands.

### Baseline curves (`Tools/Analysis/magic_formula.py --plot`)
At Fz0 = 6752 N:

| Quantity | Value |
|---|---|
| Kxκ | 339,976 N per unit slip |
| Kyα | −141,694 N/rad (−2,473 N/deg) |
| Dx | 7,925 N (μx 1.174) |
| Dy | 6,876 N (μy 1.018) |
| Traction peak | κ = 0.073 |
| Braking peak | κ ≈ −0.10 |
| Cornering peak | α = 6.9° |
| Trail at 2° | about 2 cm |

The measured curves are not mirror images. pEx4 and pEy3 make the braking and traction peaks, and the left and right peaks, differ by up to about 10 %.

### Calibration
**Status: tuned (Phase 3 report card).** λμy = 1.12 on both axles. The sim's limit skidpad (`DriveSim.Sim.Skidpad`) measured 0.983 g at λ = 1 and **1.087 g** after, against the cited 1.10 g: within 5 % (−1.2 %). Both axles get the same factor, so the balance is unchanged. Retune when Phase 5 replaces the placeholder suspension, because load transfer sets the limit.

**Before tuning (3.2):** With λ = 1, a quasi-static steady-state estimate gives a skidpad limit of **1.04 g**, against the cited 1.10 g (Carrera T proxy), so 5.7 % low. The estimate splits lateral load transfer by axle weight and uses each axle's peak Fy. At static load the front is at μy 1.11 and the rear at μy 1.08.

**Where it happens:** λμy (and λμx, for braking) are tuned against a real limit skidpad run in the sim, which is the Phase 3 report-card row. Tuning against this estimate would only fit the placeholder suspension's load transfer. Braking also waits for the Phase 5 brakes and Phase 7 ABS: today's placeholder brakes lock the wheels, and their torque caps the stop at about 1.2 g.

### Tests
**`DriveSim.Unit.Tyre.TirLoader`:**
- All 159 keys of the baseline are read; LMUV is absent, so it keeps its default.
- Comment, tab and exponent handling.
- Rejects MF 5.2, a malformed number, and a missing FNOMIN.

**`DriveSim.Unit.Tyre.MagicFormula.Reference`:** every `.tir` matches `Data/Tyres/reference/<name>.csv` within 1 %.
- The CSV holds 328 points: 5 loads × 9 κ × 7 α, plus camber, over-range and speed cases.
- It is written by the independent Python implementation `magic_formula.py --reference`.
- Worst difference: 3·10⁻⁷ %.
- These are not MFeval outputs, since MATLAB is not available here. The analytic checks back them up.

**`...MagicFormula.Shape`:**
- Kxκ = pKx1·Fz0, μx = pDx1 and μy = pDy1 at Fz0.
- The slope at zero force is within 1 % of Kxκ and of Kyα.
- Traction peak at κ 0.06–0.15. The plan said 0.08; this tyre peaks at 0.073.
- Braking peak at κ −0.15 to −0.06, and cornering peak at α 4–8°.
- μ at 2 Fz0 is below μ at Fz0, in x and in y.
- Combined slip: Fy at κ = 0.1, α = 5° is below the pure Fy, and Fx below the pure Fx.
- Over κ ±1, α ±80°, Fz 0–3 Fz0 and Vx from −20 to 80 m/s:
  - no NaN;
  - the force sign follows the slip.
  - "Odd" means odd in sign, not in magnitude; see above.
- Fx is continuous: the largest step over dκ = 10⁻⁴ is under 1 % of Fz0.
- Crr at 90 km/h is between 0.008 and 0.015.
- Trail and Mz are self-aligning at +2°.

**`...MagicFormula.SimFrame`:**
- Wheel-frame signs for a slide left and right, braking, driving, and reversing.
- dFx/dω is about 0 when locked.
- No force at rest, and no force when airborne.

**Python (`test_magic_formula.py`):**
- The analytic values at Fz0.
- The peak equals Dx + SVx.
- The load clamp and its scaling.
- The rest fade.
- The reference CSVs and the derived `.tir` files are up to date.

**Whole car:** the hero car now drives on these tyres, and every `DriveSim.Sim.Robot.*` manoeuvre stays within its limits.

## Transient response (`Sim/Tyre/DSTyreTransient.h`)
The Magic Formula is a steady-state model: a sudden slip angle would give the full force at once, and its slip definitions divide by |Vx|, which breaks down at standstill. Phase 3.3 puts one state layer between the slip and the forces.

### State and relaxation
Each tyre carries the contact-patch deflection relative to the rim, **z = (zx, zy)** in metres, in the sim wheel frame (x forward, y right). It is the "single contact point" transient model (Pacejka 2012, sec. 7.2), written in deflection form:

  dz/dt = −Vs − (|Vx| / σ)·z,  Vs = (Vx − ωR, Vy), the patch slip velocity

- **At speed** z relaxes to σ times the slip. The lateral slip the Magic Formula sees is tan α′ = zy/σy (ISO-W α′ = atan(zy/σy)), which lags the geometric slip with time constant σy/|Vx|. That is the delay between turning the wheel and the car responding.
- **Integration:** implicit Euler in every 2 kHz substep, z′ = (z − dt·Vs)/(1 + dt·|Vx|/σ). It is stable at any speed.
- **Range:** z is kept within σ times the `.tir` slip ranges (KPU, tan ALP), so it never winds up beyond the fitted slips.

**Relaxation lengths** come from the `.tir`'s `[STRUCTURAL]` carcass stiffness, as MF 6.1 (and MFeval) defines them:
- Cx = LONGITUDINAL_STIFFNESS·(1 + PCFX1·dfz + PCFX2·dfz²)·(1 + PCFX3·dpi), and Cy likewise with LATERAL_STIFFNESS and PCFY1–3.
- σx = Kxκ/Cx and σy = Kyα/Cy (`EvalMagicFormulaStiffness`), floored at 0.05 m.

| Tyre at FNOMIN | σx | σy | At 3000 N: σy |
|---|---|---|---|
| Baseline (6752 N) | 0.834 m | 0.602 m | 0.247 m |
| Front 235/40 R19 (6222 N) | 0.769 m | 0.555 m | 0.249 m |
| Rear 295/35 R20 (7811 N) | 0.965 m | 0.697 m | 0.243 m |

σy grows with load, in the 0.3–0.6 m range the plan expects at typical loads. At 80 km/h the front tyre's lateral time constant is about 25 ms.

**Longitudinal:** the Magic Formula takes the steady-state slip ratio κ = (ωR − Vx)/max(|Vx|, LowSpeedBlend) at speed. The wheel's spin is already a dynamic state with its own lag. Relaxing κ as well couples the wheel inertia to the carcass spring, a mode about 30 Hz with damping ratio about 0.01 at 3 m/s. zx is still integrated, because the low-speed model uses it.

### Low-speed bristle model
Below **BlendSpeedLow = 1 m/s** the force comes from the deflection as a damped bristle (Dahl/LuGre style):

  F_b = C·z + c·dz/dt,  c = 2ζ·√(C·Fz/g), ζ = 1 (the patch's share of the car mass on the carcass spring)

- **Static friction:** at standstill the relaxation term vanishes, so z holds whatever deflection balances the load. A parked car stays put on a slope, with no creep and no ringing.
- **Sliding:** the spring part is held inside the friction ellipse (C·zx/μxFz, C·zy/μyFz) ≤ 1, scaled with the bristle's share. Beyond it the patch slides, the force is μ·Fz, and the deflection stops growing, so the tyre grips again as soon as the slip reverses. The damped force is held inside the same ellipse.
- **Consistency:** at a steady slip the bristle deflection is z = σ·tan α, so F_b = Cy·σy·tan α = Kyα·tan α. That is the Magic Formula's linear region, so the two models agree where they meet.

**Handover:** w = SmoothStep(1 m/s, 3 m/s, |Vx|). The force is w·MF(κ, α′) + (1 − w)·F_b. The aligning moment is w·Mz. The rolling-resistance moment My always comes from the Magic Formula.

**Wheel spin:** the implicit wheel integrator gets dFx/dω = w·max(dFx/dκ, 0)·R/max(|Vx|, LowSpeedBlend) + (1 − w)·(Cx·dt + c)·R/(1 + dt·|Vx|/σx). A sliding bristle adds no slope.

**Fallback:** a `.tir` without `LONGITUDINAL_STIFFNESS` and `LATERAL_STIFFNESS` keeps the steady-state wrapper (`EvalMagicFormulaTyre`). The placeholder debug tyre is unchanged.

### State and telemetry
- `FDSWheelState::PatchDeflectionX/Y`, recorded as `PatchDeflX_*` and `PatchDeflY_*` (m).
- `SlipAngle_*` is now the relaxed slip angle, −atan(zy/σy) in the sim frame, which is the slip the forces actually use.

### Tests
**`DriveSim.Unit.Tyre.Transient.*`** (one tyre, `DSTyreTransientTest.cpp`):
- **Stiffness:** σx, σy, Cx and Cy at 3000, 6752 and 8000 N match `magic_formula.py relaxation()` to 10⁻⁹.
- **Relaxation (step steer at 80 km/h):** after a 1° slip-angle step, Fy reaches 63 % in 27.00 ms, against σy/V = 27.09 ms (limit ±10 %). It then settles within 0.5 % of the steady-state Magic Formula Fy.
- **Static friction:** a point mass Fz/g on a locked wheel, pushed at half of μFz, longitudinally and laterally. Drift is under 1 cm in a minute, the speed stays under 10⁻⁴ m/s, and the tyre force balances the push to 0.1 %. At 1.5 μFz it slides with a = 0.5 μg ± 5 %.
- **Handover:** the steady Fy at a 2° slip angle from 0.2 to 5 m/s changes by at most 1.1 % between 0.1 m/s samples (limit 3 %).

**`DriveSim.Sim.TyreTransient.*`** (the hero car in the world):
- **20 % grade, handbrake on:** after a 5 s settle, the car drifts 0.02 mm in the following minute (limit 10 mm) and never moves faster than 8·10⁻⁶ m/s.
- **Pull away at 5 % throttle:** peak longitudinal acceleration 0.05 g (limit 0.5 g).
- **0.5 m/s creep** on a gentle speed controller: speed steady at 0.513 m/s, |a| under 0.5 m/s², and no wheel locks.

**Whole car:** every `DriveSim.Sim.Robot.*` manoeuvre stays within its limits on the transient tyre.

**Python:** `test_relaxation_lengths` checks Cx = LONGITUDINAL_STIFFNESS at FNOMIN, σy = Kyα/Cy, and that σy grows with load.

## Temperature, pressure and wear (`Sim/Tyre/DSTyreThermal.h`, `DSTyreWear.h`)
Magic Formula tyres carry a thermal state, a gas mass, a tread depth and a damage state per wheel. Every 500 Hz step the model:
1. Builds this wheel's tyre for the step: the axle's `.tir` with `INFLPRES` set to the wheel's gas pressure and `LMUX`, `LMUY` scaled by its grip multiplier. The vertical stiffness is scaled by the pressure too.
2. Runs the step on it.
3. Feeds the step's slip and rolling power into the thermal model, which updates the temperatures, the pressure and the wear for the next step.

### Thermal network
Three lumped nodes per tyre: tread surface Ts, carcass Tc and inflation gas Tg. One implicit Euler step per vehicle step (a tridiagonal 3×3 solve), so it is stable at any step size:

```
Cs dTs/dt = η Pslip + (1 − r) Proll − Gsc (Ts − Tc) − Gsa(V) (Ts − Tair) − Gsr (Ts − Troad)
Cc dTc/dt = r Proll + Gsc (Ts − Tc) − Gcg (Tc − Tg) − Gca(V) (Tc − Tair)
Cg dTg/dt = Gcg (Tc − Tg) − Ggr (Tg − Tair)                 Cg = m_gas · cv
```

- **Slip power** Pslip = |Fx·(Vx − ΩRe)| + |Fy·Vy|, averaged over the four substeps. It is the frictional work in the patch; a share η = 0.7 heats the tread and the rest goes into the road.
- **Rolling power** Proll = My·|Ω|, the Magic Formula's rolling resistance moment. It is the carcass hysteresis loss, so r = 0.85 of it heats the carcass. (Plan 3.4 listed a separate flex term ∝ Fz·V·δ/R; that is the same energy as My·Ω, so it is not added twice. My already grows as the pressure falls, through QSY8.)
- **Convection:** G(V) = (h0 + h1·V^0.8)·A, with h0 = 10 and h1 = 5 W/(m²K): forced convection with the flat-plate exponent. The tread area is 2πR0·W and the sidewall area is 2π(R0² − Rrim²), both from the `.tir` dimensions.
- **Road conduction:** Gsr = 20 W/K × Fz/FNOMIN while the wheel is on the ground.
- **Gas → rim → air:** Ggr = 4 W/K. Phase 5 will put brake heat into the rim here.
- **Surroundings:** 20 °C air and 25 °C road, held in `FDSTyreThermalParams` until the weather system (Phase 16) supplies them.

| Value | Front 235/40 R19 | Source |
|---|---|---|
| Cs, tread surface | 1500 J/K | ~0.8 kg of rubber at 1.8 kJ/(kg K) (est.) |
| Cc, carcass | 12 000 J/K | the rest of an ~11 kg tyre (est.) |
| Gsc, Gcg | 60, 30 W/K | (est.) |
| Gas volume | 34.0 l | π(R0² − Rrim²)·W·0.85 |
| Gas mass at 260 kPa, 20 °C | 146 g | ideal gas |

The conductances are estimates, tuned so a road tyre lands in the ranges road and track tyres are reported to run at:
- 20 min at 120 km/h: about +7 % pressure.
- 10 min of hard laps (4 kW of slip power per tyre): surface about 65 °C, gas 50 °C, pressure +14 %.

### Pressure
Ideal gas in a constant volume: p_abs = m·R·Tg/V, gauge = p_abs − 101 325 Pa. The tyre starts at the air temperature and the `.tir` `INFLPRES` (260 kPa); the gas mass then stays fixed unless the tyre has a hole. The pressure feeds back into:
- **The Magic Formula** through `INFLPRES` (dpi): slip stiffnesses, peak μ, trail and rolling resistance (PPX*, PPY*, PPZ*, QSY8). The MF holds the pressure inside the fit's [PRESMIN, PRESMAX] = [200, 400] kPa. Below PRESMIN, rolling resistance carries on along (p/p0)^QSY8, floored at 20 kPa.
- **The vertical stiffness:** kz ∝ 1 + PFZ1·dpi (PFZ1 = 0.816, from `[VERTICAL]`), relative to the stiffness at the set pressure. A flat tyre keeps 18 % of it: the carcass alone.

### Grip versus temperature
A multiplier on LMUX and LMUY, from the tread temperature T = 0.6·Ts + 0.4·Tc:

```
g(T) = floor + (1 − floor) · exp(−((T − Topt) / w)²)
cold side (T < Topt): floor 0.90, w = 40 K      hot side: floor 0.85, w = 35 K      Topt = 80 °C
```

| Tread temperature | 0 °C | 20 °C | 50 °C | 80 °C | 110 °C |
|---|---|---|---|---|---|
| Grip multiplier | 0.902 | 0.911 | 0.957 | 1.000 | 0.922 |

The curve is a road-compound estimate (a summer road tyre's window is roughly 70–90 °C). It is data in `FDSTyreThermalParams`, so other compounds get their own. **The car now starts on cold tyres:** at 20 °C a new tyre gives 91 % of its rated grip and warms up as it is driven.

### Wear
- **Rate:** d(depth)/dt = −k·Pslip, with k = 1.5·10⁻¹⁰ m/J. A hard track day (150 km at 4 kW per tyre) wears about 2.2 mm of a new 8 mm tread.
- **Dry grip:** 1 + 0.03·4w(1 − w), where w is the worn fraction. Shallower blocks squirm less, so grip peaks at mid-life.
- **Wet grip:** `TreadWetGrip` falls linearly from 1 to 0.55 at the 1.6 mm legal limit, then to 0.28 when bald. It is applied in 3.5 together with the water film.
- Tread depth persists in the save from Phase 20; `FDSTyreEdit::TreadDepth` sets it.

### Punctures and running on the rim (hooks for Phase 8)
- **Leak:** `FDSTyreDamage::LeakArea` is a hole that vents through a sharp-edged orifice, ṁ = Cd·A·√(2ρΔp), with Cd = 0.6. It stops at atmospheric pressure. A 0.5 mm hole (a nail still in the tread) halves the pressure in about 6.5 minutes; a 6 mm hole empties the tyre in seconds.
- **Rim contact:** once the deflection passes (R0 − Rrim) − 25 mm of rubber cushion, a 2 MN/m rim spring joins the tyre spring. The corner solve linearises about the previous step's deflection, as it does for the bump stop.
- **Rim grip:** friction blends down to 0.3 over ±5 mm around that point. `FDSWheelState::bOnRim` flags it.

### Driving the state from outside
`FDSVehicleModel::ApplyTyreEdit(FDSTyreEdit)` sets one tyre's damage, thermal state or tread depth before the next step. On the game thread, `UDSVehicleSimComponent::EditTyre` queues an edit for the physics thread.

Console commands for play-tests:
- `ds.tyres.warm [°C]`: every node to that temperature, default the grip optimum. The gas mass is kept, so the pressure rises with it.
- `ds.tyres.puncture <FL|FR|RL|RR> [mm]`: a hole of that diameter, default 4 mm; 0 seals it.
- `ds.tyres.reset`: new, cold, undamaged tyres.
- `ds.debug.tyres 1`: a panel showing each tyre's temperatures, pressure, grip, tread and slip power.

### Telemetry
- `TyreTempSurface_*`, `TyreTempCarcass_*`, `TyreTempGas_*` (°C) and `TyrePressure_*` (kPa) are now filled.
- New channels: `TyreGrip_*`, `TreadDepth_*` (mm) and `SlipPower_*` (kW).

### Tests
**`DriveSim.Unit.Tyre.Thermal.*`** (`DSTyreThermalTest.cpp`, the front tyre):
- **SteadyState:** an hour of hard laps settles within 0.01 K of the network's steady state solved in closed form: 66.15 / 56.72 / 52.40 °C. A 100 ms step lands within 0.001 K of 2 ms steps, and a parked tyre cools to between the air and road temperatures.
- **Pressure:** p_abs/p0 = Tg/Tg0 to 10⁻¹². Heating the gas from 20 to 50 °C gives +14.2 % (limit 10–15 %), and 10 min of hard laps gives +14.3 % with no air lost.
- **Leak:** the first step loses exactly Cd·A·√(2ρΔp)·dt. The 0.5 mm hole halves the pressure in 391 s and stops at atmospheric.
- **GripAndWear:** the curve is 1 at the optimum, reaches its floors and is monotonic on each side. Wear is linear in slip work, and the dry and wet tread curves hit their set points.

**`DriveSim.Sim.TyreThermal.*`** (the hero car in the world):
- **10 laps of the oval** (400 m radius, flat, the robot holding 120 km/h for 741 s): the mean carcass temperature rises from 20.6 to 43.2 °C. It warms at 6.6 K/min at the start and 0.14 K/min at the end (limit: under a fifth of the start rate and under 0.5 K/min). The surface peaks at 39.9 °C (limit 100 °C). The absolute pressure tracks Tg/Tg0 to 10⁻⁹ on all four tyres; RL ends at 293 kPa from 260 kPa cold.
- **Cold versus warm grip:** fixed steer with the speed ramped at 1.8 km/h/s past the limit, and the temperatures held with `bSimulateHeat = false`. At 20 °C the car peaks at 0.895 g; at the 80 °C optimum it peaks at 0.969 g. The ratio 0.924 matches the curve's 0.910 within 3 %.
- **Puncture:** a 6 mm hole in the front-left tyre at 60 km/h with the wheel held straight. The pressure is 67 kPa after 5 s, matching the orifice law integrated in the test (within 10 kPa), and 0 at the end. Over 25 s the car pulled 9.1 m left of the healthy run on the Phase 3 suspension. Since 5.1 the anti-roll bars shift load off the flat corner and the drift direction is no longer asserted; the test checks the flat tyre sinks (44 mm against 10 mm) and drags harder for its load (Docs/Physics/12-chassis.md).
- **Known offset:** the healthy run itself drifts 1.9 m right. All four corners use right-side `.tir` files, so their ply-steer and conicity offsets (PHY1, PVY1) add up instead of cancelling. Mirroring the left-side tyres is a separate fix.

**Whole car:** every `DriveSim.Sim.Robot.*` manoeuvre and the 3.3 grade, pull-away and creep tests still pass on cold tyres.

## Surfaces (`Sim/Tyre/DSSurface.h`, `Data/Surfaces/surfaces.json`)
Every physical material in the world is a `UDSPhysicalMaterial` carrying a surface id, a wetness (0 to 1) and a
standing water depth. The contact patch takes those from its deepest sample. The table and the aquaplaning law are
described in the header; this section covers how the car uses them.

### What the surface does to the tyre (`ApplySurface` in `DSVehicleModel.cpp`)
Every step, before the substeps, each wheel's tyre is scaled by `EvaluateSurfaceGrip()`:
- **Friction:** LMUX and LMUY are multiplied by the surface's dry μ. That blends towards the wet μ by wetness, scaled by
  the tread's wet factor (a worn tread clears less water).
- **Aquaplaning:** water deeper than the texture and grooves can hold lifts the tyre above the onset speed
  (Horne, 6.34·√p km/h at a 2.5 mm film, higher for thinner films). Friction falls with the share of the load the
  road still carries.
- **Slip stiffness (LKX, LKY):** on a hard surface the tread's stiffness doesn't depend on μ (brush model), so wet
  asphalt and ice keep LKX = 1 and peak at a *smaller* slip. Loose ground shears itself, so there the stiffness falls
  with μ and is then divided by 1 + 2·sinkage: × lerp(1, μ, min(sinkage / 0.1, 1)) / (1 + 2·sinkage). The ground's
  shear is an estimate. Gravel's braking peak moves from κ 0.089 to 0.153 (`Unit.Tyre.MagicFormula.LooseSurface`), so
  gravel, sand and grass slide progressively instead of letting go at a sharp peak. Dividing by the sinkage alone
  only cancelled the lower μ (MF's B = K/(C·D)) and left the peak where it was.
- **Rolling resistance:** the surface's added coefficient × Fz × rolling radius goes on the wheel as rolling torque.
- **Texture:** `SurfaceRoughness()` (bounded, zero-mean value noise) is added to the road input of the corner
  solve. Gravel, cobbles, dirt and grass shake the suspension, and the same spot gives the same bump every time.
- **Cooling:** wetness multiplies tread convection and road conduction by 1 + 2·wetness (`WetCooling`, est.),
  so tyres run cooler in the rain.

The left wheels evaluate the right-side `.tir` data mirrored: lateral slip, patch deflection, Fy, Mz and slip
angle change sign. That makes the car's sides cancel.

### Telemetry
New per-wheel channels: `Surface_*` (table index), `Wetness_*`, `WaterDepth_*` (mm), `SurfaceGrip_*` (the lateral μ
multiplier this step) and `RoadShare_*` (1 on the road, towards 0 aquaplaning).

### Tests (`DriveSim.Sim.SurfaceGrip.*`)
The hero car runs up on dry asphalt, then drives onto a 2 km test surface. Brakes have no ABS yet, so the
wheels lock.

| Test | Dry | Wet | Gravel | Grass | Ice | Table |
|---|---|---|---|---|---|---|
| Braking 80→20 km/h, locked (g) | 0.85 | 0.52 (0.61×) | 0.52 (0.61×) | 0.32 (0.38×) | 0.05 (0.06×) | 0.65 / 0.60 / 0.40 / 0.10 peak |
| Ramp steer at 60 km/h, peak (g) | 1.02 | 0.69 (0.68×) | | 0.43 (0.42×) | | |
| Coasting from 60 km/h (g) | 0.018 | | 0.038 (+0.020) | 0.048 (+0.030) | | Crr +0.02 / +0.03 |

A locked tyre slides below its peak, so the braking ratios sit a little under the table's peak μ.
- **Aquaplaning** on 8 mm of standing water: the front tyres keep 1.00 of their load on the road at 60 km/h and
  0.03 at 140 km/h. The onset for this tyre (260 kPa, 8 mm tread) is about 87 km/h.
- **`DriveSim.Sim.Symmetry`:** with the wheel centred, 40 s at 60 km/h drifts 0.00 m. Before the mirror fix it
  drifted 4.6 m.

### Phase 3 report card
| Row | Target | Result | Test |
|---|---|---|---|
| Dry 200 ft skidpad, steady state | 1.10 g ±5 % (cited, Carrera T proxy) | **1.087 g** at 66 km/h | `Sim.Skidpad` |
| Wet / dry skidpad ratio | table 0.65 ±5 % | **0.678** (+4.3 %) | `Sim.Skidpad` |
| Braking peak slip ratio | 0.06–0.15 | κ 0.089 (rear, Fz0) | `Unit.Tyre.MagicFormula.Shape` |
| Parked on a 20 % grade | < 1 cm/min | passes | `Sim.TyreTransient` |

The skidpad driver follows the 30.48 m circle (pure pursuit, 9 m lookahead) while the speed rises 0.25 km/h per second. The
limit is the best 2 s mean of v²/r with the car within 1.5 m of the line. The tyres are warm (tread and carcass at the
optimum, heating off).

## Sources for every equation
| Equation | Where | Source |
|---|---|---|
| Patch penetration, plane fit, shoulder rounding | Contact patch §3–4 | Derived here: geometry of a rigid circle on sampled ground, plus weighted least squares |
| Radial spring-damper, lift-off | Tyre vertical model | Linear radial spring-damper, the standard point-contact vertical model (Pacejka 2012, ⚠ section to confirm); kz checked against the baseline `.tir` `VERTICAL_STIFFNESS` |
| Effective rolling radius R0 − δ/3 | Tyre vertical model | Common radial-tyre approximation Re ≈ R0 − δ/3 (Pacejka 2012 discusses effective rolling radius; ⚠ section to confirm) |
| Magic Formula 6.1: Fx, Fy, Mz, My, combined slip | Equations | Pacejka 2012, sec. 4.3.2, eqs. 4.E1–4.E78; MF 6.1 `.tir` convention (TNO) |
| Relaxation lengths σ = K/C, single contact point | Transient response | Pacejka 2012, sec. 7.2; MFeval (Besselink et al.) for the `[STRUCTURAL]` stiffness terms |
| Bristle friction F = C·z + c·ż | Low-speed bristle model | Canudas de Wit et al., "A new model for control of systems with friction" (LuGre), IEEE TAC 40(3), 1995; Dahl 1968 |
| Three-node thermal network | Thermal network | Lumped-capacitance (RC) network, the usual form for real-time tyre thermal models (⚠ a specific paper to cite is to be confirmed); node values est. |
| Forced convection h ∝ V^0.8 | Thermal network | Incropera & DeWitt, *Fundamentals of Heat and Mass Transfer*, turbulent flat plate (Nu ∝ Re^0.8) |
| Ideal gas p = m·R·T/V | Pressure | Ideal gas law; volume from the tyre geometry |
| Orifice leak ṁ = Cd·A·√(2ρΔp), Cd 0.6 | Punctures | Sharp-edged orifice equation, incompressible form, Cd ≈ 0.6 for a sharp edge (standard fluid-mechanics texts, e.g. White, *Fluid Mechanics*; ⚠ section to confirm) |
| Grip vs temperature (Gaussian window), wear rate, dry/wet tread curves | Grip, Wear | Estimates (est.) shaped to the reported road-tyre windows; data, not physics law |
| Aquaplaning onset 6.34·√p km/h | Surfaces | Horne & Dreher, NASA TN D-2056 (1963) |
| Surface μ and rolling resistance table | Surfaces | Plans/PhasePlans/Phase-03 3.5 (literature ranges); wet μ, sinkage, roughness, wet cooling: est. |
| Loose-surface slip stiffness | Surfaces | Derived here from the MF B = K/(C·D) relation; ground shear share est. |
