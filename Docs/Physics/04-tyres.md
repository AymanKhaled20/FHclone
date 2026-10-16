# Tyres: road contact and vertical model

Phase 3 replaces the placeholder tyre one piece at a time. This doc covers what is built so far:
- **3.1:** how each wheel finds the road (`FDSContactModel`);
- **3.1:** how the tyre carries load (`DSTyreVertical.h`).

The later branches add sections for Pacejka forces, transients, thermal and wear, and surfaces.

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
