# Proving ground and robot drivers

The proving ground (`/Game/DriveSim/Maps/ProvingGround`) is where every physics test drives. Robot drivers run scripted manoeuvres on it, in the game and in headless automation tests.

## Rebuilding
```powershell
py -3 Tools\Tests\make_manoeuvres.py                                    # manoeuvre JSON from the layout
.\Tools\Editor\run_editor_script.ps1 -Script Tools\Editor\scripts\proving_ground.py -Map /Game/DriveSim/Maps/ProvingGround
.\Tools\Editor\run_editor_script.ps1 -Script Tools\Editor\scripts\screenshot.py -Map /Game/DriveSim/Maps/ProvingGround -Render
```
- **`Data/ProvingGround/layout.json`** is the single source of truth for where everything is. Units are metres in the map frame: +X along the straight, +Y right, origin at the straight's start line.
- **`Tools/World/pg_geometry.py`** turns the layout into meshes, using only the standard library: the bump lane, kerbs, banked oval, hill, jump ramp and skidpad. It also gives the cone and path positions that the map and the manoeuvres share. Tested by `Tools/Analysis/tests/test_pg_geometry.py`.
- **`proving_ground.py`** writes the meshes as OBJ, imports them, builds the placeholder materials and physical materials, places everything, and saves the map. It finishes with ground traces at known heights (washboard crest, sine crest, hill plateau, oval edge, …) and fails if any is off.
  - It is idempotent: it owns the `ProvingGround` outliner folder and rebuilds it on every run.
- **`screenshot.py`** captures every `Cam_*` camera to `Saved/Screenshots/<map>_<camera>.png`.

### Mesh import notes
- **Mirroring.** Interchange's OBJ import keeps centimetres and Z-up but mirrors Y. The writer negates Y and reverses the winding to compensate.
- **UVs.** Faces need `vt` UVs; without them the import hits an ensure.
- **Nanite is disabled** on these meshes. With Nanite on, collision comes from the simplified fallback mesh, which flattens washboard and potholes.
- **Collision is complex-as-simple and one-sided.** Every surface must face up (counter-clockwise seen from +Z). `grid_surface` orients itself, and a test checks it.

## Layout
| Area | Where (m) | What |
|---|---|---|
| Straight | x 0 – 3000, 20 m wide | Markers every 100 m; gates at 0, 100, 200, 400 and 402.3 (¼ mile). Braking zone 2700 – 3000, gravel run-off to 3250. |
| Skidpad | centre (500, 250) | 61 m (200 ft) diameter path line on a 10 m ring. The +Y half is wet asphalt. |
| Slalom | line y = −150 | 6 cones every 18 m from x = 300 |
| ISO 3888-1 lane change | line y = −290 | From x = 300 for a 1.852 m wide car |
| Kerbs | x 700 – 900, y ≈ −120 | Sawtooth, flat and rumble strip |
| Bump track | x 150 – 1000, y = −460 | Washboard (5 cm, 1 m), potholes (8 cm deep), sine road (10 cm, 20 m), 5 cm step; on a 10 cm platform |
| Surfaces | y −760 … −660 | Gravel, grass, dirt and wet asphalt pads |
| Jump ramp | x 1150, y −150 | 15°, 1.2 m high, landing pad behind |
| Hill | x 1500, y −150 | 20 % grade, 50 m, with a plateau |
| Banked oval | centre (1700, 1200) | 400 m radius, 15 m wide, 10° banking |
| Crash area | x 1900 – 2400, y −450 … −150 | Wall, sled rail and launch rails (visual until Phase 8) |

- **Lane-change source.** The ISO 3888-1 dimensions are secondary-sourced, because the standard is paywalled. They are 15 / 30 / 25 / 25 / 15 / 15 m sections, widths 1.1 w + 0.25, w + 1 and 1.3 w + 0.25, and a 3.5 m offset.
- **Surface friction.** Each surface has a physical material with its friction, but the tyre model only reads it from Phase 3.4 (`feat/phys-surfaces`).

## Manoeuvres
`Tools/Tests/make_manoeuvres.py` writes `Tools/Tests/manoeuvres/<name>.json` from the layout. A Python test fails if the files are stale.

```jsonc
{
 "name": "skidpad_right", "description": "...",
 "start": {"x": 500.0, "y": 219.52, "yaw_deg": 0.5},       // body origin (mid-wheelbase), map frame
 "path": {"closed": true, "points": [[x, y], ...]},     // polyline the robot follows
 "phases": [
  {"name": "settle", "steer": "path", "drive": {"hold_kmh": 45}, "until": {"laps": 1}},
  {"name": "measure", "steer": "path", "drive": {"hold_kmh": 45}, "until": {"laps": 3}, "measure": true},
  ...
 ],
 "limits": {"max_lateral_error_m": 1.0, "max_rms_lateral_error_m": 0.3, "max_duration_s": 90,
            "bounds": {"x": [lo, hi], "y": [lo, hi]}}
}
```

Each phase has three parts, and ends as soon as any of its `until` conditions is met.

| Field | Values |
|---|---|
| `steer` | `"path"` (pure pursuit plus lateral PI), `"zero"`, `{"step": a, "rise_s": t}`, `{"sine_dwell": a, "freq_hz": f, "dwell_s": d}` (FMVSS 126). Steer is normalised; +1 is full right lock. |
| `drive` | `{"hold_kmh": v}` (speed PID), `{"throttle": p}`, `{"brake": p}`, `{"coast": true}`, `{"throttle_hold": true}` (keep the pedals as they are) |
| `until` | `time_s` (in this phase), `speed_kmh_above`, `speed_kmh_below`, `distance_m` (total path progress), `laps` |

The run **fails** in any of these cases:
- the lateral error exceeds `max_lateral_error_m` while following the path;
- the car leaves `bounds`;
- the run takes longer than `max_duration_s`;
- the RMS lateral error over `measure` phases exceeds `max_rms_lateral_error_m`.

Manoeuvres: `straight_accel_brake`, `straight_full_power`, `skidpad_right`, `skidpad_left`, `slalom`, `lane_change`, `step_steer`, `sine_dwell`, `bump_track`, `oval`.

## Robot driver
`DS::Robot` (`Source/DriveSim/Public/Testing/DSRobotControl.h`) is pure C++: the path, the PID, pure pursuit, steer patterns and the phase runner. `UDSTestDriver` is the actor component that feeds the runner the car's state each tick and applies the inputs it returns.

Path steering is built from three terms:
- **Pure pursuit** on a target `3 m + 0.4 s × speed` ahead.
- **Lateral PI** (0.04 rad/m, 0.02 rad/(m·s)). It is scheduled down by (12 m/s ÷ v)² above 12 m/s, because the lateral response grows with speed².
- **Yaw-rate damping** (0.04 rad per rad/s, growing in proportion to speed above 33 m/s) against the yaw rate the pursuit arc asks for.

The yaw damping is what holds the placeholder car at 120 km/h, and its growth with speed holds it at 290 km/h on `straight_full_power`. With equal tyres front and rear, the rear-heavy 911 oversteers and becomes directionally unstable above about 110 km/h. Phase 3's staggered Pacejka tyres should remove that; the damping stays, as on a real steering robot.

### In game
Open the console (`~`) and type one of these:

| Command | What it does |
|---|---|
| `ds.robot list` | Lists the manoeuvres |
| `ds.robot <name>` | Teleports the car to the start, settles it for `ds.robot.settle` seconds (default 1), and runs the manoeuvre |
| `ds.robot demo` | Runs the skidpad, slalom, lane change and straight back to back |
| `ds.robot stop` | Stops the robot and gives the keyboard back |
| `ds.robot.record 1` | Records physics telemetry for each run that follows, to `Saved/Telemetry/<time>_robot_<name>.dstl` |

The status line shows phase, speed, lateral error and progress. The result (passed/failed, max and RMS lateral error, top speed) stays on screen and is logged under `LogDSRobot`.

The speed hold is a PI controller with anti-windup: the integral holds while the pedal is saturated. Without it, the full-throttle launch overshot the skidpad's 45 km/h by 10 km/h; now it overshoots by about 4 km/h.

### Telemetry plots
To record and plot every manoeuvre headless:
```powershell
.\Tools\run_tests.ps1 -NoBuild -Filter DriveSim.Sim.Robot -PreCmds "ds.robot.record 1"
Get-ChildItem Saved\Telemetry\*robot_*.dstl | ForEach-Object { py -3 Tools\Analysis\plot_run.py $_.FullName }
```
Each run gives about 6–26 MB of telemetry and a PNG next to it, with panels for speed, the g-g diagram, and tyre force against slip.

On the placeholder car the plots show the following. Phases 3, 4 and 7 replace these behaviours.
- **Launch wheelspin.** The rear slip ratio goes far past 1 on every standing start.
- **Sine-with-dwell spin.** The car spins at 0.3 steer and 80 km/h, with slip angles near 70°. There is no ESC yet; the run still passes because it stays on the course.

### Tests
- **`DriveSim.Unit.Robot.Control`** covers the path projection sign, wrap-around, pure-pursuit sign and circle curvature, the steer-pattern shapes, the PID clamp, and the phase transitions.
- **`DriveSim.Sim.Robot.*`** runs every manoeuvre file with the default car on flat ground sized to the path, and requires each to pass its own limits. The skidpad must hold an RMS lateral error under 0.3 m.
- **`DriveSim.Smoke.ProvingGround map`** checks the map loads, with one PlayerStart and its key actors.
