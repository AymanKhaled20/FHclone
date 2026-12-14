# Telemetry

Every physics step (500 Hz) can be recorded as one frame of float channels (179 in version 2). The channel list lives in one place, `Source/DriveSimPhysics/Public/Sim/DSTelemetryChannels.def`, and the C++ enum, the names, the units and the file header are all generated from it.

## Recording
- **In game:** open the console (`~`) and type `ds.telemetry start <tag> [seconds]`. Stop it with `ds.telemetry stop`. With no seconds, it records until you stop it.
- **From code:** call `ADSVehiclePawn::GetTelemetry()->StartRecording(Tag, Seconds)`. A duration is converted to an exact step count (10 s = 5000 frames).
- **Output:** `Saved/Telemetry/<yyyymmdd_hhmmss>_<tag>.dstl`. The log prints the path, the frame count and any dropped frames.

## Data path
1. `UDSTelemetryRecorder` (on the pawn) creates an `FDSTelemetryRing` and hands it to `UDSVehicleSimComponent`. The component forwards it to the physics-thread callback with each input.
2. After each model step, the callback calls `Ring->RecordStep(state)`. If recording is armed, `FillTelemetryFrame` converts the state into a frame and pushes it into the SPSC ring.
   - The ring holds 4096 frames (about 8 s).
   - Frames that do not fit are counted as dropped, never blocking.
   - The step budget (how many steps to record) is decremented on the physics thread, so the frame count is exact whatever the game frame rate.
3. The recorder ticks post-physics on the game thread. It drains the ring and appends the raw frames to the file. When the budget runs out (or Stop is called), it checks that no push is in flight, drains once more and closes the file.

Cost: recording plus draining measures well under the 0.05 ms per-step budget (`DriveSim.Sim.Telemetry`).

## `.dstl` format (version 2, little-endian)
| Field | Type |
|---|---|
| magic | `"DSTL"` |
| version | u32 = 2 (version 2 added the differential channels; the layout is unchanged) |
| header bytes | u32, offset of the first frame |
| channels | u32 |
| rate | f32, Hz |
| tag | str |
| per channel | str name, str unit |
| frames | `channels × f32`, one per step, to end of file |

`str` is a u16 byte length followed by UTF-8 bytes. The frame count is `(file size − header bytes) / (4 × channels)`. A partial trailing frame, which can be left by a crash mid-write, is ignored by the reader.

**Changing channels:** add new channels at the end of a group, then bump `TelemetryFileVersion`. Readers find columns by name, so old files remain readable.

## Conventions
- **Body frame:** X forward, Y right, Z up.
- **Ax, Ay, Az:** the CoG's kinematic acceleration in g, without gravity. So Az reads 0 at rest, and +Ay means accelerating to the right.
- **Angles:**
  - Pitch is positive nose-up.
  - Roll is positive with the right side down.
  - Yaw is the heading from world +X, positive turning right.
  - The rate channels are the time derivatives of those angles, with the same signs.
- **SlipAngle:** in degrees, `atan(Vy/|Vx|)` at the contact patch. Positive when the patch slides to the right.
- **Not yet modelled:** channels for subsystems that don't exist yet (tyre temperatures, engine, aids) record 0. `dstl.py info` lists the channels that carry data.
- **EngineTorque:** until Phase 4 it holds the total wheel drive torque.
- **Precision:** `Time` and `Step` are float32. They are exact to about 4.6 hours of recording (2^23 steps).

## Analysis tools (`Tools/Analysis/`)
| Script | What it does |
|---|---|
| `dstl.py info latest` | Summary of the newest recording |
| `dstl.py csv <file> [out]` | CSV export: a `#` metadata line, a names row, a units row, then values with 9 significant digits. This round-trips float32 bit-exactly; `dstl.from_csv` reads it back. |
| `plot_run.py latest` | One-page PNG with speed, the g-g diagram, Fx vs slip ratio and Fy vs slip angle (front vs rear). Engine rpm and tyre-temperature panels are added when those channels have data. |
| `report_card.py --run latest --reference ref.yaml --out <path>` | Checks a run against reference checks: a channel, a reduction (`max`, `min`, `mean`, `first`, `last`, or `at` a time), an optional time window, and a target with a tolerance. |

Their unit tests are in `Tools/Analysis/tests/`, and `Tools/run_tests.ps1` runs them.

## Debug overlays
| Console | Shows |
|---|---|
| `ds.debug.forces 1` | At each contact patch:<br>• Fz arrow (blue)<br>• tyre-force arrow Fx+Fy (orange)<br>Plus the CoG and velocity vector (yellow), drawn over the car. Scale: 1 m of arrow per 5 kN. `ds.debug.forces 2` adds the friction circle μ·Fz (green). |
| `ds.cam 0–3` | Camera: 0 chase, 1 side view, 2 front-right wheel close-up, 3 rear-right wheel close-up. Side views show the body as a wireframe and turn off motion blur. |
| `ds.debug.graph 1` | The last 5 s of slip angle (±12°) and slip ratio (±0.3) per wheel, with a legend showing current values. Drawn only for the vehicle you are driving. |
