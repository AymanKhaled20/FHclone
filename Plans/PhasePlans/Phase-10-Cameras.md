# Phase 10: Cameras & replay

**Status:** ⏳ · **Depends on:** Phase 2 (sim state, determinism) · **Unlocks:** Phases 12, 18, 20

## Goal
Cameras that sell speed and weight without causing nausea:
- Chase cameras.
- Physics-driven interior cameras.
- A Forza-style photo mode.
- A full replay system built on deterministic re-simulation (or the fallback state recording from the Phase 2 spike).

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 10.1 | `feat/camera-framework` | Camera manager, modes, smooth transitions | S |
| 10.2 | `feat/camera-chase` | Near and far chase cameras | M |
| 10.3 | `feat/camera-interior` | Bumper, hood and cockpit cameras with g-force head motion | M |
| 10.4 | `feat/camera-photo-mode` | Photo mode | M |
| 10.5 | `feat/camera-replay` | Replay recording, playback, TV cameras, scrubber | L |

> `feat/camera-framework` is added so every camera mode builds on one manager rather than ad-hoc components.

---

## 10.1 `feat/camera-framework`
- `ADSPlayerCameraManager` with a **mode stack**: Chase near, Chase far, Bumper, Hood, Cockpit, plus the special modes (Photo, Replay, OnFoot from Phase 19, Cinematic).
- Mode blends with easing (0.3 s), cycled with CameraCycle. Each mode is a `UDSCameraMode` object (`UpdateView(DeltaTime, State) → FMinimalViewInfo`).
- Cameras read **interpolated sim state** (Phase 2) so they're smooth at any frame rate.
- Camera collision handled per mode; FOV and per-mode user settings are saved.

## 10.2 `feat/camera-chase`
- **Position:** a target point behind and above the car. Follow is a **critically damped spring** (separate stiffness for position and rotation).
- **Yaw** aligned to the **velocity vector** blended with car heading: in a drift the camera shows the slide rather than staying glued to the car's nose. The blend depends on the slip angle.
- **Speed feel:** FOV widens and distance grows slightly with speed (configurable). Subtle high-frequency shake from road roughness at speed.
- **Look-back** (instant), look left/right, and free orbit on the right stick with auto-recenter after 2 s.
- **Collision:** sphere sweep to avoid clipping walls and tunnels, with smooth push-in.
- **Impact shake:** scaled by the Phase 8 impact g.

**Tests:** camera never inside geometry in a tunnel test; no jitter at 30 vs 144 fps (variance check on the camera path); drift camera angle follows the slip angle.

## 10.3 `feat/camera-interior`
- **Cockpit:** eye point at the driver's head socket (Phase 11 car asset), with a natural FOV (default ~70° vertical, user setting) and seat-position adjustment.
- **Head motion from measured g-forces** (chassis acceleration at the seat): a **spring–damper neck model**. The head lags under acceleration, braking and cornering, and bumps come through with damping. Strength 0–100 %; default subtle to avoid motion sickness.
- **Look-to-apex:** gentle yaw towards the steering direction and yaw rate (optional).
- **Hood and bumper cameras:** fixed to the body with minimal motion. They show body pitch and roll from the real suspension (Phase 5).
- Mirrors, the cluster and everything in the cockpit are visible (Phase 12 makes them work).
- Optional **head tracking** (TrackIR/OpenTrack via FreeTrack protocol, ⚠ feasibility).

**Tests:** under a 1 g steady brake, head offset settles at the configured value without oscillation; with head motion off, the view is rigid.

## 10.4 `feat/camera-photo-mode`
- Entering **pauses the simulation** (physics frozen, Niagara paused optionally).
- **Free camera:** orbit and fly within a radius of ~30 m of the car, with collision.
- **Controls:** focal length 10–200 mm (via a CineCamera), aperture and focus distance (depth of field with bokeh), auto-focus on the car, exposure compensation, roll, shutter-speed simulation (motion blur from recorded velocity), filters (LUTs), vignette, grain, frames and a logo/watermark toggle.
- Lighting options: time-of-day scrub (when the session allows), and a car-lights toggle.
- **Capture:** `HighResShot` up to 4× resolution (VRAM-limited on 6 GB, so a cap is enforced), saved to `Saved/Photos/` with metadata.

**Tests:** a photo at 2× resolution saves under 8 s on the 1660 Ti; DoF focuses on the selected point; leaving photo mode restores the sim exactly (state hash equal).

## 10.5 `feat/camera-replay`
- **Recording** (always on, ring buffer of the last 5 minutes; plus full race recordings):
  - **If deterministic (Phase 2 spike = yes):** record the initial state + inputs per physics step (tiny) + periodic keyframes every 5 s for scrubbing.
  - **Otherwise:** record the car transforms, wheel states and key sim channels at 60 Hz (larger but robust).
  - Other cars and AI are recorded the same way. World events too (broken props, detached parts).
- **Playback:** play, pause, slow-motion (0.1×–1×), rewind and a timeline scrubber (keyframe seek plus re-sim or interpolation).
- **Replay cameras:**
  - All player cameras.
  - **TV-style trackside cameras**: auto-placed along the recorded path every ~150 m, picking the closest visible one, with zoom-tracking.
  - Helicopter, chase-drone and free camera.
- Audio is re-driven from the replayed sim signals (Phase 13).
- Replay files are saved for ghosts (Phase 20) and for "save highlight".

**Tests:** a 2-minute replay reproduces positions within 1 cm (deterministic mode) or exactly (state mode); scrubbing to any time takes under 0.5 s; replay file size is within budget (logged).

## Your play-test checklist
1. Cycle all cameras while driving hard. Chase cameras feel fast but stable; the cockpit head motion isn't nauseating.
2. Take three photos in photo mode with depth of field.
3. After a crash, open the replay, scrub back, and watch it from TV cameras.

## Exit criteria
- [ ] Every branch merged; no camera clipping in the tunnel test; replay round-trip test green.
