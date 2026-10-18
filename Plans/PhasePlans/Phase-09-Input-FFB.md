# Phase 9: Input & force feedback

**Status:** 🔨 gamepad driving (deadzones, response curve, speed-sensitive steering) merged early on 2026-10-17 for play-tests; the rest waits for Phases 5 and 7 · **Depends on:** Phase 5 (steering torque), Phase 7 (aid events) · **Unlocks:** Phases 12, 19

## Goal
First-class control on keyboard, gamepad and steering wheel, with **force feedback computed from the physics** (rack torque, road texture, kerbs, ABS pulse), and with full rebinding.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 9.1 | `feat/input-enhanced` | Input actions, contexts, rebinding, saved settings | M |
| 9.2 | `feat/input-gamepad-tuning` | Deadzones, curves, speed-sensitive steering, rumble | M |
| 9.3 | `feat/input-wheel` | Wheel and pedal device layer, calibration, rotation, soft lock | L |
| 9.4 | `feat/input-ffb` | FFB synthesis from physics plus effect mixer | L |

---

## 9.1 `feat/input-enhanced`
- **Input Actions** (`Content/DriveSim/Input/Actions/`), all created by `Tools/Editor/scripts/input_assets.py`:
  - Driving: Throttle, Brake, Clutch, Steer, Handbrake, ShiftUp, ShiftDown, Gear1–7, GearR, GearN, LookBack, LookLeft and LookRight, CameraCycle, Horn, Pause.
  - Cockpit (used in Phase 12): IndicatorLeft, IndicatorRight, Hazards, Lights, HighBeam, FlashToPass, Wipers, WiperSingle, Washer, EngineStartStop, ParkingBrake, DriveMode, CruiseToggle, CruiseSet+/−, ADCGap, QuickMenu.
  - On-foot (used in Phase 19): Move, Look, Sprint, Jump, Crouch, Interact, EnterExitVehicle.
  - Menu and photo-mode actions.
- **Mapping contexts:** `IMC_Driving`, `IMC_Cockpit`, `IMC_OnFoot`, `IMC_Menu`, `IMC_PhotoMode`, `IMC_Replay`, managed by priority in `ADSPlayerController`.
- **Rebinding:** UE5 Enhanced Input user settings (`UEnhancedInputUserSettings`), with per-device profiles saved to `Saved/Config` and through SaveGame. Conflicts are detected.
- Defaults are documented in `Docs/Controls.md` (keyboard, Xbox, PlayStation, generic wheel).

**Tests:** every action is bound in every default profile; rebinding persists across a restart; context switching (drive → menu → drive) leaves no stuck inputs.

## 9.2 `feat/input-gamepad-tuning`
- Per-axis **inner and outer deadzones**, a **linearity curve** (exponent), and trigger deadzones.
- **Speed-sensitive steering** (essential for a sim on a gamepad):
  - Maximum steering angle is limited as speed rises, to roughly the angle that produces peak front slip.
  - The limit **relaxes when the car is sliding** (counter-steer stays available).
  - Steering rate is limited, with a settable "steering speed".
  - Assist strength per Phase 7 preset.
- **Rumble:** low-frequency motor = road roughness and engine at low rpm; high-frequency = tyre slip near the limit.
  - **Impulse triggers** (Xbox): left trigger pulses with ABS activity, right trigger with TCS and wheelspin.
  - PS5 DualSense adaptive triggers through the platform API if available on Windows (⚠ check feasibility; otherwise rumble only).

**Tests:** at 200 km/h, full stick gives about the peak-slip steering angle (no instant spin); while counter-steering a slide, the full angle is available; rumble channels respond to telemetry signals.

## 9.3 `feat/input-wheel`
- Device layer `FDSWheelDevice`: **DirectInput 8** (most wheels and FFB) via a small module, `DriveSimInputDevices`, implementing `IInputDevice`.
  - GameInput (`GameInputWindows` plugin) as a fallback for axes only. RawInput is deprecated in UE 5.8.
  - Supported and tested: Logitech G29/G920/G923/G Pro, Thrustmaster T150/T300/T-GT, Fanatec CSL/DD (via DirectInput).
- **Axes:** wheel, throttle, brake, clutch, handbrake (separate devices supported). Pedal inversion, combined/separate axes, and per-pedal deadzones and gamma.
- **H-pattern shifter** (separate device) gear positions map to Gear1–7/R. With no gear engaged, it's neutral.
- **Calibration wizard** (UI in Phase 18; logic here): detects axes by "press the pedal" prompts and stores per-device GUID profiles.
- **Rotation:** the wheel's physical range (e.g. 900° or 1080°) is mapped to the **car's real lock-to-lock** (992 ⚠ about 2.6 turns ≈ 940°, from the data), so the virtual wheel matches the real one 1:1. **Soft lock** via FFB at the car's lock.

**Tests:** device enumeration and hot-plug don't crash; calibration persists per device; 1:1 rotation check (wheel at 90° shows 90° in the cockpit, Phase 12).

## 9.4 `feat/input-ffb`
- An **FFB mixer** on its own thread at ~400–1000 Hz (wheel update rate). It interpolates physics outputs (500 Hz) and sends DirectInput **constant force** plus optional periodic and spring effects.
- **Sources (all physics-driven):**
  | Channel | Source |
  |---|---|
  | **Rack torque** (main) | Phase 5 `T_rack`: Mz, mechanical trail, assist. It goes light at the front grip limit. |
  | Road texture | contact-patch roughness from the Phase 3 surface table, high-pass filtered |
  | Kerbs and impacts | suspension force spikes and the damage impulses from Phase 8 |
  | ABS pulse | modulator channel activity (pedal-pulse feel through the wheel) |
  | Engine vibration | idle and rev-limiter vibration, small |
  | Soft lock | stiff spring at the car's steering lock |
  | Damping / friction | user-tunable steering-feel damping, minimum force (to overcome gear and belt deadzone on cheap wheels) |
  | Damaged rim / bent suspension | periodic vibration from Phase 8 damage |
- **Settings:** overall gain, per-channel gains, minimum force, damping, clipping meter (UI shows a clip %), and auto-gain from a calibration lap.
- **Gamepad users:** the same signals drive rumble (9.2).

**Tests**
- Constant 0.5 g corner: steady FFB force with no noise above configured smoothing.
- At the skidpad limit the force drops (understeer cue) by at least 30 %.
- Kerb strike: a pulse appears and is clipped no more than the configured limit.
- Mixer runs at the target rate with < 2 ms latency (measured).

## Your play-test checklist
1. Gamepad: drive the proving ground at speed. Steering feels progressive, and you can catch a slide.
2. If you have a wheel: run the calibration, then feel the steering go light at the skidpad limit, kerb bumps, and the ABS pulse.
3. Rebind a few keys, restart, and check they stuck.

## Exit criteria
- [ ] Every branch merged; tested with at least gamepad, keyboard and one wheel (yours, if you have one).
