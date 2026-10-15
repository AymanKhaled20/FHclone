# Phase 12: Cockpit & vehicle systems (fully working modern car)

**Status:** ⏳ · **Depends on:** Phases 11, 7 (and 9 for input, 10 for cockpit camera) · **Unlocks:** Phases 13, 18, 19, 20

## Goal
Every control and system a driver uses in a modern 992 works, both visibly and functionally:
- Ignition, battery, mirrors, indicators with self-cancel, hazards, all exterior and interior lights.
- Wipers with a rain sensor and washers; a digital cluster with real warning lights; infotainment with navigation, media, reversing camera and parking sensors.
- Drive modes, cruise and adaptive cruise, lane departure, blind-spot monitor, auto-hold.
- Windows, doors, locks, horn, seatbelt, and climate with windscreen fogging.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 12.1 | `feat/car-electrical-core` | Systems component, ignition, battery, event bus | M |
| 12.2 | `feat/car-mirrors` | 3 mirrors via scene capture, budgeted | M |
| 12.3 | `feat/car-lighting-signals` | Indicators, hazards, headlights, auto-high-beam, all lamps | M |
| 12.4 | `feat/car-wipers-washers` | Wiper modes, rain sensor, rain clearing, washers | M |
| 12.5 | `feat/car-instrument-cluster` | Digital cluster and warning-light logic | L |
| 12.6 | `feat/car-infotainment` | Navigation, media, vehicle pages, reversing camera, parking sensors | L |
| 12.7 | `feat/car-driver-assist-features` | Drive modes, cruise and ACC, LDW/LKA, BSM, auto-hold | L |
| 12.8 | `feat/car-body-controls` | Windows, doors, locks, horn, seatbelt, climate and fogging | M |
| 12.9 | `feat/car-controls-mapping` | All bindings, quick menu, look-and-click cockpit | M |

---

## 12.1 `feat/car-electrical-core`
- `UDSVehicleSystemsComponent` is a single owner of the car's electrical and comfort state. It ticks at 60 Hz on the game thread and reads sim state from Phase 2.
- **Ignition state machine:** `Off → Accessory → On (bulb check: all warning lamps lit ~2 s) → Cranking → Running`, plus `Stalled`. Push-button start/stop needs the brake pressed (as in the real car). Auto start/stop is optional (a setting; a real 992 feature).
- **12 V battery:** state of charge, loads (lights, wipers, fans, infotainment) and alternator charge when running.
  - With the realism setting on, it drains with the engine off; low voltage causes a slow crank, then "click" only.
  - Jump start or charge at the repair shop or home garage (Phase 20).
- **Event bus** `FDSVehicleEvents` (multicast delegates): IndicatorTick, LampChanged, WarningLampChanged, Chime, DoorChanged and so on. Audio (Phase 13), UI (Phase 18) and AI traffic (Phase 20) subscribe.
- Fully **serialisable** (state persists with the car).

**Tests:** the ignition sequence takes the expected time and runs the bulb check; the battery drains with headlights on and the engine off at the configured rate.

## 12.2 `feat/car-mirrors`
- **Three mirrors:** interior rear-view, driver side and passenger side. Each is a `USceneCaptureComponent2D` at the mirror's socket, oriented by **reflecting the eye→mirror vector across the mirror normal**, so the view matches what the driver's eye would see. It updates as the cockpit eye moves.
  - FOV per mirror (driver flat, passenger **convex**: wider FOV and slight barrel distortion in the material).
- **Budget on the 1660 Ti (hard limit 1.5 ms GPU at High):**
  - Resolution Low 256×128, High 512×256 (rear-view wider aspect).
  - **Staggered updates:** one mirror per frame, round-robin, so each mirror is ~20–30 Hz at 60 fps.
  - **Show flags:** no post-processing, no motion blur, no volumetric fog, no particles, no translucency, reduced Lumen (screen-space only), **hide our own car's interior**, plus distance culling at ~150 m and an HLOD-only far field.
- **Settings:** Off / Low / High. When off (or when the camera isn't in the cockpit or hood view) captures stop entirely.
- **Fold:** electric fold on lock or button (animation). Mirrors also show the **blind-spot monitor light** (12.7).
- **Damage:** mirror glass crack mask, and a detached mirror means no capture (Phase 8.4).

**Tests:** GPU profile shows ≤ 1.5 ms at High in the city district; a car approaching from behind appears correctly in all three mirrors (orientation test with known positions); no capture when in chase cam.

## 12.3 `feat/car-lighting-signals`
- **Indicators:**
  - Left and right at **1.5 Hz** (90 flashes/min, within the regulatory 60–120 range), with relay tick audio and the cluster arrow.
  - **Self-cancel:** cancels when steering returns past a threshold after having turned more than ~20° in the indicated direction.
  - **Comfort/lane-change tap:** a short press gives 3 flashes.
  - Bulb-out on damage gives **double-speed flashing** (real behaviour).
- **Hazards:** all indicators plus the cluster lamp. **Auto-on** after a severe impact (Phase 8 g-threshold) or emergency braking (BA activation above 60 km/h → brake lights flash; real "emergency stop signal").
- **Headlights:** Off / Auto / Low / High. Auto turns lights on from an **ambient light sensor**: luminance from the time of day plus tunnels (a trigger volume, or a cheap sky-visibility check). Flash-to-pass. **Auto high-beam** dims for oncoming and preceding traffic within ~400 m (cone check against car lights).
- **Other lamps:** DRLs (on when running, dimmed on the indicator side when indicating), front and rear fogs (rear fog is legally high intensity), brake lights with the third brake light, reverse lights, number plate lights, and side markers.
- **Interior:** dome light (door open, fades out), map lights, footwell and ambient lighting (colour setting), and cluster and switch backlight intensity follow the headlight state and a dimmer.
- Lamp health from Phase 8 (out or flicker).

**Tests:** indicator frequency 1.5 Hz ±2 %; self-cancel after a 90° right turn; auto lights switch in a tunnel; hazards auto-on after a crash test.

## 12.4 `feat/car-wipers-washers`
- **Modes:** Off, Single (mist), Intermittent (delay 1–5 selectable), Low (~45 wipes/min), High (~65/min), **Auto**.
- **Rain sensor (Auto):** wipe frequency from **windscreen water accumulation** (Phase 16 rain intensity × speed factor × windscreen exposure, reduced under bridges and tunnels) instead of a fixed rain value, so it reacts like a real sensor.
- **Animation:** a blade rotation curve with acceleration and park position, and the passenger blade follows a different arc (data driven from pivots).
- **Clearing rain:** the windscreen **wet/droplet mask** (render target) is wiped clear along each blade's swept arc (a GPU stamp of the swept area per frame). Rain re-accumulates. Streaks remain with worn blades (cosmetic).
- **Washer:** spray (Niagara), mask wet then three follow-up wipes then one delayed drip wipe; washer fluid level (refill at the station).
- **Rear wiper:** automatic when reversing with the front wipers on (real behaviour). The 992 may not have a rear wiper, so it's a data flag.
- **Audio:** motor, blade swish and squeak on a dry screen.

**Tests:** wipe rates match the configured values; Auto increases with rain intensity and with speed; parked position is exact after Off; the mask clears in the arc only (pixel test).

## 12.5 `feat/car-instrument-cluster`
- The 992 cluster: centre analogue-style tachometer (rendered digitally) plus two side displays. Built as **UMG widgets rendered to render targets** on the dashboard screen mesh (Widget Component in world space; update rate 30 Hz, tach needle 60 Hz).
- **Content:**
  - Tachometer with redline and shift light; speedometer (digital plus a dial view); gear indicator (P R N D or M1–8).
  - Odometer and trip A/B; fuel gauge and **range** (Phase 4.2); coolant and oil temperature and oil pressure (8.5); boost (4.3); outside temperature; clock.
  - Tyre pressure and temperature (Phase 3); g-meter; lap timer in Sport modes.
- **Warning and indicator lamps tied to real states:**

| Lamp | Source |
|---|---|
| Check engine | Phase 8.5 stage ≥ 2, misfire, over-rev damage |
| Coolant temperature | 8.5 coolant > 110 °C |
| Oil pressure | 8.5 low oil level or pressure |
| Battery / charging | 12.1 alternator fault or low SoC |
| ABS | 7.2 fault (sensor damaged) |
| ESC/PSM (flashing = active, solid = off or fault) | 7.5 |
| TCS (flashing = active) | 7.4 |
| TPMS | Phase 3 pressure below threshold or puncture |
| Brake / EPB | 5.4 parking brake engaged or line failure |
| Airbag | 8.2 deployment |
| Seatbelt | 12.8 |
| Door / hood / trunk open | 12.8 |
| Low fuel | 4.2 below reserve |
| Low washer fluid | 12.4 |
| High beam, fogs, indicators, cruise / ACC, LKA, BSM | 12.3, 12.7 |

- **Layouts:** classic, map (navigation from 12.6 in the right display), and telemetry (g-g, tyres).

**Tests:** each lamp can be triggered by forcing its source state (automation); bulb check at ignition; the cluster renders within 0.5 ms GPU.

## 12.6 `feat/car-infotainment`
- A centre touchscreen (UMG on a render target). The **cursor works from the cockpit with look-and-click** (12.9) or the quick menu.
- **Navigation:** a map of the world (Phase 15 road graph) with an A* route, turn-by-turn prompts (voice prompts are optional TTS-free pre-recorded lines, or chimes), rerouting, and destinations (petrol stations, repair shops, home garage, events).
- **Media:** radio stations (playlists that you supply as files or royalty-free music; ⚠ licensing logged), volume, and next/previous. Connected to the Phase 13 music bus.
- **Vehicle:** drive mode, assist settings (Phase 7 presets plus individual toggles), tyre page, trip computer (average speed and consumption), service and damage report (Phase 8 summary), and lighting settings.
- **Phone:** call tow truck, roadside assistance and the home garage (Phase 20 economy hooks).
- **Reversing camera:** auto-switches in reverse. A scene capture at the rear socket (budgeted like the mirrors, only active in reverse) with **dynamic guide lines bent by the steering angle** (predicted path from the bicycle model).
- **Parking sensors:** 4 front and 4 rear ultrasonic sensors (short raycasts), a top-down proximity display and **beep cadence by distance** (continuous below 30 cm). Damaged sensors go offline (Phase 8).

**Tests:** a route from A to B is computed and followed by the robot; guide lines match the actual reversing path (a 5 m test within 20 cm); beep cadence thresholds are correct.

## 12.7 `feat/car-driver-assist-features`
- **Drive modes** (Normal, Sport, Sport+, Wet; 992 naming) change real parameters:

| Parameter | Normal | Sport | Sport+ | Wet |
|---|---|---|---|---|
| Throttle map (4.1) | linear | sharper | sharpest | soft |
| PDK shift map / speed (4.4) | comfort | sport | race | early upshift |
| Damper map (5.1) | comfort | firm | firmest | comfort |
| Exhaust valve (13) | closed at low rpm | open | open | closed |
| ESC/TCS (7) | On | On | Sport | On (wet thresholds) |
| Overboost (4.3) | — | — | on | — |

- **Wet mode** is offered automatically when the road is wet (cluster prompt). The real 992 detects this with acoustic sensors in the wheel arches; we use the Phase 16 wetness under the wheels.
- **Cruise control:** set, resume, +/−; it holds speed with a PID on throttle (and engine braking downhill).
- **Adaptive cruise (ACC):** a forward "radar" cone raycast (range ~150 m) keeps the selected time gap (1.0–2.5 s), down to a stop and go. Uses the brakes via the modulator with comfort-limited deceleration (≤ 3.5 m/s²), plus a collision warning (beep and lamp) if more is needed.
- **Lane departure warning / lane keep assist:** lane position from the Phase 15 road graph lane geometry. It warns (beep or wheel vibration) when crossing without an indicator, and LKA adds a small steering torque (FFB) and assist.
- **Blind-spot monitor:** side-rear detection zones; mirror LED lit, flashing if indicating towards an occupied zone.
- **Auto-hold / hill-start assist:** holds brake pressure after stopping until throttle is applied; HSA holds 2 s on slopes.
- **Emergency brake assist / AEB** (forward collision): optional, off by default for sim purity; uses the ACC sensor.
- Every feature can be toggled in settings and infotainment.

**Tests:** ACC follows a robot lead car with gap error < 10 % at a steady speed and stops behind it without collision; LDW triggers on unsignalled crossing only; BSM lights with a car in the zone; auto-hold holds on a 20 % grade.

## 12.8 `feat/car-body-controls`
- **Windows** (2 on the coupe, plus the rear quarters if present): up/down with one-touch. Open windows change **interior audio** (wind and exhaust louder, Phase 13), let rain wet the interior (cosmetic), and add a tiny ΔCd.
- **Doors** open and close (animation on hinge pivots), **only when slow** (< 5 km/h; or forced open in a crash). Door-ajar chime and lamp. **Hood and trunk** (the 992's front trunk) open when parked.
- **Central locking:** lock and unlock (remote from on-foot in Phase 19) with indicator flash, chirp, mirror fold, and an alarm if a locked car is hit hard (siren and flashing).
- **Horn:** sound plus FFB-less; a double-tap flash sequence is optional.
- **Seatbelt:** on by default when entering. Unbelted driving above 25 km/h triggers a chime and lamp (for role-play realism; a setting to auto-belt).
- **Climate:** cabin temperature model (outside temperature, sun, A/C), with A/C, defrost, recirculation and fan speed.
  - **Windscreen fogging:** when cabin humidity and the glass temperature is below the dew point (cold, rainy outside), a fog mask grows on the inside of the glass (glass material, Phase 11).
  - **Defrost** clears it from the bottom up over ~30–60 s; heated rear window lines clear the rear.

**Tests:** a door can't open at 50 km/h; locking triggers the flash and chirp; fogging appears in the cold-rain scenario and clears with defrost in the expected time.

## 12.9 `feat/car-controls-mapping`
- Bind every system action (Phase 9 actions) for keyboard, gamepad and wheel buttons (per-wheel profiles).
- **Gamepad quick menu:** hold a button for a **radial menu** (lights, wipers, hazards, drive mode, cruise, windows, mirrors fold, engine start/stop) with time slowed (setting).
- **Look-and-click cockpit** (mouse or gamepad cursor in cockpit view): a ray from the eye highlights interactable controls (stalks, buttons, screens). Clicking operates them, with **animated stalks and buttons** (indicator stalk up/down, wiper stalk positions, start button press).
- Stalk positions reflect states set by any input (keyboard press moves the stalk visibly).

**Tests:** every system is operable from all three device classes; the look-and-click hit-test is accurate on all interactable meshes.

## Your play-test checklist (end of phase)
1. Start the car from Off (bulb check), and drive at night in the rain. Use auto lights, auto wipers, then the washers.
2. Indicate around corners and confirm self-cancel; switch on the hazards.
3. Check all three mirrors show traffic correctly. Look at the fps impact on High vs Off.
4. Use the satnav to a petrol station; reverse-park with the camera and sensors.
5. Try ACC behind traffic, and switch drive modes to feel the difference.
6. Fog the windscreen in the cold rain, then defrost it.

## Exit criteria
- [ ] Every branch merged; mirror budget ≤ 1.5 ms; all warning lamps verified.
