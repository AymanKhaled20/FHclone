# Phase 18: UI

**Status:** ⏳ · **Depends on:** Phases 12 (systems), 15 (road graph / map), 17 (graphics settings) · **Unlocks:** Phase 20

## Goal
A gamepad-first UI built on **Common UI**:
- A HUD that shows what matters.
- Menus for car selection, paint and **real tuning that changes the physics**.
- Full settings, a world map and a telemetry screen.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 18.1 | `feat/ui-framework` | Common UI setup, styles, input routing, screen stack | M |
| 18.2 | `feat/ui-hud` | Driving HUD and minimap | M |
| 18.3 | `feat/ui-frontend` | Title, pause, car select, paint and livery | M |
| 18.4 | `feat/ui-tuning` | Tuning screens bound to the physics data | L |
| 18.5 | `feat/ui-settings` | Graphics, audio, controls, FFB, assists, damage | M |
| 18.6 | `feat/ui-world-map` | Full-screen map, waypoints, fast travel | M |
| 18.7 | `feat/ui-telemetry-screen` | Live telemetry and g-g diagram | M |

> `feat/ui-framework` and `feat/ui-tuning` are separated from the approved plan's frontend item.

---

## 18.1 `feat/ui-framework`
- Common UI activatable widget stack (`UDSScreenBase`), with an input action data table, platform-aware button glyphs (Xbox, PlayStation, keyboard) and focus navigation.
- Style guide: typography (licensed font, logged), colour tokens, motion (fast and clean, Horizon-like), and safe zones.
- Localisation-ready (strings in tables), English first.
- A UI sound set (Phase 13 UI bus).

## 18.2 `feat/ui-hud`
- **Speed** (km/h or mph), **tachometer** arc with redline and shift light, **gear**, **boost**, fuel bar, and assist-activity icons (ABS, TCS, ESC flashes).
- **Damage status** (Phase 8: a silhouette with zones, and engine/temperature warnings), and tyre warnings.
- **Minimap**: rotating, road-graph-rendered or using the captured map texture, with the route line (satnav 12.6), POIs and event markers.
- Race HUD (Phase 20 uses it): position, lap, timer, delta to ghost and checkpoint arrows.
- **HUD modes:** Full, Minimal, Off (the cockpit uses the real cluster).

## 18.3 `feat/ui-frontend`
- **Title**, then **Continue / Free roam / Garage / Settings / Quit**.
- **Pause:** resume, map, photo mode, replay, settings, return to garage.
- **Car select / garage:** owned cars with condition (damage, fuel, mileage, Phase 20), 3D turntable with lighting.
- **Paint:** colour picker (real Porsche paint-name presets plus custom), finish (solid, metallic, pearl, matte), rim colour, caliper colour and window tint.
- **Livery:** decal placement (simple projection editor; advanced vinyl editing is out of scope for now).

## 18.4 `feat/ui-tuning`
Each parameter **edits the real physics data** (a per-car tuning overlay on `Data/Vehicles/<car>.json`, stored in the save):

| Group | Parameters (real-world ranges, clamped to plausible limits) |
|---|---|
| Tyres | cold pressure front and rear |
| Alignment | camber, toe, caster (where adjustable) |
| Springs | rate front and rear, ride height |
| Dampers | bump and rebound, low and high speed |
| Anti-roll bars | stiffness front and rear |
| Brakes | bias, pressure |
| Differential | preload, power and coast ramp (if LSD fitted) |
| Gearing | final drive (individual ratios only if aftermarket gearbox) |
| Aero | spoiler mode override |

- Each change shows its predicted effect (understeer/oversteer arrow from a quick bicycle-model estimate) and offers a **test drive** on the proving ground.
- Reset to factory. A tuning change triggers the **Phase 7 validation** in "tuned" mode for info (factory remains the reference).

## 18.5 `feat/ui-settings`
- **Graphics** (Phase 17.4 hooks), **Audio** (bus volumes, perspective, music), **Controls** (rebinding Phase 9.1, gamepad tuning 9.2, wheel calibration wizard 9.3, FFB 9.4 with a live clipping meter).
- **Assists** (Phase 7 presets plus individual), **Driving realism** (damage level Off/Cosmetic/Full, fuel consumption rate is always real, battery drain toggle, seatbelt realism), **Cockpit** (12.x feature toggles: auto-high-beam, LKA, AEB …), **Units**, **Camera** (FOV, head motion strength).
- Saved per user (SaveGame plus config).

## 18.6 `feat/ui-world-map`
Full-screen map: zoom and pan, filters (petrol, repair, events, collectibles), **set waypoint** (satnav route via the road graph), fast travel (only to discovered garages or the festival hub; a setting), and the car's location if you're on foot.

## 18.7 `feat/ui-telemetry-screen`
A live overlay or full screen:
- Tyre temperatures (3 zones), pressures, loads and slip per wheel.
- Suspension travel, **g-g diagram**, brake temperatures, and engine rpm, torque and boost.
- Aids activity timeline.
- For sim fans and as a dev tool. Data from Phase 2 telemetry.

## Your play-test checklist
1. Navigate everything using only a gamepad.
2. Tune the car (soften the rear ARB, add front camber), test drive, and feel the change.
3. Paint the car, set a waypoint on the map and follow it.

## Exit criteria
- [ ] Every branch merged; full gamepad navigation works; tuning round-trips into the physics and the save.
