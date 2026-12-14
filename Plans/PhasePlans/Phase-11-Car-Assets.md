# Phase 11: Car assets & materials

**Status:** ⏳ · **Depends on:** Phase 1 (can start early, in parallel with physics) · **Unlocks:** Phases 8.3–8.4 (real mesh), 12, 13

## Goal
The **real Porsche 911 Carrera (992)** in game:
- A full interior and correctly separated parts.
- A physically based car paint with damage and dirt layers.
- Working lights and glass, an animated interior, and glowing hot brakes.
- Dimensions matching the physics reference to within 1 %.

Plus a repeatable **import pipeline** for every future car.

## 🧑 Your steps in this phase
1. Review my **shortlist** (2–3 models, with price, licence, polycount, interior quality and part separation).
2. **Buy** the chosen model yourself, then download it (or tell me the file location).

## MVP placeholder (2026-12-14)
Until the real model is in, the car is a generated stand-in: `Tools/World/car_placeholder.py` lofts a low-poly body with a 911's proportions from the cited length, width, height and wheelbase, and `Tools/Editor/scripts/import_car_placeholder.py` imports it as `SM_911_Placeholder` with paint, glass and tyre materials. It's made in the repo, so it carries no third-party licence. The pawn uses it whenever the asset exists and keeps the engine cylinders for wheels. 11.1 replaces it.

## Picked so far (2026-10-18)
- **Hero car model (free, picked by you): [2019 Porsche 911 Carrera 4S (992), Ddiaz Design](https://sketchfab.com/3d-models/2019-porsche-911-carrera-4s-992-4e324fdfada24355aba3f34cf09a9552)** on Sketchfab.
  - Licence CC BY-NC-SA 4.0: private, non-commercial use, with credit to Ddiaz Design kept in `Docs/Assets/sources.md`. Changed versions carry the same licence.
  - 55.3k triangles. The interior and part separation aren't stated, so 11.1 checks them against the hard requirements (full interior, separate doors, hood, wheels, steering wheel) once it's downloaded.
  - ⚠ The page says it's "based on a Gear Club 2 3d model", so it's probably taken from that game, and the uploader may not have had the rights to share it. It stays fine for this private project; if the project ever goes commercial, it has to be replaced.
  - It's the all-wheel-drive 4S: the body is close enough to the Carrera, and the physics doesn't use the model's dimensions until 11.6 checks them.
- **Fallbacks if it fails the checks:** paid [NLM Porsche 992 Carrera 4S (2022)](https://sketchfab.com/3d-models/porsche-992-carrera-4s-2022-4c4e359d86af47159ae23b605ab8c83d) (detailed interior, opening doors and hood, 700k triangles); free [remictrr 2020 Carrera 4S](https://sketchfab.com/3d-models/realistic-new-2020-porsche-911-carrera-4s-992-5c3d430571c04573bdb4fc35f3dd56de) (original Blender model, about 1 million triangles, licence and download still to confirm).

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 11.1 | `feat/cars-sourcing-licensing` | Shortlist, licence checks, `Docs/Assets/sources.md` | S |
| 11.2 | `feat/cars-import-pipeline` | Import script, part splitting, sockets, pivots, LODs | L |
| 11.3 | `feat/cars-paint-material` | Master paint and layered damage, dirt and wet | L |
| 11.4 | `feat/cars-lights-glass` | Light materials and components, glass | M |
| 11.5 | `feat/cars-interior-animation` | Steering wheel, paddles, hands, driver | M |
| 11.6 | `feat/cars-hero-integration` | Hook the mesh to the sim, dimension checks, wheels, brakes, spoiler | M |

---

## 11.1 `feat/cars-sourcing-licensing`
- **Search:** Fab, Sketchfab (store and downloadable), TurboSquid, CGTrader, Hum3D, using the browser pane (read-only browsing; buying is yours).
- **Hard requirements checklist** (each candidate is scored):
  - [ ] 992-generation 911 Carrera (not a 991 or GT3, unless you pick it)
  - [ ] **Full modelled interior**: dashboard, seats, steering wheel with buttons, stalks, door cards, mirror housings
  - [ ] **Separate meshes**: 4 wheels (tyre and rim), brake discs and calipers, 2 doors, hood, trunk, front and rear bumpers, 2 mirrors (glass separate), wipers (2), steering wheel, spoiler, light lenses and glass, windows (separate per window if possible)
  - [ ] Real-world scale or scalable; clean topology; UVs suitable for damage masks (a second UV set or a non-overlapping UV0)
  - [ ] PBR textures or clean material slots
  - [ ] LOD0 ≤ ~300k triangles (or reducible), so Nanite and LODs are feasible
  - [ ] **Licence allows private, non-commercial use in a game engine** (read in full; noted)
- **Output:** `Docs/Assets/shortlist-911.md` with pros and cons, and `Docs/Assets/sources.md` updated after purchase (asset, store, licence type, date, purchaser = you).

## 11.2 `feat/cars-import-pipeline`
- `Tools/Editor/scripts/import_car.py --car porsche_911_992 --src <path>`, driven by `Data/Vehicles/<car>.import.json` (a part-name mapping from source mesh names to our part ids, pivots, socket positions and materials).
- **Steps the script performs:**
  1. Import FBX/GLB (or convert other formats with Blender CLI if needed; ⚠ only if Blender is installed, and I'll ask first).
  2. Units and axis fix-up; **measure** wheelbase, track, length, width, height and wheel radius.
  3. Split/attach meshes into **parts** per the mapping (detachable parts for Phase 8.4).
  4. Set **pivots**: door hinges, hood/trunk hinges, wiper pivots, steering-wheel axis, mirror fold axes, spoiler hinge.
  5. Create **sockets**: wheel centres, light positions (head, DRL, brake, reverse, indicators front, side and rear, fog), mirror capture points, cockpit eye, exhaust tips, tow hook, driver seat (for Phase 19 enter/exit animation).
  6. Generate **collision zones** (Phase 8.1 hull sets).
  7. **LODs** (auto plus manual reduction for the interior at distance) or Nanite for opaque body parts (the paint WPO is compatible).
  8. Create material instances from our masters (11.3, 11.4) and assign them by slot mapping.
  9. Write a `UDSCarVisualDefinition` data asset linking all of it.
- Idempotent: re-running replaces everything owned by that car folder.

**Tests:** the script runs end-to-end headless; every part id in the mapping resolves; the dimension report is written.

## 11.3 `feat/cars-paint-material`
- `M_CarPaint_Master` (with Substrate if stable in 5.8, else the clear-coat shading model):
  - **Base** colour; **metallic flakes** (procedural flake normal map, sparkle density and size, flake colour for pearlescent); **clear coat** (roughness, orange-peel normal at low strength).
  - Finish presets: solid, metallic, pearl, matte, satin, chrome-ish.
  - **Livery:** decal slots projected in UV space (a 2-layer decal atlas with masks).
  - **Damage layers** (driven from Phase 8 render targets): dents (normal perturbation plus the WPO lattice from 8.3), scratches (clear coat removed, then paint, then primer, then bare metal by depth), and paint chips.
  - **Environment layers:** dirt (world-aligned and wheel-arch masked), mud, dust; **wetness** (darker base, smoother coat, droplets normal) from Phase 16 rain; **snow** accumulation on top surfaces (optional).
- Other masters: `M_CarRubber` (sidewall text, wear), `M_CarRim` (metal finishes), `M_CarInterior_*` (leather, Alcantara, carbon, plastics), `M_CarChrome`, `M_CarCarbon`.
- Paint colour presets include **real Porsche colour names** (private project) with matched values.

**Tests:** a material render-test map captures the car in 6 lighting setups (sent to you); shader instruction count is within budget; all damage and dirt parameters animate correctly.

## 11.4 `feat/cars-lights-glass`
- **Lights:** each lamp has (a) an emissive material instance on the lens, with intensity driven by state, and (b) a real light component where needed:
  - Headlights: spot with **IES profile** (low and high beam), shadows on (budgeted: hero car only).
  - Brake, reverse and indicators: emissive plus small point lights, no shadows.
  - Driven by `UDSVehicleSystemsComponent` (Phase 12). This phase exposes `SetLampState(lampId, intensity)`.
- **Lens materials:** clear with an internal reflector look; **damaged state** (cracked texture, light out or flicker) from Phase 8.
- **Glass:** windscreen, side and rear windows, with tint, thin-glass translucency approximation (or Lumen-friendly translucent), dirt and rain layers (Phase 16), a crack mask (Phase 8.8), and a **fog mask** (Phase 12 climate).
- **Mirror glass:** a material that displays a render target (wired in Phase 12).

## 11.5 `feat/cars-interior-animation`
- **Steering wheel** rotation = the sim steering-wheel angle (1:1 with a real wheel, Phase 9). **Paddles** animate on shifts.
- **Driver:** an optional driver body with **hands IK on the steering wheel** (hand positions at 9 and 3 o'clock, crossing hands past ±120°), plus a foot-pedal animation for the interior camera's lower view.
  - Driver mesh from the Phase 19 character (same MetaHuman or crowd character), so getting out shows the same person.
- **Stalks and buttons:** pivot-ready; animated by Phase 12 actions.
- **Seat:** adjustable eye-point offset (Phase 10).

## 11.6 `feat/cars-hero-integration`
- Attach the visual definition to `ADSVehiclePawn`: the body follows the chassis; **wheels** follow the sim (spin from ω, steer angle, suspension travel, camber); **brake calipers** stay fixed to the knuckle while discs spin.
- **Brake disc glow:** emissive driven by Phase 5 disc temperature (blackbody colour ramp from ~400 °C).
- **Wheel blur:** a motion-blur-friendly spoke blur material swap at high ω.
- **Spoiler** animation driven by the Phase 6 active spoiler state.
- **Dimension check (automated):** the measured mesh wheelbase, track front and rear, wheel radius, and overall length, width and height are compared with `Docs/Reference/911-carrera-992.md`. **±1 %** or the test fails. Mismatches mean a wrong model or scale.
- Exhaust tip sockets feed Phase 13 audio sources and backfire flame VFX.

**Tests:** dimension check green; wheels visually match contact (no floating or sinking at rest or under compression, measured by a trace); disc glow at 600 °C on the hot-brake test.

## Your play-test checklist
1. Look at the 911 in the 6-light render captures. Is the paint convincing?
2. Drive it and check wheels, steering wheel, paddles and spoiler all move correctly.
3. Brake hard repeatedly at night and watch the discs glow.
4. Try 3 paint colours and a finish.

## Exit criteria
- [ ] Every branch merged; dimension check green; licence logged.
