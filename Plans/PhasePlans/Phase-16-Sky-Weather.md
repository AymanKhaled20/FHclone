# Phase 16: Sky, lighting & weather

**Status:** ⏳ · **Depends on:** Phase 15 · **Unlocks:** Phase 17. Also feeds Phases 3 (wet grip), 6 (air and wind), 12 (wipers, auto lights, fog) and 13 (ambience).

## Goal
A physically based day/night cycle and a dynamic weather system that **affects physics**:
- Wet grip, aquaplaning, air density and wind.
- Car systems (rain sensor, auto lights, windscreen fogging).

Not just visuals.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 16.1 | `feat/env-time-of-day` | Sun and moon, sky, clouds, exposure, street lights | M |
| 16.2 | `feat/env-weather-system` | Weather state machine, transitions, wind, temperature | M |
| 16.3 | `feat/env-rain-wet-roads` | Rain VFX, wetness, puddles, drying, spray | L |
| 16.4 | `feat/env-fog-night` | Fog, night lighting, tunnels | M |

---

## 16.1 `feat/env-time-of-day`
- `ADSTimeOfDay`: game time with a configurable day length (default 48 real minutes per game day), pause and set (photo mode, events).
- **Sun position** from latitude, longitude, date and time (a standard solar position algorithm) → Directional Light. **Moon** with phases; stars with a night sky.
- **Sky Atmosphere** (physically based), **Volumetric Clouds** (coverage from weather), **Exponential Height Fog** with volumetric fog (budgeted), and **Sky Light** real-time capture.
- **Exposure:** physically based auto exposure tuned (EV100 range) so tunnels and night look right, with a blended exposure curve for driving into and out of tunnels.
- **Street lights** switch on at dusk via a light-sensor threshold. City Sample lights are reused, with a light budget (only nearby lights cast shadows).
- Outputs: `AmbientLux` (for Phase 12 auto headlights), and air temperature by time (combined with weather in 16.2).

**Tests:** the sun angle at solar noon on a given date and latitude matches the algorithm's reference within 0.5°; auto lights switch at the configured lux.

## 16.2 `feat/env-weather-system`
- **States:** Clear, Partly Cloudy, Overcast, Light Rain, Heavy Rain, Storm (thunder and lightning), Fog, plus Snow (optional, later).
- A Markov-chain scheduler with min/max durations, or forced by events. **Smooth transitions** (10–20 min game time) of cloud coverage, precipitation rate, wind and fog density.
- **Outputs to the sim and systems:**
  - **Air temperature, pressure and humidity** → Phase 6 air density, Phase 12 climate fogging, Phase 3 road and tyre temperatures.
  - **Wind vector plus gusts** → Phase 6 aero, foliage wind (material WPO), clouds and rain angle.
  - **Precipitation rate** → wetness (16.3), rain sensor (12.4), audio (13).
- Regional variation: a mountain vs coast multiplier (lightweight).

**Tests:** transitions are continuous (no parameter jumps); weather outputs reach every consumer (integration test reading each system).

## 16.3 `feat/env-rain-wet-roads`
- **Rain VFX:** a camera-local GPU Niagara rain with an occlusion check (no rain under bridges or in tunnels, using a height-capture depth map from above), splashes on surfaces, and lightning flashes.
- **Wetness model:**
  - Global `RoadWetness` 0–1 rises with precipitation rate and falls with drying (sun, wind, temperature).
  - **Puddle water depth** per location from the Phase 15 puddle masks × the wetness accumulation curve, giving **water depth for aquaplaning** (Phase 3.5).
  - **Drying racing line:** the dry line appears first where traffic drives, via a lower-wetness mask along lane centres and the road graph.
- **Surface visuals:** a material parameter collection that darkens albedo, lowers roughness and adds ripples in puddles and rain drops on cars (Phase 11 paint wetness) and glass (Phase 11 glass, wiped by Phase 12.4).
- **Spray:** tyre spray and mist behind cars scaled by speed and water depth (Niagara, GPU), which **reduces visibility** for following cars (a real hazard; LOD-limited).
- **Physics coupling:** the per-wheel wetness and water depth are sampled at the contact patch (a lookup into the puddle mask) and passed to Phase 3.

**Tests:** wet skidpad g matches the Phase 3 table at full wetness; the aquaplaning onset over a deep puddle matches Phase 3 tests; no rain inside tunnels.

## 16.4 `feat/env-fog-night`
- **Fog:** a density state from weather, valley fog (height-based; morning valleys), and volumetric fog that interacts with headlights (budgeted).
- **Night:** headlight IES projections (Phase 11) are the main light source in the countryside; city lights, emissive windows (City Sample) and neon. Lumen settings tuned for night (reduce noise, raise final gather quality only where needed).
- **Tunnels:** their own lighting rows, exposure handling, and fog masked out.
- Lightning lights the scene briefly.

**Tests:** visibility metric (contrast at 100 m) falls in fog as configured; night screenshots sent for review.

## Your play-test checklist
1. Set the time to dusk and watch the street lights and auto headlights turn on.
2. Trigger a storm: rain, wipers on auto, wet road feel, and puddle aquaplaning at speed.
3. Follow a car in the rain and see the spray cutting visibility.
4. Drive a foggy mountain pass at night.

## Exit criteria
- [ ] Every branch merged; physics couplings verified by tests.
