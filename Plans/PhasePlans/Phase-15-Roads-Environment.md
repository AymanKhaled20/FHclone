# Phase 15: Roads & environment

**Status:** ⏳ · **Depends on:** Phase 14 · **Unlocks:** Phases 16, 18, 19, 20

## Goal
A drivable network outside the city that connects with it, with correct camber and surfaces. Plus:
- PCG biomes and props.
- **Service locations**: petrol stations, repair shops, a dealership, a home garage and a festival hub.
- Landmarks.

Everything is generated from data by scripts.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 15.1 | `feat/world-road-graph` | Global road-graph data model and tools | M |
| 15.2 | `feat/world-road-network` | Spline road builder, terrain conforming, camber, bridges, tunnels | L |
| 15.3 | `feat/world-road-materials` | Road materials, markings, puddle masks, surfaces | M |
| 15.4 | `feat/world-pcg-biomes` | PCG biomes with size-tagged trees | L |
| 15.5 | `feat/world-props` | Roadside furniture, villages | M |
| 15.6 | `feat/world-service-locations` | Petrol stations, repair shops, dealer, home garage, festival hub | M |
| 15.7 | `feat/world-landmarks` | Viewpoint, long bridge, dam, airfield, coastal road | M |

> `feat/world-road-graph` and `feat/world-service-locations` are split out as separate features.

---

## 15.1 `feat/world-road-graph`
- `Data/Roads/road_graph.json`:
  - **Nodes:** junctions, with position, junction type (T, cross, roundabout, interchange) and signal or priority rules.
  - **Edges:** a polyline/spline control-point list, **road class** (motorway, A-road, country, city street from 14.5, dirt, offroad trail), lanes each way, lane width, speed limit, surface id, camber profile, and bridge/tunnel flags.
- `Tools/World/road_graph.py`:
  - Author/generate the countryside network: connect the city exits to villages, landmarks and loops; follow the terrain with a grade limit (≤ 10 % paved, 20 % dirt) using A* over the heightmap cost.
  - Smooth into curves with sensible minimum radii per class.
  - Compute the **design speed** per curve from a realistic superelevation and friction, for signage and AI speed hints.
- `UDSRoadGraphSubsystem` (runtime): loads the graph for navigation (12.6), AI (20), lane assist (12.7) and the map (18).

**Tests:** the graph is connected (single component); no curve is below the minimum radius for its class; A* routes exist between all service locations.

## 15.2 `feat/world-road-network`
- `Tools/Editor/scripts/build_roads.py`:
  - Landscape splines **or** spline-mesh roads (chosen by performance testing; spline meshes with Nanite are preferred for quality).
  - **Cross-section profiles per class:** lanes, painted lines, shoulder, kerbs, verge, ditch, guardrail and posts, cat's-eyes.
  - **Terrain conforming:** flatten under the road corridor with smooth embankment and cut falloff (landscape edit layers so it can be re-run), plus **superelevation (banking)** on curves per the design speed, with transitions.
  - **Junctions:** meshes or generated decals for intersections and roundabouts.
  - **Bridges:** span meshes with piers over rivers and valleys. **Tunnels:** portals plus a bored tunnel mesh, lighting (Phase 16) and a reverb volume (13).
  - **Signage:** speed limits, curve warnings (chevrons where design speed < limit), place names and the motorway gantry.
- Physical materials per segment (surface id from the graph).

**Tests:** drive every edge with the AI robot from Phase 2.4 at its design speed; it must not leave the road (validates camber and curvature); no z-fighting or gaps (trace sampling along roads); tunnels are watertight.

## 15.3 `feat/world-road-materials`
- Road master material layers:
  - New asphalt, **worn asphalt** (polished wheel tracks are slightly lower μ, a surface sub-id), cracks, patches and tar snakes, and concrete slabs with joints (audio thumps).
  - Dirt road (ruts) and gravel.
- **Markings:** painted lines (surface sub-id with **lower wet grip**, Phase 3.5), arrows, crosswalks and stop lines; wear varies.
- **Puddle masks:** generated from road geometry dips plus noise. Fed to the Phase 16 wetness system (water depth for aquaplaning) and visuals.
- Rubber build-up and skid-mark decals (dynamic skid marks from the player via a decal pool are added in Phase 20).

## 15.4 `feat/world-pcg-biomes`
- **Biomes** from the Phase 14 masks: temperate forest (oak, beech, pine), meadow, farmland (fields and hedgerows), coastal scrub, rocky highlands, riverside (willows, reeds).
- **PCG graphs** per biome: density by slope, height and wetness; **exclusion** of road corridors (+6 m sightline clearance), buildings and service locations; scatter rocks, grass and flowers.
- **Size tagging for crash physics (Phase 8.7):** every tree instance stores **trunk diameter** from its mesh variant and scale. Small trees and saplings (< 15 cm), bushes and hedges carry a breakable/flattenable tag; big trees are solid.
- **Licensed foliage** (paid or Fab packs first), with the free/CC0 fallback, logged.
- Performance: Nanite foliage where supported, HISM culling distances, and density scalability (Phase 17).

**Tests:** no trees on roads (overlap query along all roads returns 0); size tags exist on 100 % of tree instances; PCG regeneration is deterministic by seed.

## 15.5 `feat/world-props`
- Roadside: guardrails, crash barriers, concrete barriers, bollards, lamp posts (countryside), signs, fences, walls, bus stops, post boxes and bins. Most are **breakable variants** from Phase 8.7.
- **Villages:** 2–3 small clusters using City Sample buildings or a licensed rural building pack (houses, church, pub, petrol station).
- Parking areas and lay-bys.

## 15.6 `feat/world-service-locations`
Each location is an actor blueprint with interaction volumes (used on foot in Phase 19 and by the economy in Phase 20):

| Location | Count | Contents |
|---|---|---|
| **Petrol stations** | 4 (2 city, 2 countryside) | pumps (refuel interaction, Phase 4.2), shop entrance, air/water (tyre pressure), car wash (cleans dirt from Phase 8.8) |
| **Repair shops** | 3 | service bay, counter interaction, repair-quote UI hook, tow-truck drop-off point, parking for repaired cars |
| **Car dealership** | 1 | showroom (buy cars, Phase 21) |
| **Home garage** | 1 | player base: car storage, paint and tuning (Phase 18), save point, spawn |
| **Festival hub** | 1 | event starts (Phase 20), music, crowd |

- Navigation POIs are registered in the road graph (12.6 satnav, 18 map).

## 15.7 `feat/world-landmarks`
Scenic viewpoint (photo-mode spot), **long bridge** across a valley or estuary, a **dam** with a road on top, an **airfield** (runway used for top-speed runs and drag events), a **coastal cliff road**, and a mountain pass with hairpins.

## Your play-test checklist
1. Do a free-roam drive: city → motorway → country roads → mountain pass → coast. Roads should feel natural, with banking in the right places.
2. Check signage matches how fast corners really are.
3. Visit each service location type.
4. Drive off-road through small trees vs into a big tree (with Phase 8 merged).

## Exit criteria
- [ ] Every branch merged; the AI robot completes every road edge; no trees on roads.
