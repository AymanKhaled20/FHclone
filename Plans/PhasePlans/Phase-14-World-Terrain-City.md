# Phase 14: World terrain & City Sample city

**Status:** ⏳ · **Depends on:** Phase 1 (runs in parallel with physics) · **Unlocks:** Phases 15–17, 19

## Goal
A streamed **World Partition** open world:
- A **city district built from City Sample** (from your Fab library), sized to what this machine can edit.
- A **procedural countryside** around it (~4 × 4 km in total for the slice) with an eroded heightmap and an auto-landscape material.

## 🧑 Your steps in this phase
1. In the Epic launcher: **Fab Library → City Sample → Create Project** to a separate folder, e.g. `D:\` or `C:\UE\CitySample` (~100 GB). Tell me the path.
2. (Strongly recommended before this phase) **upgrade to 32 GB RAM.**

## ⚠ Hardware constraint
Epic recommends 64 GB RAM for City Sample. On 16 GB:
- **Never open `Big_City_LVL`** in the editor.
- We only open `Small_City_LVL` (headless where possible) and **migrate assets**, not maps.
- Every editor script runs with `-NullRHI` where possible to save VRAM and RAM.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 14.1 | `feat/world-citysample-import` | Inventory and migrate the City Sample kit into DriveSim | L |
| 14.2 | `feat/world-heightmap-gen` | Python heightmap generator with erosion | M |
| 14.3 | `feat/world-landscape-partition` | World Partition landscape, streaming, HLOD, data layers | M |
| 14.4 | `feat/world-landscape-material` | Auto-material, RVT, textures | M |
| 14.5 | `feat/world-city-district` | Scripted city district layout from the kit | L |

---

## 14.1 `feat/world-citysample-import`
1. **Inventory script** (`Tools/Editor/scripts/citysample_inventory.py`, run inside the City Sample project headless): lists the modular building kit, road/sidewalk/intersection pieces, street props, materials and master materials, Mass Traffic and Mass Crowd plugins and assets, crowd characters, the vehicle set, and HDRIs. Output: `Docs/World/citysample_inventory.md` with sizes.
2. **Selection** (written to `Data/World/citysample_migrate.json`): only what we use.
3. **Migrate:** the UE asset migration (`AssetTools.migrate_packages`) to `Content/CitySample/` in DriveSim, keeping folder structure so references stay intact. City Sample **plugins** (MassTraffic, MassCrowd, ZoneGraph, CitySampleSensorGrid and so on) are copied into `Plugins/` and enabled.
4. **Licence:** City Sample is under the Epic content licence (UE-only use). Logged in `Docs/Assets/sources.md`.
5. **Surfaces:** assign `UDSPhysicalMaterial` surface ids (Phase 3.5) to City Sample materials (asphalt, concrete, cobble, painted lines, metal grates, grass) via `assign_surfaces.py`.
6. **Proving ground swap:** the Phase 2.4 script swaps placeholder materials and props for City Sample ones.

**Tests:** DriveSim opens with no missing references (a reference-check commandlet); git LFS size is reported (expected in the GBs); the proving ground uses the City Sample materials.

## 14.2 `feat/world-heightmap-gen`
`Tools/World/heightmap.py` (numpy/scipy), deterministic by seed:
- **Base:** multi-octave fBm plus **ridged noise** for mountains, with domain warping for natural shapes.
- **Shaping:** a coastline (signed-distance falloff to sea level), a **flat zone** where the city sits (height-flattened with a smooth blend), river valleys carved along spline paths, and a mountain range on one side.
- **Erosion:** **hydraulic** (droplet-based, ~200–500k droplets) and **thermal** (talus angle) passes for realistic drainage and slopes.
- **Output:** 16-bit grayscale PNG at a UE-landscape-legal resolution (e.g. **4033 × 4033** for ~4 km at 1 m/px), plus masks (slope, flow/wetness, sediment, cliffs) as 8-bit PNGs for materials and PCG.
- Preview renders (hillshade PNG) sent to you for approval before import.

**Tests:** resolution is landscape-legal; the city zone is flat within ±0.5 m; same seed gives a byte-identical output.

## 14.3 `feat/world-landscape-partition`
- Map `Maps/OpenWorld` with **World Partition** on. Landscape imported from the heightmap, with Z scale computed for the chosen height range and the city zone at the right elevation.
- **Streaming:** grid cell sizes tuned for driving speed (larger cells and loading range for the main grid, ~2 km at our max speed); streaming sources include the vehicle with a forward offset at speed so the world loads ahead of you.
- **HLOD** layers (instanced and merged) for distant terrain, buildings and foliage. Build via a commandlet (`WorldPartitionBuilderCommandlet`, HLODs).
- **Data layers:** weather variants and events (Phase 20).
- **Minimap and world-map capture:** a top-down orthographic render to texture (for Phase 18).
- **Water:** sea and river via the Water plugin (or a simple sea plane on a budget), with a physics water volume for Phase 19 swimming and car submersion (an engine hydrolock is a later possibility).

**Tests:** driving at 250 km/h across the map with streaming has no holes or pop-in closer than 300 m (automated flythrough with a streaming-state check); memory stays under the budget (logged).

## 14.4 `feat/world-landscape-material`
- `M_Landscape_Auto`: layers grass (2 variants), rock, cliff, dirt, sand, gravel, snow (peaks), wet mud (riverbanks from the flow mask).
  - Blending by **slope, height, curvature and masks** from 14.2. Paint layers exist for manual overrides by script (roads in Phase 15).
- Textures: **licensed or paid first** (Fab/Quixel-style scanned surfaces if in your library or purchased), then the **Poly Haven CC0** fallback (API download script).
- **Runtime Virtual Texture** for performance; macro variation, distance blend and anti-tiling (stochastic or texture bombing); Nanite tessellation/displacement only if the budget allows (the 1660 Ti will likely disallow it).
- Each layer maps to a **surface id** (Phase 3.5), so grip changes with the ground.

**Tests:** material compiles within instruction budgets; screenshot set from 6 viewpoints sent to you; surface-id probe at test points returns the expected surface.

## 14.5 `feat/world-city-district`
- `Tools/World/city_layout.py` writes `Data/World/city_layout.json` (a block grid with variation, a downtown core, a highway interchange, a harbour, alleys, a park, a parking garage, and a tunnel connection to the countryside).
- `Tools/Editor/scripts/build_city.py` places City Sample **road kit pieces** (lanes, intersections, crosswalks, sidewalks), **modular buildings** (procedural facade assembly, with density by zone), **street furniture** (lamps, signs, hydrants, benches, bins and traffic lights; breakables come in Phase 8.7), and parked cars.
- District size ~1.5 × 1.5 km at the start, expandable.
- **ZoneGraph lanes** for Mass Traffic and sidewalks for Mass Crowd are generated from the road layout (used in Phases 19 and 20).
- Traffic signal timing data for intersections (used by traffic AI in Phase 20 and the red-light HUD).
- Exports the city road graph into the global road graph (Phase 15).

**Tests:** the generated district loads in the editor on 16 GB without running out of memory (peak RAM logged); ZoneGraph builds with no errors; navigation from the city edge to the countryside road is connected.

## Your play-test checklist
1. Approve the heightmap preview before import.
2. Fly through the city and countryside screenshots I send.
3. Drive from downtown out through the tunnel into the hills at speed, watching for streaming pop-in.

## Exit criteria
- [ ] Every branch merged; streaming test green; RAM budget documented.
