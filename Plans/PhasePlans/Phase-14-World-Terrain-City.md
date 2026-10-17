# Phase 14: World terrain & City Sample city

**Status:** ⏳ · **Depends on:** Phase 1 (runs in parallel with physics) · **Unlocks:** Phases 15–17, 19

## Goal
A streamed **World Partition** open world:
- The **full City Sample Big City** (from your Fab library), migrated into DriveSim and optimised to run cleanly on this PC.
- A **procedural countryside** around it with an eroded heightmap and an auto-landscape material, sized so the city sits inside it with room for mountain and coast roads.

## 🧑 Your steps in this phase
1. In the Epic launcher: **Fab Library → City Sample → Create Project** to a separate folder, e.g. `C:\UE\CitySample` (~100 GB). Tell me the path.

## Hardware: what limits what
- **Playing:** a cooked build streams the city in cells and keeps compressed textures and meshes, so 16 GB RAM and this CPU are enough. The **GPU** (GTX 1660 Ti, 6 GB, no hardware ray tracing) is the real limit, and Phase 17 tunes the city for it.
- **Editing:** Epic's 64 GB recommendation is for opening the whole uncooked Big City in the editor. We never need to:
  - Editor scripts run headless (`-NullRHI`) and load **World Partition regions** one at a time (load, process, save, unload).
  - HLODs, navigation and the cook run through **commandlets** (`WorldPartitionBuilderCommandlet`, cook), which process cell by cell.
  - 14.1 starts with a **memory spike**: open `Big_City_LVL` headless with nothing loaded, then load one region, logging peak RAM. That sets the region size the scripts use.
  - If a step still does not fit, the fallback is a larger page file (a system setting, so 🧑 yours) or more RAM. Not expected to be needed.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 14.1 | `feat/world-citysample-import` | Memory spike, inventory, migrate the full Big City into DriveSim | L |
| 14.2 | `feat/world-heightmap-gen` | Python heightmap generator with erosion | M |
| 14.3 | `feat/world-landscape-partition` | World Partition landscape, streaming, HLOD, data layers | M |
| 14.4 | `feat/world-landscape-material` | Auto-material, RVT, textures | M |
| 14.5 | `feat/world-city-integration` | Place the Big City in the open world, connect it to the countryside, optimise it for this PC | L |

---

## 14.1 `feat/world-citysample-import`
1. **Memory spike** (`Tools/Editor/scripts/citysample_probe.py`, headless in the City Sample project): open `Big_City_LVL` with no regions loaded, then load one region at a time, logging peak RAM per step. Output: `Docs/World/citysample_memory.md` and the region size every later script uses.
2. **Inventory script** (`Tools/Editor/scripts/citysample_inventory.py`): lists the Big City map and its World Partition cells and data layers, the building kit, road pieces, street props, materials, Mass Traffic and Mass Crowd plugins and assets, crowd characters, the vehicle set, and HDRIs. Output: `Docs/World/citysample_inventory.md` with sizes.
3. **Strip the demo:** the Matrix-demo cinematics, the drone and demo-only gameplay, and the hardware-ray-tracing-only content are left out (listed in `Data/World/citysample_migrate.json`). Everything that makes the city (buildings, roads, props, traffic, crowds, lights) comes across.
4. **Migrate:** the Big City map and its dependencies through the UE asset migration (`AssetTools.migrate_packages`) to `Content/CitySample/` in DriveSim, keeping folder structure so references stay intact, in region-sized batches. City Sample **plugins** (MassTraffic, MassCrowd, ZoneGraph, CitySampleSensorGrid and so on) are copied into `Plugins/` and enabled.
4. **Licence:** City Sample is under the Epic content licence (UE-only use). Logged in `Docs/Assets/sources.md`.
5. **Surfaces:** assign `UDSPhysicalMaterial` surface ids (Phase 3.5) to City Sample materials (asphalt, concrete, cobble, painted lines, metal grates, grass) via `assign_surfaces.py`.
6. **Proving ground swap:** the Phase 2.4 script swaps placeholder materials and props for City Sample ones.

**Tests:** DriveSim opens with no missing references (a reference-check commandlet); every migration batch stays under the peak RAM the spike measured; git LFS size is reported (expected in the tens of GB); the proving ground uses the City Sample materials.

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

## 14.5 `feat/world-city-integration`
- **Placement:** the Big City goes into `Maps/OpenWorld` on the flat zone 14.2 leaves for it (the heightmap is sized around the city's real footprint, read from the inventory). Its freeways leave the city through tunnel and bridge connections to the countryside roads (Phase 15).
- **Keep what the city already has:** its **ZoneGraph lanes** for Mass Traffic and sidewalks for Mass Crowd (used in Phases 19 and 20), its traffic lights, and its street furniture (breakables come in Phase 8.7). Signal timing is read into data for traffic AI (Phase 20) and the red-light HUD.
- **Surfaces:** every road, sidewalk, line and kerb material gets its surface id (Phase 3.5) through `assign_surfaces.py`.
- **Optimise for this PC** (the "compressed" city):
  - Texture budgets: max texture size and LOD bias per texture group for far buildings and props, so the city's streaming pool fits 6 GB VRAM with the car and the countryside.
  - Nanite on for every static city mesh, with fallback meshes checked; HLODs rebuilt for our streaming ranges.
  - Software Lumen settings for the city (the PS5 demo relied on hardware ray tracing); emissive windows and street lights within a light budget.
  - Crowd and traffic density and parked-car counts tied to the scalability presets (Phase 17).
  - Hand-off to Phase 17's benchmark, which measures it.
- Exports the city road graph into the global road graph (Phase 15).

**Tests:** a cooked build loads the whole open world and drives a lap of the city with RAM and VRAM within the Phase 17 budgets (logged); every editor step stayed within the measured memory; ZoneGraph builds with no errors; navigation from downtown to the countryside road is connected.

## Your play-test checklist
1. Approve the heightmap preview before import.
2. Fly through the city and countryside screenshots I send.
3. Drive from downtown out through the tunnel into the hills at speed, watching for streaming pop-in.
4. Drive the city in a cooked build and tell me how it runs (Phase 17 makes the numbers official).

## Exit criteria
- [ ] Every branch merged; streaming test green; editor memory (spike) and game memory (cooked) documented.
