# Phase 17: Rendering & performance

**Status:** ⏳ · **Depends on:** Phase 16 (and re-run after Phases 19 and 20 add crowds and traffic) · **Unlocks:** Phase 21

## Goal
Make it look as close to photoreal as a **GTX 1660 Ti (6 GB)** allows, and hold **≥ 60 fps at 1080p on High** with no hitches over 50 ms on a scripted benchmark drive, **including the full City Sample city**. The GPU is the limit; RAM (16 GB) and the CPU are not, so the work is GPU time and VRAM.

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 17.1 | `feat/render-benchmark-tool` | Scripted benchmark route, metrics capture, report | M |
| 17.2 | `feat/render-post-grading` | Post-process and colour grade | M |
| 17.3 | `feat/render-scalability-presets` | Low, Medium, High and Cinematic presets, auto-detect | M |
| 17.4 | `feat/render-settings-menu` | Graphics settings UI hooks | S |
| 17.5 | `feat/render-perf-pass` | Profiling and optimisation to target | L |

> `feat/render-benchmark-tool` is split out because every later optimisation is measured with it.

---

## 17.1 `feat/render-benchmark-tool`
- `Tools/Bench/benchmark.ps1` launches a **cooked** build and runs a scripted 5-minute route (a robot driver using a recorded replay from Phase 10): the densest City Sample blocks at rush hour, then downtown at night in the rain → tunnel → motorway at 250 km/h → forest road → coast.
- Captures:
  - `stat unit` / `stat gpu` CSV via `-csvprofile`, frame time percentiles (avg, 1 % low, max hitch) and VRAM and RAM peaks.
  - An Unreal Insights trace (optional flag).
- Output: `Saved/Bench/<date>/report.md` plus charts, compared against the previous run (regression detection).

## 17.2 `feat/render-post-grading`
- **Lumen software** GI and reflections (high-quality reflections on the car only via a per-object setting, if available). **TSR** at a 67–77 % screen percentage on High.
- **Motion blur:** per-object; tuned so wheels and backgrounds blur at speed but the car stays crisp in the chase cam.
- Bloom, physically based lens flare (subtle), very subtle chromatic aberration, film grain off by default.
- **Colour grade:** an ACES filmic tonemapper plus a LUT made for a sunny "festival" look; a separate night LUT; and a photo-mode LUT library (Phase 10).
- Car reflection quality: a reflection capture fallback + Lumen, plus a screen-space contact-shadow tweak.

**Deliverable:** screenshot comparison set (same viewpoints, before and after), sent for your approval.

## 17.3 `feat/render-scalability-presets`
`Config/DefaultScalability.ini` plus a `UDSGraphicsSettings` layer:

| Setting | Low | Medium | High (target) | Cinematic (photo mode) |
|---|---|---|---|---|
| Resolution scale (TSR) | 50 % | 60 % | 67–77 % | 100 % |
| Lumen GI | off → SSGI | low | medium | high |
| Lumen reflections | SSR | low | medium | high |
| Shadows (VSM) | low res, short distance | medium | high, budgeted | max |
| Foliage density | 40 % | 60 % | 80 % | 100 % |
| View distance | 1 km | 1.5 km | 2 km | max |
| Volumetric fog/clouds | off / low | low | medium | high |
| Mirrors (12.2) | off | low | high | high |
| Crowd/traffic density | 30 % | 60 % | 100 % | 100 % |
| Post (motion blur, DoF) | low | medium | high | max |

- **Auto-detect:** a short GPU and CPU benchmark on first run picks the preset, saved per machine.

## 17.4 `feat/render-settings-menu`
Graphics settings (exposed to Phase 18 UI): preset, every individual row above, display mode, resolution, VSync, frame cap, FOV, HDR (if the display supports it), brightness calibration screen, and a VRAM usage meter with warnings.

## 17.5 `feat/render-perf-pass`
**Budgets (High, 1080p, 16.6 ms frame):**

| Area | Budget |
|---|---|
| GPU total | ≤ 15.5 ms |
| Base pass and Nanite | ≤ 4 ms |
| Lumen | ≤ 4 ms |
| Shadows | ≤ 2.5 ms |
| Translucency, VFX, rain | ≤ 1.5 ms |
| Mirrors (12.2) | ≤ 1.5 ms |
| Post and TSR | ≤ 2 ms |
| Game thread | ≤ 10 ms |
| Physics thread: player car | ≤ 1 ms per frame (2 kHz substeps) |
| Physics thread: AI and traffic cars (simplified LOD, Phase 20) | ≤ 2 ms total |
| VRAM | ≤ 5.2 GB (leave headroom) |
| RAM (game, cooked) | ≤ 12 GB (16 GB machine with Windows and a browser open) |

**Work items:**
1. Profile the benchmark (Insights plus GPU visualiser `ProfileGPU`).
2. Nanite for all static opaque meshes; check foliage Nanite cost on the 1660 Ti and compare with HISM LODs.
3. Shadow tuning: VSM page budget, distance culling of small shadow casters, and contact shadows.
4. Texture streaming pool sized for 6 GB; mip bias on far assets; virtual texture budget.
4a. **City pass:** profile the densest City Sample blocks on their own (draw calls, Nanite overdraw, Lumen in narrow streets, emissive windows, Mass crowd and traffic cost) and tune them until the city section of the benchmark meets the budgets above.
5. Foliage culling distances and density scaling; impostors for distant trees.
6. Lights: max shadowed lights; city lights use IES without shadows beyond 30 m.
7. Physics: AI car physics LOD (fewer substeps and contact rays when far; Phase 20 uses this), and async raycast batching.
8. World Partition streaming tuned for speed (loading ahead).
9. **PSO precaching and shader warm-up** to remove first-time hitches (bundled PSO cache in the packaged build).
10. Garbage collection tuning (incremental GC, clustering) to avoid hitches.

**Done when:** the benchmark report shows **avg ≥ 60 fps, 1 % low ≥ 50 fps, no hitch > 50 ms** at High on this machine, **in the city section as well as overall**, with VRAM and RAM within budget.

## Your play-test checklist
1. Approve the before/after look comparison.
2. Run the benchmark yourself, then drive freely for 15 minutes in the city at night in the rain. Does it feel smooth?
3. Try each preset.

## Exit criteria
- [ ] Every branch merged; benchmark target met (and re-checked after Phases 19 and 20).
