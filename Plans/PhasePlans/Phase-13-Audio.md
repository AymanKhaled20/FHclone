# Phase 13: Audio

**Status:** ⏳ · **Depends on:** Phases 4 (engine and turbo signals), 8 (impacts), 12 (cockpit Foley) · **Unlocks:** Phases 20, 21

## Goal
The 911 sounds like **the real 911**: licensed, car-specific recordings driven by the actual sim signals (rpm, load, boost, fuel cut, slip, impacts), mixed with interior/exterior perspective and environmental acoustics.

## 🧑 Your steps in this phase
1. Review my **audio shortlist**: libraries with car-specific recordings, prices, contents and **licence terms for private, non-commercial use**.
2. **Buy** the chosen ones, then download them (tell me the folder).

## Picked so far (2026-10-18)
- **Engine start (free, picked by you): [Porsche 911 GT3 (992) engine start, audio.com](https://audio.com/g-singh-rana/audio/sound-effect-porsche-911-gt3-992-engine-start).** 13.1 confirms its licence before use.
  - It's used as the **start-up sound** (starter, catch, flare to idle), which Phase 4.1's starter and idle drive.
  - It can't be the base for the whole rev range. One clip pitch-shifted across 800–7500 rpm sounds synthetic, because the engine's tone changes with load and speed, and a start-up has no steady-RPM section to loop. The GT3 is also the 4.0 litre non-turbo engine; ours is the 3.0 twin-turbo.
  - The rev range needs steady-RPM loops recorded on and off load, as in 13.2. Until a library is bought, 13.2 can build placeholder loops from free clips ([Pixabay Porsche 911 clips](https://pixabay.com/sound-effects/search/porsche/), the free Sonniss GDC bundles).
- **Rev-range library when we reach 13.2:** [Porsche 911 992 (2019), Krampfstadt Studio](https://sonniss.com/sound-effects/porsche-911-992-2019-sports-car/), $65, royalty-free: 165 files, engine, exhaust, idle, revs, driving, pass-bys, plus Phase 12 foley. Check its track list for steady-RPM takes. Alternatives: [Steamboat Sound 2020 992 Carrera S](https://www.asoundeffect.com/sound-library/a-modest-porsche-2020-911-992-carrera-s/), [Pole Position 997 Carrera 2](https://sonniss.com/sound-effects/porsche-997-carrera-2/) ($119).

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 13.1 | `feat/audio-sourcing-licensing` | Shortlist, licence verification, sources log | S |
| 13.2 | `feat/audio-sample-pipeline` | Python/ffmpeg: analyse, slice, loop, tag, import | L |
| 13.3 | `feat/audio-engine-metasound` | Engine granular/crossfade MetaSound, multi-perspective | L |
| 13.4 | `feat/audio-drivetrain-turbo` | Turbo, blow-off, shifts, whine, overrun crackle, limiter | M |
| 13.5 | `feat/audio-tyres-surfaces` | Tyre squeal and scrub, surfaces, suspension and kerbs, wind | M |
| 13.6 | `feat/audio-impacts-damage` | Crash library, scrapes, glass, parts, failure sounds | M |
| 13.7 | `feat/audio-cockpit-foley` | Indicator relay, wipers, doors, chimes, buttons | S |
| 13.8 | `feat/audio-mix-environment` | Interior/exterior, attenuation, Doppler, reverb, music and loudness | L |

> `feat/audio-sourcing-licensing` and `feat/audio-cockpit-foley` are added to keep features separate.

---

## 13.1 `feat/audio-sourcing-licensing`
- **Search order:**
  1. **Car-specific libraries** of the 992 Carrera (or the 3.0 twin-turbo flat-six from the 992 family). Candidates to check: specialist car-recording publishers and marketplaces (Pole Position Production, BOOM Library, A Sound Effect, Sonniss marketplace and so on).
  2. General car Foley (doors, interior, switches), tyres, impacts, city ambience, crowd.
  3. **Fallback:** Sonniss GDC free bundles and CC0 (only where 1 and 2 have nothing).
- **What we need from an engine library (scored):**
  - [ ] **Steady-state constant-rpm recordings** (dyno or held rpm) across idle to redline, on-load and off-load. These are the ideal source for a loop grid.
  - [ ] Or **slow ramps** (on and off load) that we can slice (13.2)
  - [ ] **Multiple mic perspectives**: engine bay, exhaust, intake, **interior**
  - [ ] Start-up, shut-down, idle, revs in neutral, limiter, shifts (PDK), turbo spool and blow-off, overrun pops
  - [ ] 48 kHz / 24-bit or better
  - [ ] **Licence allows private, non-commercial use** (read in full)
- **Output:** `Docs/Audio/shortlist.md` and `Docs/Audio/sources.md` (library, publisher, licence, date, purchaser = you).

## 13.2 `feat/audio-sample-pipeline`
`Tools/Audio/` (Python: numpy, scipy, librosa-free implementation, plus ffmpeg):
1. **Analyse:** estimate rpm over time from the engine firing frequency. A flat-six four-stroke fires 3 times per crank revolution, so `f_fire = rpm/60 × 3`. Use pitch tracking (autocorrelation / harmonic product spectrum) with a known-order constraint.
2. **Detect load** from metadata, file naming or spectral brightness.
3. **Slice constant-rpm segments**, or for ramps, extract short windows at target rpm points.
4. **Loop:** find zero-crossing loop points at a whole number of firing cycles to avoid clicks; crossfade-loop.
5. **Normalise** (LUFS per perspective), and tag each loop `{perspective, load, rpm}` in a JSON manifest.
6. Build the **grid**: 8–12 rpm points × {on-load, off-load} × perspectives {exhaust, intake, engine, interior}.
7. Import to UE via `import_asset` (Phase 1), creating `USoundWave`s with the manifest metadata. Everything is reproducible from raw files.

**Tests:** detected rpm on a known synthetic test signal within ±1 %; loops are click-free (discontinuity metric below threshold); the manifest validates.

## 13.3 `feat/audio-engine-metasound`
- `MS_Engine_911` (built via the **MetaSound Builder API** from the editor Python, so it's reproducible):
  - **Inputs:** `RPM`, `Load` (−1 overrun … 0 … 1 full), `Throttle`, `FuelCut`, `Boost`, `ExhaustValveOpen` (drive mode), `Perspective` (interior/exterior blend), `Damage` (misfire, exhaust hole).
  - **Crossfade grid:** for the current rpm, the two nearest rpm loops per load layer play, with **pitch-shift** to the exact rpm (ratio = rpm/rpm_sample) and **equal-power crossfade** between them; then the on-load and off-load layers crossfade by Load.
  - **Per perspective:** exhaust, intake and engine layers mixed by the camera (exterior) or replaced by the interior recording set (cockpit), blended in transitions.
  - **Load EQ:** a brighter, louder high band under load.
  - **Limiter:** `FuelCut` gates the on-load layer with a short fade (the bounce stutter emerges from the sim's real cut timing).
  - **Misfire** (Phase 8.5): random gaps; **exhaust leak**: added rasp.
  - **Start-up and shut-down** one-shots, synchronised with ignition state (Phase 12.1).
- `UDSEngineAudioComponent` (game thread) pushes sim signals at 60 Hz with smoothing that matches sample-rate expectations (no zipper noise).

**Tests:** an RPM sweep 800→7,500 under load renders to WAV; an automated **spectral continuity check** (no discontinuity spikes, no comb-filter phasing dips between crossfaded loops beyond a threshold). Human check: a blind A/B against the source recording (you).

## 13.4 `feat/audio-drivetrain-turbo`
- **Turbo spool whistle:** pitch ∝ turbo shaft speed signal (Phase 4.3), volume ∝ boost.
- **Blow-off/diverter:** on the `BlowOff(intensity)` event, a one-shot scaled by intensity.
- **PDK shift:** upshift "bark" (ignition-cut crack) and downshift blip, synced to the shift events.
- **Transmission whine:** pitch ∝ gearbox output speed × gear tooth count (⚠ estimate), louder in lower gears and on overrun.
- **Overrun pops and crackles:** random pops when Load < 0 and rpm > 3,000, with Sport-mode exhaust valve open (rate ∝ overrun intensity), plus a **backfire flame** VFX at the exhaust sockets on larger pops (Phase 11).
- **Starter motor, idle hunting, stall** one-shots.

## 13.5 `feat/audio-tyres-surfaces`
- **Squeal:** a layered tyre-squeal set; volume from **slip power** (|Fx·Vsx| + |Fy·Vsy|) above a threshold, pitch from slip velocity, per wheel, positioned at each wheel.
- **Scrub** (understeer, low-pitch), **lock-up skid**, and **wheelspin** layers.
- **Surface rolling layers** from the Phase 3 surface id: asphalt roar (∝ speed), concrete joints (periodic thumps from road data), cobblestones, gravel crunch plus stone spray, grass and dirt, wet hiss and spray, puddle splash.
- **Suspension:** bump-stop knocks, kerb rumble (from the Phase 3 contact roughness), and bottoming on the underbody.
- **Wind:** a speed-driven wind layer; louder with windows open (12.8) and in the exterior cameras.

## 13.6 `feat/audio-impacts-damage`
- **Impact library** by material (metal panel, plastic bumper, glass, tree/wood, concrete, metal pole, car-to-car), scaled by impulse into **soft / medium / hard / massive** layers with random variations.
- **Scraping:** continuous sliding contact against walls or barriers (pitch ∝ sliding speed), and sparks VFX.
- **Glass:** cracking and shattering (8.8). **Detached parts:** rattles, dragging bumpers, and debris tumbling.
- **Mechanical failure sounds:** radiator hiss and steam, knocking (detonation), **seizure** (a grinding stop), a **blown-engine** bang with metallic clatter, a flat-tyre flap, rim-on-asphalt grinding, and a damaged-diff whine.

## 13.7 `feat/audio-cockpit-foley`
Indicator relay tick (synced to 12.3), hazard tick, wiper motor and blade, washer pump, door open and close (interior and exterior variants), lock chirp, alarm, horn, seatbelt click and chime, warning chimes (each lamp class), button and stalk clicks, window motors, parking-sensor beeps, the ACC warning, and the navigation chime.

## 13.8 `feat/audio-mix-environment`
- **Submixes:** Engine, Tyres, Impacts, Foley, Ambience, Music, UI.
- **Interior vs exterior:** in the cockpit, the interior recordings plus a **cabin filter** (low-pass on outside sources, low-frequency boom resonance) and windows-open bypass; smooth blend on camera change.
- **Attenuation:** distance curves with **air absorption** (high-frequency rolloff), spatialisation (HRTF for headphones as an option), and **Doppler** for passing cars.
- **Reverb and occlusion:** convolution or algorithmic reverb volumes for **tunnels**, **underpasses**, parking garages, urban canyons (City Sample streets, early reflections) and open countryside (dry). Occlusion by buildings.
- **Ambience:** city (traffic hum, crowd from Phase 19), countryside (birds, wind), rain and thunder (Phase 16), time of day.
- **Music:** radio from 12.6, ducked under heavy engine load in Sport (setting), with menu music.
- **Loudness:** target an integrated ~−16 LUFS for the game mix, true peak ≤ −1 dBTP. A limiter on the master. A measurement tool runs on a scripted drive capture.
- **Settings:** volumes per bus, a "realistic / enhanced engine" toggle, and dynamic range (night mode).

**Tests:** automated loudness measurement of a 5-minute scripted drive within ±1 LU of the target; no voices stealing on the engine when 20 AI cars are nearby (voice-count budget); tunnel reverb activates in the tunnel test.

## Your play-test checklist
1. Do a blind A/B: source recording vs in-game rev sweep (I'll prepare it).
2. Drive through a tunnel with the windows down in Sport+. Listen for the pops, the turbo and the reverb.
3. Do a cockpit vs chase camera comparison.
4. Crash, scrape a wall, and blow the engine (Phase 8 test scene).

## Exit criteria
- [ ] Every branch merged; loudness target met; licences logged; you approve the engine sound.
