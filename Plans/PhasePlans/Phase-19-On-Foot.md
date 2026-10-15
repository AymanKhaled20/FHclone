# Phase 19: On foot (walking in the world)

**Status:** ⏳ · **Depends on:** Phases 12 (doors, locks), 15 (service locations), 14 (City Sample crowd) · **Unlocks:** Phase 20

## Goal
Get out of the car anywhere and walk:
- Realistic Motion Matching locomotion.
- Enter and exit cars through real doors.
- Interact with petrol stations, shops and the garage; push a broken-down car.
- Ragdoll when hit; City Sample crowds on the sidewalks.

## 🧑 Your steps in this phase
- Add **Game Animation Sample** (free, Epic) on Fab to your library, then **Create Project** (or Download).
- If we use a MetaHuman: create or select one in MetaHuman Creator (needs your sign-in), or we use City Sample crowd characters (no extra step).

## Branch order
| # | Branch | Summary | Size |
|---|---|---|---|
| 19.1 | `feat/onfoot-character` | Character class, mesh, possession swap | M |
| 19.2 | `feat/onfoot-locomotion` | Motion Matching locomotion set, foot IK, traversal | L |
| 19.3 | `feat/onfoot-camera-input` | Third- and first-person cameras, on-foot input context | M |
| 19.4 | `feat/onfoot-enter-exit-vehicle` | Door-based enter and exit with animations | L |
| 19.5 | `feat/onfoot-interaction` | Interaction system and service interactions, pushing cars | M |
| 19.6 | `feat/onfoot-physics-ragdoll` | Physical animation, ragdoll, health, respawn | M |
| 19.7 | `feat/onfoot-swimming` | Water entry and swimming | M |
| 19.8 | `feat/onfoot-pedestrians` | Mass Crowd, reactions, promotion to full characters | L |

> Swimming (19.7) is its own branch for the one-feature rule.

---

## 19.1 `feat/onfoot-character`
- `ADSCharacter : ACharacter`. The mesh is a **City Sample crowd character** by default (optimised, fits the 6 GB GPU), with a **MetaHuman** option on High and above (LODs tuned). Clothing presets.
- The same character is the **driver inside the car** (Phase 11.5 hands IK), so getting out is seamless.
- `ADSPlayerController` owns the **vehicle pawn and the character** and swaps possession; camera, input context (Phase 9) and HUD mode switch with the possession. The vehicle keeps simulating when unoccupied (engine running, handbrake state respected, doors open).

## 19.2 `feat/onfoot-locomotion`
- **Migrate** the Game Animation Sample (GASP) Motion Matching setup: Pose Search databases, chooser tables, the animation blueprint and the traversal system.
- Retarget to our character skeleton (IK Retargeter) if different.
- Locomotion: walk, jog, sprint; starts, stops and pivots; strafing; slopes and **stairs**; crouch; jump; **vault and mantle** (traversal over low walls and onto ledges).
- **Foot IK and pelvis adjustment** on uneven ground; turn-in-place.
- Movement speeds tuned to reality (walk ~1.4 m/s, jog ~3 m/s, sprint ~6 m/s) with stamina for sprint (light).

**Tests:** traversal works on a test course (stairs, slopes up to 35°, 1 m vault, 1.8 m mantle); feet don't penetrate the ground on slopes (IK trace check).

## 19.3 `feat/onfoot-camera-input`
- Third-person orbit camera with shoulder swap, collision and sprint FOV; **first-person** option (body visible, head bob reduced).
- `IMC_OnFoot` context (Phase 9.1). Mouse and keyboard plus gamepad. Aim and look sensitivity settings.
- Camera transition car ↔ foot: a blended cut that follows the exit animation.

## 19.4 `feat/onfoot-enter-exit-vehicle`
- **Entering:** near a car, the **nearest door** is chosen. If locked and the car is yours, unlock automatically (key in your pocket: chirp and flash, Phase 12.8); otherwise "Locked".
  - Sequence: walk to the door's entry point via **Motion Warping**, open the door (Phase 12.8 door animation synced to the hand), sit-in animation, close the door, seatbelt (12.8), then the camera blends to the previous driving camera.
- **Exiting:** only below ~5 km/h (otherwise ask: "Bail out?" at higher speed is a no for realism; a setting). Open door, step out, close door (or leave it open if you hold the button). The engine keeps running unless you switch it off first; the **EPB auto-applies** when the driver door opens with the car in P (real 992 behaviour).
- **Edge cases:** a door blocked by a wall uses the other door or climbs over (passenger door entry with a slide-over animation); a car on its roof means crawl out; a door detached in a crash means no door animation; a jammed door from a crash forces exit via the other door.

**Tests:** enter and exit from both sides on flat ground, a 15° slope and next to a wall, with no clipping (bounding check) and correct possession; the car state (engine, lights, fuel, damage) persists across the swap.

## 19.5 `feat/onfoot-interaction`
- `UDSInteractableComponent`, with prompts (Common UI, Phase 18), hold-to-interact and context actions.
- **Interactions:**
  - **Fuel pump** (Phase 15.6): pick up the nozzle (animation), refuel at a realistic flow (~40 l/min; time skippable), pay at the pump or shop (Phase 20 economy).
  - **Repair-shop counter:** repair quote UI (Phase 20). **Tow truck call** from the phone.
  - **Dealership** (Phase 21), **home garage** (car select, paint, tuning: Phase 18 UIs).
  - Car wash, tyre air (set pressures, Phase 3), photo spots and collectibles.
- **Pushing a car:** stand behind or beside the car and hold to push. It applies a realistic push force (~300–500 N per person) through the Phase 2 force accumulator. It's only possible in neutral or with a dead engine and no parking brake; works on flat ground or downhill (a 911 is about 1,500 kg, so a 2 % uphill is already too hard; physics decides).
- **Car remote:** lock, unlock, panic alarm and the lights flash from up to ~30 m.

## 19.6 `feat/onfoot-physics-ragdoll`
- **Physical Animation** blending: hit reactions on small impacts, full **ragdoll** above a threshold (car impact ≥ ~15 km/h relative, or falls), then a get-up animation (face up or down).
- Health with damage from impact energy and falls (height-based); death means respawn at the nearest safe point or the home garage (a setting); the car remains where it was.
- Car-to-pedestrian collision also applies a reaction force to the car (a pedestrian is ~75 kg, so momentum is conserved) and a small Phase 8 damage event (windscreen crack possible). This applies to NPCs too (19.8).

## 19.7 `feat/onfoot-swimming`
- Water volumes (Phase 14 sea and rivers): wade, then swim (surface swim and sprint-swim), with exiting onto shores and ladders.
- **Cars in water:** buoyancy and slow sinking; the engine stalls when the intake is submerged (hydrolock as Phase 8.5 damage, needs repair); you can exit and swim out.

## 19.8 `feat/onfoot-pedestrians`
- **City Sample Mass Crowd** on generated sidewalk ZoneGraph lanes (Phase 14.5): density by area and time of day (Phase 16) and weather (fewer in the rain, umbrellas if the assets exist).
- **Reactions:** cross at crosswalks on signals (traffic lights from 14.5); avoid cars; **dodge** when a car approaches fast (a near-miss reaction); react to the horn; flee from crashes.
- **Promotion:** Mass agents within ~30 m become full skeletal characters (LOD), and can be **hit and ragdoll** (setting: pedestrians on/off and hit reactions on/off).
- Performance: the 200-agent budget is ≤ 2 ms total (Mass); full characters are capped at ~20.

**Tests:** 200 agents run within budget; pedestrians stop at red lights at the test intersection; dodge triggers within the configured time-to-collision.

## Your play-test checklist
1. Park, get out, walk around the car, then get back in from the passenger side next to a wall.
2. Run out of fuel on purpose, push the car to the petrol station, then refuel at the pump.
3. Walk downtown with crowds, and cross at a crossing.
4. Swim at the coast.

## Exit criteria
- [ ] Every branch merged; enter/exit test suite green; crowd budget met; Phase 17 benchmark re-run (crowds included).
