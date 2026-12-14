# Clutch and gearbox

Phase 4.4. Code: `Source/DriveSimPhysics/Public/Sim/Powertrain/DSClutch.h`, `DSGearbox.h` and `DSPowertrain.h`; the coupling runs in the wheel substeps of `DSVehicleModel.cpp`. Tests: `DriveSim.Unit.Gearbox.*`, `DriveSim.Sim.Gearbox`.

The engine now drives the car. The placeholder drive and the engine bridge are gone: the engine's torque reaches the rear wheels through a clutch and the 8-speed PDK. Each step:

1. The gearbox decides the gear and how much torque each clutch may carry, plus any ignition cut or throttle blip a shift needs.
2. The engine is evaluated once at its current speed (`05-engine.md`), and the turbo steps (`07-turbo.md`).
3. In each of the four 2 kHz wheel substeps, the coupling solve finds the clutch torques against the driven wheels and integrates the engine's speed with them.

The axle torque reaches the rear wheels through the output shaft's inertia, the differential (`09-differential.md`) and the half-shafts, which twist (`10-driveline.md`). Each gear has its own efficiency (`10-driveline.md`), carried by its clutch's link.

## Clutch

Torque capacity:

```
T_cap = Capacity · engagement · fade(T_clutch)
```

- **Capacity** ⚠ 1.6 × the engine's 450 Nm peak = 720 Nm per clutch. Porsche publishes the clutch diameters (220 and 168 mm) but not the plate count or clamp force. The estimate is chosen so a locked clutch never slips under the engine's torque; the shift control, not the clutch's limit, sets how a shift feels.
- **Engagement** comes from the actuator (PDK) or the clutch pedal (H-pattern).
- **Heat:** slip power warms the clutch: C dT/dt = P_slip − h (T − T_oil), with C ⚠ 3 kJ/K, h ⚠ 40 W/K and the oil at 80 °C, stepped exactly. 100 kW of slip for 2 s warms it to 146 °C.
- **Fade:** above 250 °C the friction falls linearly to 70 % at 400 °C. Phase 8 uses the temperature for transmission damage.

### Locked or slipping, solved implicitly

Each substep of length h, the engine (inertia I_e, net torque T_e, speed ω_e) meets the axle (speed ω_a) through clutch k with overall ratio R_k. The axle's response to an axle torque T_a is linearised from two trial torques through the wheel integrator, tyres included:

```
ω_a' ≈ ω_a0 + G · T_a
```

**Locked clutch:** the torque that keeps both sides together after the substep, ω_e' = R_k ω_a', is

```
T_k = [ω_e + h (T_e − T_other)/I_e − R_k (ω_a0 + G · R_other T_other η)] / (h/I_e + R_k² G η)
```

- If |T_k| ≤ T_cap the clutch stays locked: a rigid coupling, and the engine's speed is set to R_k ω_a'.
- Otherwise it slips, carrying T_cap in the direction T_k asked for.

**Slipping clutch:** it carries T_cap in the direction of its slip. When the slip changes sign within a substep the clutch locks. This is what keeps it from chattering at 2 kHz: a clutch whose slip crosses zero doesn't bounce between ±T_cap; it locks and stays locked until the torque it must carry exceeds its capacity.

The gearbox's losses: power flowing to the wheels loses (1 − η), with η the gear's efficiency crank to wheels: 0.862 in 1st to 0.890 in 6th (`10-driveline.md`). Power flowing back (engine braking) loses the same share the other way.

**Measured:**
- `DriveSim.Unit.Gearbox.Clutch`: 5 rad/s of slip locks in 8 substeps with one change of state in 2 s.
- `DriveSim.Sim.Gearbox`: 60 s idling in D on the brake shows no lock changes, the clutch carrying 0 Nm, a steady 800 rpm and the car still.

## PDK

**Ratios** from the reference sheet:
- Gears: 4.89, 3.17, 2.15, 1.56, 1.18, 0.94, 0.76, 0.61.
- Reverse: 3.99.
- Final drive: 3.39 × 0.92.

Odd gears are on clutch 0. Even gears and reverse are on clutch 1. The next gear is always pre-selected on the idle shaft.

Each gear's speed at the 7500 rpm redline is rpm·2π·R_e / (60 · ratio · final drive): 66, 102, 151, 207, 274, 344, 426 and 531 km/h. Top speed is drag-limited, in 6th or 7th. Porsche publishes no per-gear speeds. **Measured** at the limiter on the paddles: 64.4, 99.5 and 146.7 km/h in 1st to 3rd, within 2 % of the formula (the tyres' rolling radius under load).

### Upshift: torque phase, then inertia phase

| Phase | Share | What happens |
|---|---|---|
| Torque | ⚠ 40 % | The on-coming clutch's capacity ramps from 0 to the engine's torque while the off-going clutch's ramps from full to 0. The drive is handed from one ratio to the other without a gap. |
| Inertia | ⚠ 60 % | The off-going clutch is open. The on-coming clutch pulls the engine down to the new gear's speed, timed to arrive as the shift time runs out: T = T_e − I_e (R ω̇_a − slip / t_remaining). An ⚠ 40 % ignition cut softens the kick. The clutch locks at sync. |

- **Shift time** ⚠ 150 ms, from request to lock (Normal mode; the drive modes in Phase 12 change it). **Measured** flat out: 150–152 ms for every upshift (`DriveSim.Sim.Gearbox`, ±10 ms).

### Downshift: blip, then lock

1. The off-going clutch lets go over the first ⚠ 30 % of the shift.
2. A throttle blip lifts the engine to the new gear's speed. The blip is the pedal that makes I_e × the acceleration needed, with the target no closer than ⚠ 50 ms ahead, so it eases off near sync.
3. The on-coming clutch drags the engine up by at most ⚠ 60 Nm, plus whatever engine braking it has to overcome. A bigger drag would brake the car through the shift.
4. At sync the clutch clamps and locks.

The engine's own pull sets how long it takes. A kick-down from 77 km/h in 5th to 4th takes 0.12 s.

### Shift map (automatic)

- **Upshift** at an engine speed rising with the pedal: ⚠ 2000 rpm light to 7200 rpm flat out, short of the limiter, since engine speed keeps rising through the torque phase.
- **Downshift** below ⚠ 1100–3600 rpm.
- **Downshift target:** the lowest gear that stays under ⚠ 75 % of the upshift speed, which gives kick-down. A gear on the same shaft isn't pre-selected, so the PDK stops one above it and takes the next step after the shift. Flat out at 80 km/h in 6th it drops to 3rd at 3990 rpm.
- **Corner hold:** above 0.4 g lateral, no automatic upshift, except within 300 rpm of the redline.
- **Hunting:** at least ⚠ 0.4 s between automatic shifts, and an upshift must land above the downshift speed.

### Paddles

- A paddle in D takes manual control for ⚠ 5 s, then the map takes over again. Paddle mode (`ds.gearbox 1`, or M) holds the gear: no upshift at the limiter, only a downshift near idle to avoid lugging.
- **Presses queue:** a press during a shift waits for it to finish, so a double tap takes two gears. Presses in neutral, reverse or park are dropped.
- **Protection** in both modes: a downshift that would put the engine above the redline + 200 rpm is refused, and so is an upshift that would land below the 1100 rpm anti-lug speed (it would only shift straight back). At 120 km/h, 2nd would be 8815 rpm. **Measured:** four pulls from 7th at 125 km/h stop at 3rd, with no over-rev.

### Pulling away, creep and park

To move the car off, the clutch slips under control. That starts when the gear is too slow to carry the engine: below idle off the throttle, below ⚠ 950 rpm on it. It ends when the clutch locks, or when the gear reaches the pull-away speed.

A locked clutch then stays locked, however low the engine pulls from. **Measured:** floored at 1495 rpm in 3rd on the paddles, the engine and the gear stay 0.0 rpm apart and the car pulls to 5590 rpm in 5.4 s. The 950 rpm sits under the 1100 rpm anti-lug speed, so a higher gear shifts down before its clutch would slip.

| While pulling away | Clutch |
|---|---|
| On the throttle | Capacity = T_e + ⚠ 3 Nm per rad/s of engine speed above a pull-away speed. The pull-away speed rises from idle with the pedal to ⚠ 2500 rpm flat out. The clutch holds the engine there until the car catches up, then locks. A higher pull-away speed only spins the tyres: 0–100 km/h took 4.38 s at 2500 rpm, 4.44 s at 3000 and 4.55 s at 4500. |
| Off the throttle | ⚠ 40 Nm of creep, fading out as the brake goes on (gone at 30 % brake). It creeps to 6.9 km/h, then locks at idle. On the brake the clutch is open, with nothing to chatter. |
| Engine below 85 % of idle, or stopped | Open, so the PDK never stalls; a shift in progress is abandoned. |

**Park:** the pawl drops in below 2 km/h and locks the driven axle (20 kN·m). The pawl is in the sim, but no key is bound to it yet; the selector comes in Phase 12.

## H-pattern manual (`ds.gearbox 2`)

For wheel users, with a clutch pedal and no protection.

- **The clutch pedal:** bites from 80 % travel and is fully home at 20 %. Capacity follows the square of the engagement.
- **Changing gear:** taking a gear out needs no clutch. Putting one in without the clutch pressed **grinds**: an event (audio, and a Phase 8 wear tick), and the gear stays out until the clutch goes down.
- **Money shift:** nothing stops a wrong downshift. **Measured:** clutch in at 120 km/h, select 2nd, dump the clutch:
  1. The rear wheels lock at once. The engine is far below 2nd's speed, and the clutch is stronger than the tyres.
  2. The tyres spin the engine back up to road speed within a second, peaking at 8092 rpm.
  3. The engine records an over-rev of 0.079 (`OverRevSeverity`, for Phase 8).
- **Stalls:** the H-pattern can stall the engine. It cranks again on its own with the clutch pressed or in neutral.

**Keys:** 1–8, 0 for neutral and R for reverse. Left Shift is the clutch pedal: it goes down quickly and comes up over 0.4 s.

## Results in the car

- **0–100 km/h:** 4.38 s, against the published 4.1 s (7 % slow). Wheelspin limits the start: there's no launch control or traction control yet (Phase 7), and the 911's differential is open (`09-differential.md`).
- **0–200 km/h:** 14.20 s, against the published 14.1 s (1 %).
- **Coasting from 120 km/h to a stop** on light brake: 8 downshifts, back in 1st at idle, and no shift ever pushes the car forward (the largest speed rise in a step was 0.7 mm/s).
- **Turbo lag:** now felt through the real drive. Flooring it from a 77 km/h cruise in 5th, held on the paddles, pulls 0.27 m/s² at once and 2.35 m/s² a second later (`07-turbo.md`).

## Controls (until Phase 9)

| Input | Keyboard | Gamepad |
|---|---|---|
| Upshift / downshift | E / Q | right / left bumper |
| Auto ↔ paddles | M | |
| H-pattern gears | 1–8, 0, R | |
| Clutch pedal | Left Shift | |

`ds.gearbox 0|1|2` picks automatic, paddles or H-pattern. The HUD shows M before the gear on the paddles, and the debug overlay shows the gear, any shift in progress, the mode, the clutch's state and temperature, and grinds.
