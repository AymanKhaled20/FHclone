# Driveline

Phase 4.6. Code: `Source/DriveSimPhysics/Public/Sim/Powertrain/DSDriveline.h`; the per-gear efficiency is in `DSGearbox.h`. Tests: `DriveSim.Unit.Driveline.*`, `DriveSim.Sim.Driveline`.

The chain from the crank to the road is now

```
engine inertia - clutches - gears (inertia, losses) - final drive - output shaft inertia
  - differential - half-shafts (spring and damper) - wheels - tyres
```

Three things are new: the half-shafts twist, the gearbox's turning parts have inertia, and each gear has its own efficiency. With them the car shunts after a lift or a shift and can hop its driven wheels on a launch. Nothing was added to make those happen.

## What the 911 has

Porsche publishes none of this, so every figure here is an estimate (⚠), listed in the reference sheet.

| | Value | From |
|---|---|---|
| Half-shaft stiffness, each, joints included | 8000 N·m/rad | Passenger-car half-shafts measure 5 to 10 kN·m/rad |
| Half-shaft damping, each | 30 N·m·s/rad | Tuned: 15 % of critical for a rear wheel on its shaft |
| Output inertia (crown wheel, differential, inner joints) | 0.05 kg·m² | Typical transaxle |
| Input shaft inertia, each (clutch plates, shaft, gears) | 0.008 kg·m² at the crank | Typical |
| Engine inertia (crank, flywheel, clutch drum) | 0.20 kg·m² | 4.1 |
| Efficiency, crank to wheels, best gear | 0.89 | Calibrated: 0–200 km/h in 14.11 s against the published 14.1 s |

At 30 % pedal in 1st each rear shaft carries 1228 N·m and is wound up 8.8°.

## Half-shafts

A shaft's torque comes from its wind-up θ (the differential's end ahead of the wheel) and the rate of it:

```
T = k θ + c (ω_end − ω_wheel)
```

It is solved for the speeds at the end of the substep, with θ' = θ + h (ω_end' − ω_wheel'):

```
T = k θ + (k h + c) (ω_end' − ω_wheel')      so      ω_end' = ω_wheel'(T) + (T − k θ) / (k h + c)
```

That is the wheel's own response to a torque, which the wheel integrator already gives, with the shaft's give added. The differentials (`09-differential.md`) are solved against it exactly as they were against the wheels, so every differential type works with compliant shafts and nothing in the differential code changed.

- The differential's side gears have no inertia: an open differential still puts equal torque on both shafts at every instant.
- A brake holding a wheel no longer shows as a kink in what the differential sees. The shaft winds up against it.
- With k = 0 the shafts are rigid and the solve is the 4.5 one.

## Inertia

The gearbox's output shaft (after the final drive) has a speed of its own now, and what turns with it has inertia:

```
I_out = 0.05 + 0.008 × (overall ratio)²  for each input shaft with a gear engaged
I_out (ω' − ω) / h = T_gearbox − T_differential
```

| Gear | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| Input shaft at the axle, kg·m² | 1.86 | 0.78 | 0.36 | 0.19 | 0.11 | 0.07 | 0.04 | 0.03 |
| Engine at the axle, kg·m² | 46.5 | 19.5 | 9.0 | 4.7 | 2.7 | 1.7 | 1.1 | 0.7 |

For scale, a wheel is 1.2 kg·m² and the car's mass at the rear tyres' radius is about 190 kg·m². During a shift both input shafts are engaged and both count. Outside a shift only the driving one does: the idle shaft's pre-selected gear is not modelled.

## Efficiency

One figure for the whole driveline became one per gear. The data gives the best gear's (0.89); the split is an estimate:

- A third of that gear's loss is the final drive's: a hypoid pair and the differential's bearings, 3.7 %.
- Of the gearbox's own 7.6 %, half is tooth friction, which grows with the gear pair's tooth ratio u as (1 + u)² / 4u. (A pair's tooth-friction loss goes as 1/z₁ + 1/z₂, its two tooth counts; on one centre distance their sum is fixed, which gives that.) The other half (bearings, seals, churning, the clutches' oil pump) is the same in every gear.

| Gear | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | R |
|---|---|---|---|---|---|---|---|---|---|
| Tooth friction against 6th | 1.77 | 1.37 | 1.15 | 1.05 | 1.01 | 1.00 | 1.02 | 1.06 | |
| Crank to wheels | 0.862 | 0.876 | 0.884 | 0.888 | 0.890 | 0.890 | 0.889 | 0.888 | 0.870 |

A transaxle has no direct gear, so the best one is the pair nearest 1:1. Each clutch's torque goes through its own gear's efficiency, so during a shift the two clutches lose differently. Power flowing back (engine braking) loses the same share the other way, as before.

No dyno figure for wheel against crank power is published, so the total is calibrated on acceleration. With one figure of 0.88 in every gear the car did 0–200 km/h in 14.20 s; with the per-gear losses and the gearbox's inertia added it took 14.28 s, and 0.89 in the best gear brings it to 14.11 s.

## The coupled solve

Each substep (2 kHz), from the wheels up:

1. Each driven wheel's speed after the substep as a function of its shaft torque (wheel integrator: tyre and brake).
2. The shaft's give added to it, then the axle's differential, then the centre one if both axles are driven. That gives the output shaft's speed after the substep for a torque into the differential, linearised from two trial torques.
3. The output inertia is folded into that line in closed form.
4. The clutch coupling (`08-clutch-gearbox.md`) solves the clutch torques against it, with the engine's inertia on the other side.
5. Back down: the torque past the output inertia, the differentials' split, the shafts' new wind-up, the wheels' new speeds.

Every part is solved for the speeds at the substep's end, so the whole is one backward-Euler step of the coupled system. For the 911 that is four speeds (engine, output shaft, two wheels) and two wind-ups; with four-wheel drive, six speeds.

Backward Euler cannot go unstable, and it pays for that with damping of its own: ω h / 2 of critical, which is 2 % at 13 Hz. The fitted shaft damping is 15 %, so the solver's share is small but not zero.

## What emerges

`DriveSim.Sim.Driveline`, the 911 on the test strip:

- **Shunt.** Half throttle in 2nd, then the pedal comes straight up at 69 km/h. The shaft torque goes from 2193 N·m to −852 N·m and swings 61 % of that step past it before settling, ringing at 4.5 Hz: the engine's inertia through 2nd against the car on its tyres, on the two shafts. With a tenth of the damping it swings 70 %. On rigid shafts it follows the engine with a 2 % swing.
- **Wheel hop.** Flat out from rest, the rear wheels spinning. With the shaft damping cut to 1 N·m·s/rad the wheels hop on their shafts at 13.75 Hz (√(k/I) is 13 Hz), the wind-up rate swinging ±11 rad/s. As fitted there is no hop: 0.2 rad/s at its strongest line. All three launches (fitted, reduced damping, rigid) reach 72 km/h in 3 s.
- **Lift-off tuck-in.** A steady 80 m circle at 82 km/h in 3rd (0.66 g), then the pedal comes up with the steering held. In neutral the line tightens to 75 m (6 % more curvature): the weight goes forward. In gear, with 534 N·m of engine braking on the rear shafts using up rear grip, it tightens to 65 m (22 %).
- **Shifts.** Upshifts flat out still lock in 150 to 156 ms.

## Measured

`DriveSim.Unit.Driveline.Shaft`:
- Wheels held, 1000 N·m into the differential: each shaft carries 500 N·m and winds up 0.0625 rad (T/k); the output shaft stops.
- Rigid shafts, an output inertia J and two free wheels I: the shaft accelerates at T / (J + 2I) to nine digits.
- Free vibration of the output shaft against the two wheels rings at 19.3 Hz, within 1 % of √(2k/J + k/I). With no shaft damping its energy never rises, and 10 to 25 % is left after 0.25 s: the solver's own damping.

`DriveSim.Unit.Driveline.Energy`: no losses and no tyre slip (each wheel carries half the car's mass at its radius), 400 N·m at the crank in 2nd for 3 s. The energy of everything turning plus the shafts' wind-up matches the engine's work to −0.003 % (419.6 kJ); with the fitted damping, counting its 22 J of heat, to −0.001 %. The plan's bound is 0.5 %. The shafts wind up to 15°.

`DriveSim.Unit.Driveline.Stability`: one substep is a linear map of (shaft speed, two wheel speeds, two wind-ups). Its spectral radius was computed for 432 cases: every gear and reverse, clutch locked and open, tyres from free to rigid on the road, shaft damping 0 to 300 N·m·s/rad, stiffness 8 and 80 kN·m/rad. The largest is 1.000000001: the rigid rotation of the whole driveline, which nothing damps.

`DriveSim.Unit.Driveline.Model`, the box car with all four wheels driven: settled, compliant shafts carry the torques of rigid ones within 1 % (300 N·m a wheel, wound up 2.15°), open and with the centre locked. Locked, the centre drags the smaller front wheels back (−559 N·m a wheel against 1159 N·m at the rear) and both axles turn at the output shaft's speed. Swapping to shafts 2.5 times stiffer, to rigid ones and back under load leaves the shaft torque within 2 %.

`DriveSim.Unit.Driveline.Efficiency`: the table above, and each clutch's torque reaching the axle through its own gear's figure, driving and braking.

## Trying it

`ds.driveline rigid | default | <stiffness> [damping]` swaps the half-shafts on the running car. A swap keeps the torque the shafts carry (each is wound to it at the new stiffness), so it does not kick the car. `ds.driveline 8000 1` gives the hop on a launch. The tyre panel (`ds.debug.tyres 1`) shows each rear shaft's wind-up and torque. Telemetry has `DrivelineSpeed`, the output shaft's speed; against the wheel speeds it shows the shafts winding.

## Not yet

- The engine's management does nothing against shunt. Real engines ramp the torque on a lift and on tip-in (dashpot, anti-jerk); that belongs with the driver aids in Phase 7.
- No dual-mass flywheel, engine mounts or backlash, so there is no clunk when the torque reverses.
- The losses are all proportional to torque. Drag that depends on speed alone (churning, the clutch pump) would matter for coasting and for consumption at light load.
- A PDK's idle shaft turning with its pre-selected gear, and the synchroniser work of changing it.
- The front shafts of a four-wheel-drive car use the rear ones' stiffness; the propshafts are rigid.
