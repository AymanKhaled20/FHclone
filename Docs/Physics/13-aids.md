# 13 — Driver aids

Phase 7: the electronic chassis systems. (The plan names this file `07-aids.md`; 07 is the turbo.) The aids read only what a real car's sensors give, through the estimator (7.1), and act only through the brake modulator (5.5, [12-chassis.md](12-chassis.md)) and the engine.

## 7.1 Sensors and estimator

Code: `Source/DriveSimPhysics/Public/Sim/Aids/DSEstimator.h`, sampled at the top of every `FDSVehicleModel::Step`. Tests: `DriveSim.Sim.Estimator`. Telemetry: `RefSpeed`, `MuEstimate`, `SlipEstimate_*`.

**Sensors**, sampled by a 250 Hz ECU loop:
- Wheel speeds: each wheel's spin times its calibrated rolling radius. The calibration is the tyre's effective rolling radius under the car's static axle load, as a factory or a learning ECU would have it.
- Accelerometers: the body's specific force, `a − g`, along its forward and right axes. Like a real one it reads gravity whenever the body pitches or rolls.
- Yaw rate, steering, pedals.

No noise or tone-ring quantisation yet: the runs stay deterministic.

**Reference speed**, what the ECU believes the car's speed over the ground is:

```
v_pred = v_ref + a_x · T
wheel  = fastest wheel (braking or coasting), mean of the undriven wheels (under power)
v_ref  = v_pred + (1 − e^(−T/τ)) · (wheel − v_pred),   τ = 0.02 s up, 0.5 s down braking, 0.05 s down otherwise
v_ref ≥ v_pred − 0.15 g · T
```

Under braking every wheel slips below the car's speed, so the reference trusts the accelerometer and is slow to follow the wheels down. **Slip** per wheel is `(v_wheel − v_ref) / max(v_ref, 1 m/s)`; wheel accelerations are filtered over 8 ms.

**Surface friction.** When any wheel slips more than 6 % the tyres are at their peak, so the car's horizontal acceleration is what the surface gives: `μ_est` follows `|a|/g` with a 0.15 s lag. Without a slip event it eases back towards 1.0 over 4 s, so a patch of ice is not remembered for ever.

**Results**

| Check | Result |
|---|---|
| Reference speed through a firm stop (0.3 pedal, 100 km/h, dry) | worst 2.3 % (target < 3 %) |
| Friction 1 s into a locked stop | asphalt 0.92, ice 0.09 (target: converged within 1 s) |
| Every wheel locked (record only) | the reference drifts low: the nose-dive tips the accelerometer into reading ~0.5 m/s² of gravity. A real ECU shares this; ABS never lets all four wheels stay locked |

**The aids' switches** travel with the driver's inputs (`FDSVehicleInputs::bABS`, `TCSMode`), so a recorded run replays with the aids as they were.

## 7.2 ABS

Code: `Source/DriveSimPhysics/Public/Sim/Aids/DSABS.h` (settings in `DSABSParams.h`). It decides on each ECU sample and re-requests its channels from the modulator every physics step. Tests: `DriveSim.Sim.Brakes`. Telemetry: `AbsActive`.

A per-wheel cycle of the classic kind, switched on the estimator's slip `s` (positive while braking) and wheel deceleration `d`:

| Phase | Valves | Leaves when |
|---|---|---|
| Off | the driver's | `s > 0.15`, or `d > 14 m/s²` with `s > 0.05` → Dump (remembers the pressure the wheel locked at) |
| Dump | outlet open | the wheel stops slowing (`d < 0`) or `s < 0.10` → Hold |
| Hold | both shut | `s < 0.06` → Reapply; still locking → Dump |
| Reapply | inlet, to a target | at once to 0.8 of the lock pressure, then +250 bar/s × `μ_est` (at least 60 bar/s on ice); locking → Dump; back at the driver's pressure → Off |

**Select-low at the rear:** both rear channels follow the wheel nearer locking, for stability. The fronts are controlled one by one. ABS is armed above 2 m/s with the pedal down; below that the wheels may lock as the car stops. The 0.10 target sits just past the tyre's braking peak (κ ≈ 0.09, [04-tyres.md](04-tyres.md)). The ABS reads each caliper's pressure as the modulator's own pressure model would.

**Results**

| Check | Result |
|---|---|
| 60–0 mph at full pedal | **39.3 m, 0.93 g mean**, against 47.0 m threshold braking without ABS; no wheel locked over 0.1 s |
| Full pedal with a quarter of the wheel from 100 km/h | the car turns 43.8° in 1.5 s with ABS, 0.7° with the fronts locked |
| Every other test, with ABS on by default | unchanged |

**The tested 98 ft is not reached.** 98 ft means 1.23 g on average. The sim's tyres peak near 1.0 in braking, and ABS gets 93 % of that. Scaling the tyres' longitudinal grip (LMUX) to about 1.3 would fit the stop, but the launch then runs 0–100 km/h in 3.83 s against Porsche's 4.1 s, which LMUX 1.0 meets. The stop is a magazine test of a Carrera T on its own tyres; the launch is Porsche's figure for this car. The tyre data has no single value that meets both. LMUX stays at the `.tir`'s 1.0 and the row stays open on the card (TCS, 7.4, is checked against the launch).

**Not built yet:** surface adaptation of the target slip (gravel, ice), the split-μ yaw-moment build-up delay, the ABS pedal pulse and lamp (Phases 9, 12) and damage faults (Phase 8). The cycle rate seen at 60 Hz is ~3.4 Hz on the front left; the plan's 6–15 Hz is unchecked.
