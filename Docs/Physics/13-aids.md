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
