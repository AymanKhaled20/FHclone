# 14 — Aerodynamics

Phase 6. (The plan names this file `06-aero.md`; 06 is fuel.) Code: `Source/DriveSimPhysics/Public/Sim/Chassis/DSAero.h`, called in step 5 of `FDSVehicleModel::Step`. Tests: `DriveSim.Unit.Aero.*`, `DriveSim.Sim.Aero`. Telemetry: `AeroDrag`, `AeroLiftFront`, `AeroLiftRear`, `SpoilerStage`.

## 6.1 Drag, lift and the active spoiler

Still air for now: wind and air density from altitude and temperature are 6.2. With `q = ½ ρ v²`:

```
drag      = q(|V|)  · (Cd·A + ΔCd·A[stage])        against the velocity, at the CoG + 0.10 m up
lift_f    = q(V_x)  · Cl·A_f                        up, at the front axle
lift_r    = q(V_x)  · (Cl·A_r + ΔCl·A_r[stage])     up, at the rear axle
```

Lift reads only the flow along the car. Drag acting above the CoG adds a nose-up pitch moment.

| | Value | From |
|---|---|---|
| Cd·A | 0.670 m² | EPA coastdown C term, at the EPA's air density (as before 6.1) |
| Cl·A front / rear, spoiler retracted | 0.06 / 0.09 m² | ⚠ estimate: near-neutral with slight lift, the rear more (a fastback) |
| Drag's height above the CoG | 0.10 m | ⚠ estimate |
| Spoiler eco, from 90 km/h | rear Cl·A −0.05 m², no drag change | speeds [MA-2019, 992.1 EU logic]; areas ⚠ estimates. The EPA coastdown runs with the spoiler in eco above 90 km/h, so eco's drag is already in Cd·A |
| Spoiler performance, from 170 km/h | rear Cl·A −0.12 m², Cd·A +0.02 m² | ⚠ estimates: the rear's lift turned into slight downforce, for about 3 % more drag |

**The spoiler** steps up at each deploy speed and back down only 20 km/h below it: retracting at 70 km/h, and dropping from performance to eco at 150 km/h. It does not flicker when the car is held near a deploy speed.

**Results**

| Check | Result |
|---|---|
| Drag and lift at 100 km/h | exact against ½ρCdAv² by hand |
| Spoiler deploys, flat out from rest | eco at 90 km/h, performance at 170 km/h; retracts at 70 km/h on the way down |
| Steady 230 km/h | front lift 150 N, rear −75 N (downforce). The front axle carries 5.2 kN against 6.2 kN at rest: lift plus the pitch of thrust and drag |
| Standing starts | 0–200 km/h 13.67 s (13.64 s before; the performance stage's drag). 0–160 km/h unchanged at 8.67 s: below 170 km/h the drag is the EPA's, so the open 0–160 row is the powertrain's ([13-aids.md](13-aids.md)) |

**Not built yet:** crosswind side force and yaw moment, ride-height sensitivity, the spoiler as an airbrake, damage's ΔCd (Phase 8), and the spoiler's mesh animation (Phase 11; `SpoilerStage` is exported). Also 6.2 (air density from altitude and temperature, wind), 6.3 (slipstream) and 6.4 (coastdown fit against the EPA curve).
