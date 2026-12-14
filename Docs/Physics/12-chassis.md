# Chassis: suspension, geometry, steering and brakes

Phase 5. This page grows a section per branch.

## 5.1 Suspension

Code: `Source/DriveSimPhysics/Public/Sim/Chassis/DSSuspension.h`, called per corner from `DSVehicleModel.cpp`. Tests: `DriveSim.Unit.Suspension.*`, `DriveSim.Sim.Suspension`.

Each axle has its own suspension (`FDSVehicleParams::Suspension[2]`, front then rear). Every rate is **at the wheel**: a spring's own rate times its motion ratio squared. Porsche publishes none of it, so the 911's values are estimates (⚠, in the reference sheet's estimates table with their methods).

| | Front | Rear | From |
|---|---|---|---|
| Wheel rate | 29 000 N/m | 77 000 N/m | Ride frequency 1.64 / 1.83 Hz with the sim's 280 kN/m tyre in series |
| Unsprung mass, per corner | 42 kg | 48 kg | Wheel, tyre, brake, hub and half the links |
| Bump damping below / above the knee | 1600 / 960 N·s/m | 3550 / 2130 N·s/m | 30 % of critical, digressive (×0.6 above 0.1 m/s) |
| Rebound damping below / above the knee | 2700 / 1620 N·s/m | 5950 / 3570 N·s/m | 50 % of critical |
| Bump-stop gap from full extension | 0.150 m | 0.125 m | Static sag plus 6.6 cm |
| Bump stop | 50 kN/m, rate doubling 16 mm in | same | Polyurethane jounce bumper |
| Anti-roll bar, at each wheel | 26 000 N/m | 13 500 N/m | ~1.8 °/g roll with the springs; 45 % of the roll stiffness at the front |

The box car keeps its single linear spring and damper, no bars and massless wheels; a car whose data has no suspension gets that.

### The corner

The wheel is a mass m between the suspension and the tyre, moving along the suspension axis. With c the compression (0 at full extension), u the wheel's speed along the axis and d = R − N_z·c the tyre's deflection (R the deflection the tyre would have at full extension):

```
m du/dt = N_z F_t(d, d')  −  F_s(c, c')  −  m g_axis
u       = v_mount + c'
F_s     = K_w c  +  F_stop(c − gap)  +  F_damper(c')  +  K_arb (c − c_other)
F_stop  = k x + k/x_p² · x³          (x > 0)
F_damper: slow rate below the knee, fast rate on the speed past it; bump and rebound apart
```

One implicit Euler step solves it for the new c, with the spring, bump stop, damper and tyre linear about the region they are in. The anti-roll bar's pull from the other wheel uses that wheel's last compression, and its own half is implicit, which keeps the coupling stable (both wheels of an axle see the same step). With m = 0 the step is exactly the massless corner of Phases 2–4 (`Unit.Suspension.Massless` checks this to 1e-12 m).

**Sub-steps.** The wheel's own mode, wheel hop at √((K_w + K_t)/m) ≈ 14 Hz, needs the 2 kHz rate: implicit Euler damps a mode by about ω·Δt/2 of critical, 9 % at 500 Hz and 2 % at 2 kHz. Each physics step therefore runs the corner four times (`StepCornerVertical`). The road input moves at its rate through the step; the body's speed and the other wheel's compression hold. The loads passed on are the step's means, so the body takes the impulse the wheel did.

**What the body gets.** Along the suspension axis, the suspension's push plus the wheel's weight (the chassis mass includes the wheels, and Chaos pulls it all down); across the axis, the tyre's load through the links. The suspension's push comes from the wheel's momentum, N_z·F_t − m(du/dt + g), so it is exact whatever region or stop the step ended in. With the wheel at rest it is the tyre's normal force; in the air it is the wheel's inertia alone. The wheel's horizontal motion is the body's: its horizontal inertia stays in the chassis mass.

**Ride height.** Each spring carries its corner's load less its wheel's weight, so the static sag is (F_z − m g)/K_w: 8.4 cm front, 5.9 cm rear. `StaticGroundZ` uses this, and the CoG height is set from it after the suspension is loaded.

### Results

| Check | Result | Test |
|---|---|---|
| Ride height | 0.7107 m against the data's 0.7111 m (limit ±2 mm) | `Sim.Suspension` |
| Each corner's sag | its load less its wheel's weight over the wheel rate, within 1 mm | `Sim.Suspension` |
| Heave after a 2 cm drop | 1.64 Hz (axles 1.64 / 1.83 Hz), damping ratio 0.23 | `Sim.Suspension` |
| Settling from a 20 cm drop | still by 2.5 s; tyres carry m·g within 0.5 % | `Sim.Arch` |
| Body mode, quarter car | the series ride-frequency formula within 3 % | `Unit.Suspension.QuarterCar` |
| Wheel hop, quarter car, body held | √((K_w + K_t)/m) within 5 %; rings undamped, dies within 0.8 s with the dampers | `Unit.Suspension.QuarterCar` |
| Anti-roll bar | pushes the compressed side harder; a rolled axle settles level | `Unit.Suspension.AntiRoll` |

**What the new suspension changed elsewhere**
- **Driveline wheel hop** (4.6): with the wheel now moving up and down on its own mass between the dampers and the tyre, a launch on soft shafts hops at 10 Hz rather than 13.75 Hz, and less violently (0.81 rad/s against 3+). The test's band and amplitude now reflect that.
- **Limited-slip differential on the overrun** (4.5): with the bars sharing the rear load, the clutch pack holds a 25 km/h half-lock turn locked most of the time after a lift; it slips for fewer steps, each still exactly 60 N·m + 27 % of the input.
- **Puncture** (3.4): the bars move load off a flat corner onto the other front wheel. The flat tyre still sinks (44 mm against 10 mm) and drags harder for its load, but which way the car drifts is now a balance of a few tens of newtons. The Magic Formula's pressure term under-reads a flat's sidewall losses; Phase 8 models a run-flat tyre.
- **Gear speeds** (Phase 4 report card): the row now compares the driven wheels' speed with the ratios. On the limiter in 1st the torque pulses squat and bounce the rear, and the road speed is 3.3 % under the wheels'.

### Not built yet
- Kinematic curves, roll centres, anti-dive and anti-squat: 5.2. Until then lateral forces act at the contact patch and all load transfer is elastic.
- Motion-ratio curves and preload: the rates are linear at the wheel.
- The wheel's horizontal compliance (bushings) and the suspension's wind-up under drive and braking.
