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

## 5.4 Brakes

Code: `Source/DriveSimPhysics/Public/Sim/Chassis/DSBrakes.h`, called per wheel from `DSVehicleModel.cpp`. Tests: `DriveSim.Unit.Brakes.*`, `DriveSim.Sim.Brakes`. (5.2 and 5.3, geometry and steering, come after: the brakes mattered more for a drivable car, and depend on neither.)

```
p_demand = pedal · p_max                        (the booster's gain included)
p_line  → p_demand, first order, τ = 0.03 s       (fluid and seals taking up)
T_b     = p_line · A_pistons(one side) · μ_pad(T_disc) · r_eff · 2
m c dT/dt = 0.9 · T_b · |ω|  −  h(v) A (T − T_air)  −  ε σ A (T⁴ − T_air⁴),   h = 10 + 6 v^0.8 W/(m² K)
```

A locked wheel puts no heat in its disc: its energy goes into the tyre. The handbrake stays the placeholder's rear torque (a hydraulic-handbrake setting, for play). Cars without caliper data keep the placeholder's pedal-proportional torque.

| | Front | Rear | From |
|---|---|---|---|
| Pistons, one side | 26.3 cm² (3: Ø30/34/36 mm) | 19.3 cm² (2: Ø34/36 mm) | 6- and 4-piston calipers [PCNA-TD-2025]; bores ⚠ estimated |
| Effective radius | 0.150 m | 0.150 m | 350 mm discs [PCNA-TD-2025] less half a 50 mm pad |
| Disc mass | 10.8 kg | 8.9 kg | ⚠ grey iron ring, 34 / 28 mm thick [PCNA-TD-2025], 60 % solid |
| Line pressure at full pedal | 120 bar | | ⚠ typical emergency stop |
| Pad friction | 0.40 in its 150–500 °C window; 0.9 of it cold; fading to 0.85 at 600 °C, 0.68 at 700 °C, 0.5 at 850 °C | | ⚠ a generic road pad |

**Balance.** At equal pressure the calipers split the torque 58 % front. The 911 carries 64 % of its weight at the rear, so it wants far less front bias than a front-engined car: with the CoG 0.46 m up, both axles reach a 1.0–1.1 grip limit together near 55–57 % front. A first estimate of 65 % locked the fronts at 0.88 g; 61 % made the 60–0 stop longer than 58 %.

**Results**

| Check | Result | Test |
|---|---|---|
| Caliper torque, pad curve, pressure lag (63 % in τ), disc energy balance, cooling with speed | exact against the equations | `Unit.Brakes.*` |
| Full pedal | 7574 / 5558 N·m per axle (58 % front), 2.2 g worth: the tyres, not the brakes, set the stop | `Sim.Brakes` |
| Fade: ten stops 200→50 km/h at a 0.32 pedal | discs 128 → 617 °C; stops 186 m cold, 175 m with the pads in their window, 187 m by the tenth | `Sim.Brakes` |
| 60–0 mph, threshold braking without ABS | **46.9 m** (0.78 g mean) against the tested 29.9 m: **open** | `Sim.Brakes` |

**The 60–0 mph row is open.** The tested 98 ft (Carrera T, proxy) is with ABS: 1.23 g on average, so a longitudinal tyre peak near 1.25. The sim's tyres give about 1.0 on the front axle, which locks first (at a 0.38 pedal, about 0.9 g); squeezing the pedal on over 0.3 s does not move that, so it is the tyre's steady peak, not a transient. Scaling the tyres' longitudinal grip to 1.3 (LMUX) would fit the stop, but makes 0–100 km/h 3.83 s against the published 4.1 s, which LMUX 1.0 meets. Both published figures are with electronic aids (ABS; traction control on the launch), and the sim has neither until Phase 7, so Phase 7 calibrates the longitudinal grip against the two together. The card carries the row at ±5 % until then. **Update (7.2):** with ABS the stop is 39.3 m (0.93 g); the row moved to the ABS test and stays open on the tyre data, [13-aids.md](13-aids.md).

**Knock-on.** The robot's curved stop phases (`Tools/Tests/make_manoeuvres.py`) use half the pedal they did: the same pedal now gives about twice the torque, which locked the fronts mid-curve. The fuel test's cruise holds speed with half the brake gain, for the same reason.

### Not built yet
- An electronic parking brake as the default, pad wear and brake dust; the glowing-disc material (Phase 11) reads `DiscTemperature`.

## 5.5 Brake modulator

Code: `Source/DriveSimPhysics/Public/Sim/Chassis/DSBrakeModulator.h`, between the pedal and each caliper in `DSVehicleModel.cpp`. Tests: `DriveSim.Unit.BrakeModulator.*`.

One channel per wheel, as in an ESC hydraulic unit: an inlet valve from the master cylinder, an outlet valve to the low-pressure accumulator, and a return pump. The pedal sets the master cylinder's pressure, `p_mc = pedal · p_max`; each channel sets its caliper's.

| Valve state | Caliper pressure | Used by |
|---|---|---|
| Apply | → `p_mc` (or an aid's lower target), first order, τ = 0.03 s | the driver; an aid's reapply |
| Hold | kept | ABS, EBD |
| Dump | → 0 (or a target), first order, τ = 0.012 s | ABS |
| Boost | + 150 bar/s to a target, at most the 100 bar relief valve | TCS, ESC, brake assist |

The inlet's check valve returns fluid to the master cylinder whenever the caliper is above it, so lifting the pedal releases the brakes in Apply, Hold and Dump; only Boost shuts the master cylinder out. Because the rates are finite, an ABS cycle's frequency comes from the hydraulics rather than a timer. ⚠ The rates are typical ESC-unit figures, not Porsche data.

**Arbitration.** Aids call `FDSVehicleModel::GetBrakeRequests().RequestChannel(wheel, client, valve, target)` before every step they want a channel; each step clears the requests. The highest active client wins: ESC > ABS > EBD > TCS > the driver. The wheel state records the winner and its valve (`BrakeClient`, `BrakeValve`) for the ABS pedal pulse and the lamps (Phases 9 and 12). With no request the channel is the 5.4 line exactly, so no result above moved.
