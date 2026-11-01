# Engine

Phase 4.1. Code: `Source/DriveSimPhysics/Public/Sim/Powertrain/DSEngine.h`. Tests: `DriveSim.Unit.Engine.*`.

The engine is a pure function of its state, the driver and ECU inputs, and the crank speed. It returns the net crank torque and its next control state. Since 4.4 it drives the car through the clutch and gearbox: the car evaluates it once per step and the clutch coupling integrates its speed (`08-clutch-gearbox.md`). `StepEngine` integrates it on its own, as with an open clutch or on a dyno.

## Torque

At crank speed ω and load L (the manifold pressure ratio, 0 to 1):

```
T = (T_full(ω) + T_fric(ω)) · L · spark · fuel  −  T_fric(ω)  −  T_pump · (1 − L)  −  T_acc  +  T_starter
```

- **T_full** is the published full-load brake-torque curve (`engine.torque_curve` in the vehicle data). Adding the friction back gives the indicated torque, so at full load the net torque is exactly the curve. Below the first point the torque falls linearly to 0 at standstill. Above the last point it falls to 0 over another 15 % of that speed.
- **T_fric**: friction mean effective pressure, fmep = 0.97 + 0.15 (N/1000) + 0.05 (N/1000)² bar (Heywood 1988, eq. 13.20), on the 2981 cm³ displacement through T = p·V_d / 4π. ⚠ Heywood fitted this on small four-cylinder engines, so it's an estimate here. It gives 27 Nm at 800 rpm and 87 Nm at 6000 rpm.
- **T_pump**: pumping loss with the plate shut, 0.9 bar (atmosphere less the manifold) on the displacement, 21 Nm, scaled by 1 − L.
- Engine braking with the fuel cut works out to 66 Nm at 3000 rpm and 108 Nm at 6000 rpm.

## Throttle and load

- **Pedal to plate:** plate = pedal^0.6. This is the drive-by-wire progression; drive modes change the exponent (Phase 12). ECU overrides (TCS, ESC, limp mode) cap the plate through `ThrottleLimit`.
- **Plate to area:** a butterfly's open area is A = 1 − cos(plate · 90°). The idle valve adds its bypass area on top.
- **Area to load:** L = A / (A + (1 − A) · rpm / 11 700). It's a flow balance between the plate and the engine's demand. A small opening fills the cylinders at low speed but not at high speed: a quarter pedal gives 64 % of full-load torque at 1500 rpm and 20 % at 6000 rpm. The 11 700 rpm reference puts idle at about 2 % open area and 0.23 load.

The turbo (4.3) will scale the full-load torque with boost, so that this map covers only the throttle.

## Speed, idle and stall

- **Inertia:** 0.20 kg·m² (⚠ estimate: crank, dual-mass flywheel and PDK clutch drum). A free rev from 1000 to 7000 rpm takes 0.31 s. The simulated time matches the analytical ∫ I/T dω within 2 %.
- **Starter:** 120 Nm at standstill, falling to 0 at 300 rpm. The engine fires after 0.7 s of cranking with the crank above 150 rpm.
- **Idle:** a PI loop on speed drives the idle air valve. Its integral is clamped to the valve's range, so it doesn't wind up during overrun. It holds 781–819 rpm while a 10 Nm A/C load switches on and off.
- **Overrun fuel cut:** the fuel cuts with a closed pedal above 1400 rpm and returns below 1100 rpm, so the engine catches idle on its own.
- **Stall:** once the engine has run up to idle, it dies if it's pulled below 500 rpm. In the test a 150 Nm lug at idle stalls it. On the car only manual mode can do this, because PDK opens its clutch first (4.4).

## Rev limiter

- **Soft cut:** spark retard ramps in over the last 100 rpm below the 7500 rpm redline, down to 80 % torque.
- **Hard cut:** the fuel cuts at the redline. It returns once the engine is 15 rpm below the redline and the cut has lasted at least 30 ms. The approved plan said 150 rpm of hysteresis, but with the car's inertia behind the engine that bounces at about 3 Hz. Real limiters cut in short bursts, so the cut is now set by time. That gives 18 Hz in 3rd (the plan asks for 10–20 Hz) and 25 Hz on a free rev.
- **Outputs:** `bFuelCut` is set while the limiter cuts; audio uses it for the bounce stutter.
- **Over-rev:** a crank driven past redline + 200 rpm (a money shift) records its peak speed as `OverRevSeverity` for the Phase 8 damage model.

## Coupling (Phase 4.6)

`EvaluateEngine` returns the torque at the current speed and the next control state (`Next`), and leaves the speed alone. The driveline solve adds I_engine to whatever the clutch couples, integrates the speed itself, and then commits `Next` with the final speed. This is the same split the transient tyre uses.
