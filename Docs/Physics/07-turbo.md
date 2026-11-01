# Turbo

Phase 4.3. Code: `Source/DriveSimPhysics/Public/Sim/Powertrain/DSTurbo.h`, plus the engine's load limit in `DSEngine.h` and the bridge in `DSEngineBridge.h`. Tests: `DriveSim.Unit.Turbo.*`, `DriveSim.Sim.Turbo`.

The 992.2's twin turbos fill the engine above atmospheric pressure. The torque curve is the steady full-load curve, so it already includes the steady boost. What the turbo model adds is the time the boost takes to build: **turbo lag**.

## Boost map

The steady full-load boost p_full(ω), in bar gauge, comes from the vehicle data (`engine.boost_curve`):

| rpm | 1000 | 2000 | 5000 | 6500 | 7500 |
|---|---|---|---|---|---|
| bar | 0.0 | 0.9 | 0.9 | 0.85 | 0.75 |

⚠ This is an estimate. Porsche publishes no boost figure for the 992.2. The 0.9 bar plateau is the 991.2 Carrera's stock peak of about 13 psi (COBB tuning guide), an engine of the same size and torque. The curve's shape follows the torque curve: it builds to the 450 Nm plateau at 2000 rpm and eases off as the torque falls past 5000 rpm.

## Load and boost

The throttle plate asks for a load L, from 0 to 1 of the full-load charge (`DSEngine.h`, as in 4.1). How much boost that needs:

```
p_need = L · (1 + p_full(ω)) − 1
```

- **p_need ≤ 0:** the plate alone sets the load and the turbo plays no part. Light cruising has no lag, as in a real car.
- **p_need > 0:** the wastegate holds p_need as the target. The engine can only burn what the turbo has spooled:

```
L_actual = min(L, (1 + p) / (1 + p_full(ω)))
```

At steady state p = p_target, so the torque is exactly the curve. Straight after a full-throttle step, p is about 0 and the engine makes what the atmosphere alone fills. At 3000 rpm that's 206 Nm against the curve's 450 Nm.

## Spool

```
dp/dt = (p_target − p) / τ
τ = τ_ref · (ω_ref / ω) / max(L_actual, 0.2),   τ_ref = 0.2 s at ω_ref = 3000 rpm, clamped to 0.05–3 s
```

The turbines run on exhaust energy, roughly speed × load. So the lag is long low in the rev range, short high up, and shortens itself as the boost (and load) builds. The step is the exact first-order solution, so it is stable at any time step.

- **Measured** (`DriveSim.Unit.Turbo.Lag`, engine held at speed): 90 % boost takes 0.87 s from 2000 rpm and 0.39 s from 4500 rpm. The plan's band is 0.5–1.0 s at 2000 rpm.
- ⚠ τ_ref is an estimate chosen for that band. No published spool time exists for this engine.
- **Falling boost:** without a blow-off, the boost falls with a 0.3 s time constant (wastegate open, turbines slowing).

## Overboost

When the ECU allows it (Sport+, Phase 12), the target rises by 0.1 bar at full load: the load gain is (1 + p_full + 0.1) / (1 + p_full), about 5 % more torque. It lasts 10 s of full load, then returns to the map. Backing off below 0.9 load rearms it. Nothing switches it on until the drive modes exist.

## Blow-off

On a lift that leaves the charge more than 0.3 bar above what the plate now wants, with over 0.3 bar of boost, the diverter valve opens. The boost then vents with a 0.05 s time constant.

- On the step it opens, the turbo publishes `BlowOff`, with an intensity of boost ÷ peak boost (0–1). Audio uses it in Phase 13.
- A full-boost lift vents below 0.1 bar in 0.11 s. A lift from under 0.3 bar makes no blow-off.
- `TurboShaft`, √(p / peak), is the normalised turbine speed for the spool whistle.

## In the car

Since 4.4 the engine drives the car through the clutch and gearbox (`08-clutch-gearbox.md`), so the boost-limited torque is what reaches the wheels.

- **Measured** (`DriveSim.Sim.Turbo`): flooring it from a 77 km/h cruise (5th, no boost), with the gear held on the paddles so a kick-down doesn't hide the lag, gives 0.27 m/s² straight away and 2.35 m/s² a second later, at 0.89 bar. The lift that follows blows off once.
- **Built in 4.3** (with the engine bridge): 3.2 m/s² at once and 5.5 m/s² after a second, at 0.9 bar in 3rd. That run let the gearbox kick down.
- **Shown:** the debug overlay shows boost against target and "BLOW-OFF". The HUD has a boost bar, and the telemetry fills its `Boost` and `EngineRpm` channels.
