# Powertrain

Phase 4 as a whole: how the parts fit, and what the car does with them against the published figures. Each part has its own page with its equations:

| Part | Page | Code |
|---|---|---|
| Engine: torque map, friction, inertia, idle, stall, rev limiter | [05-engine.md](05-engine.md) | `Sim/Powertrain/DSEngine.h` |
| Fuel: BSFC flow, tank mass at the tank, starvation, range | [06-fuel.md](06-fuel.md) | `Sim/Powertrain/DSFuel.h` |
| Twin turbo: spool lag, wastegate, overboost, blow-off | [07-turbo.md](07-turbo.md) | `Sim/Powertrain/DSTurbo.h` |
| Clutches and the 8-speed PDK: auto, paddles, H-pattern | [08-clutch-gearbox.md](08-clutch-gearbox.md) | `Sim/Powertrain/DSClutch.h`, `DSGearbox.h` |
| Differentials: open, locked, clutch pack, Torsen, viscous, centre | [09-differential.md](09-differential.md) | `Sim/Powertrain/DSDifferential.h` |
| Driveline: half-shafts, inertias, per-gear efficiency, the coupled solve | [10-driveline.md](10-driveline.md) | `Sim/Powertrain/DSDriveline.h` |

`DSPowertrain.h` ties them together: once per 500 Hz step it runs the gearbox's decisions, the turbo and the engine's torque; the clutches, differentials and half-shafts are then solved together with the wheels in each 2 kHz substep (`DSVehicleModel.cpp`).

```
pedal -> engine (torque map x boost - friction) -> clutch (slip or locked) -> gear -> final drive
  -> output shaft -> differential -> half-shafts -> wheels -> tyres -> road
fuel tank -> fuel flow (BSFC x power) -> starvation cuts the engine
```

## Phase 4 report card

`DriveSim.Sim.PowertrainReport` measures each row in a headless world on a flat dry strip, with the hero car as it comes (open rear differential, PDK in D unless the row says otherwise). Rows go to `Saved/ReportCards/phase4_rows.json`; `Tools/Analysis/report_card.py` turns them into the card.

| Row | Target | Result | How |
|---|---|---|---|
| Wheel torque in 3rd, worst of 6 points (1500 to 6500 rpm) | curve × ratio × efficiency, ±3 % | **−0.11 %** | Flat out against the brakes, which hold each speed (a brake dyno) |
| 0–100 km/h | 4.1 s ±5 % [PAG-PK-2024] | **4.20 s** | Flat out from rest in D, timed from the first movement |
| 0–160 km/h | 9.2 s ±5 % [PAT-TD] | **8.96 s** | Same run |
| 0–200 km/h | 14.1 s ±5 % [PAT-TD] | **13.93 s** | Same run |
| Quarter mile | 12.3 s ±5 % [PCNA-TD-2025] | **12.34 s** | Same run |
| Quarter-mile trap speed | 188.6 km/h ±3 % [EDM-C-2025] | **189.5 km/h** | Same run |
| Driven wheels' speed on the limiter against the ratios, worst of gears 1–5 | ±2 % | **+1.38 %** (1st) | Flat out on the paddles, one second on the limiter in each gear; the road speed is lower by the tyres' slip (3.3 % in 1st, under 1 % above) |
| Engine speed held on the limiter, worst of gears 1–5 | redline 7500 rpm, ±3 % | **−1.92 %** | Same run |
| WLTC class 3b consumption | WLTP combined 10.1 l/100 km ±10 % [PAG-PK-2024] | **10.00 l/100 km** | The cycle's 1800 s speed trace, inside the WLTP's ±2 km/h / ±1 s band throughout |

**Provisional.** Acceleration and top-speed rows run on drag-only aero; they are final after Phase 6 (aero). The figures are re-measured on the Phase 5.1 suspension.

**Notes from the runs**
- The car moves 0.20 s after the pedal: the PDK's clutch fills and bites. Timing starts at the first movement, as timing gear does.
- 80–120 km/h (published 2.5 s, procedure not given) takes 2.35 s through the gears and 3.06 s from the pedal on a kick-down from a steady 80 km/h (5th to 3rd). The published figure sits between the two.
- WLTP by phase: low 15.8, medium 10.4, high 8.8, extra high 8.6 l/100 km. The low phase is mostly idling and pulling away, where a real car's stop-start would save fuel; the sim has none.
- On the limiter the engine sits a little under the redline: the soft cut starts 100 rpm before it and the hard cut bounces (7250–7520 rpm in 4th). The 5th-gear run is drag-limited at 264 km/h and holds a steady 7390 rpm on the soft cut.
- Gears 6 to 8 are overdrives: at the redline they would pass the published 294 km/h top speed, so drag stops the car first. Top speed is a Phase 6 row.

## What Phase 4 left for later
- Anti-shunt torque shaping, launch control and the PTV Plus lock: Phase 7.
- Stop-start, a dual-mass flywheel, gear backlash: not planned.
- Engine sounds use the limiter's `FuelCut` event and the turbo's blow-off: Phase 13.
