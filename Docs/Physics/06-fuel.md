# Fuel

Phase 4.2. Code: `Source/DriveSimPhysics/Public/Sim/Powertrain/DSFuel.h`, plus the fuel flow in `DSEngine.h`. Tests: `DriveSim.Unit.Fuel.*`, `DriveSim.Sim.Fuel`.

The engine reports how much fuel it burns. The tank drains by that amount, tells the engine whether it gets fuel next step, and its mass rides on the chassis at the tank. The engine drives the car only from 4.6, so until then the car carries its fuel but burns none of it (`FuelFlow` stays 0).

## Consumption

The fuel flow follows the charge, not the torque. That way spark retard (soft limiter, TCS, upshift cut) wastes fuel the way it does in a real engine.

```
ṁ = (T_full(ω) + T_fric(ω)) · L · ω / (η_i · LHV) · enrich
```

- **η_i**: gross indicated efficiency, 0.39. ⚠ This is an estimate: a modern direct-injection turbo petrol engine at about 10:1 compression typically reaches 0.37–0.40.
- **LHV**: 42.5 MJ/kg, the lower heating value of E5–E10 petrol.
- **enrich**: 1 below 0.9 load, rising to 1.12 at full load. This is the rich mixture the ECU runs to protect parts (λ ≈ 0.9).
- **Brake-specific consumption** comes out of the model rather than being looked up in a separate map. At part load the friction and pumping losses take a bigger share of the work, so BSFC rises:
  - best island: 237 g/kWh at 2000 rpm and 0.9 load (the plan expects about 240);
  - idle: 1.05 l/h at 800 rpm.
- **Steady cruise** uses the EPA road load, the gear ratios and 88 % driveline efficiency:

| Speed | Gear | Engine | l/100 km |
|---|---|---|---|
| 77.7 km/h (the EPA highway cycle's average) | 7th | | 6.8 |
| 100 km/h | 8th | 1535 rpm | 7.5 |
| 130 km/h | 8th | 1996 rpm | 10.1 |

**What the data allows.** Porsche publishes only the combined WLTP figure (10.1–10.7 l/100 km) and the EPA labels. It doesn't publish the per-phase WLTP values the plan asked for (see the reference sheet's gaps). A steady cruise always uses less than a cycle at the same average speed, because the cycle adds acceleration. So the test holds steady cruise below the EPA highway label (9.4 l/100 km). A full drive-cycle check needs the car driving through the powertrain, which comes in 4.6.

## Tank and mass

- **Size and fuel:** 63 l (cited) of 0.745 kg/l petrol. The plan's 64 l was the 992.1 figure.
- **Where the weight goes:** the chassis mass is the EU kerb mass, which already counts a 90 % full tank. The model adds the difference as a point mass at the tank: (litres − 0.9 × 63) × 0.745 kg, from +4.7 kg when full to −42.2 kg when empty.
- **How it's applied:** a point mass m fixed to the body pushes on it with m (g − a_tank), where a_tank is the CoG's acceleration plus the centripetal term. The angular acceleration term is left out (Δm/M ≤ 3 %). This moves both the weight and the inertial load with the fuel level, without touching the Chaos body's mass properties.
- **Tank position:** ⚠ centred on the front-axle line, 0.30 m above the ground. The 992's tank sits under the front luggage floor, and no exact position is published.
- **Measured:** the car spawns with a full tank. Emptying it takes 463 N off the front axle (the fuel weighs 460 N) and 3 N off the rear.

## Starvation

- **When:** with less than 8 l in the tank, horizontal acceleration above 0.8 g held for 1.5 s uncovers the pickup. It covers again after 0.5 s below that.
- **What happens:** while uncovered, the injectors lose fuel in random 50 ms slots. Half the slots cut at 8 l, rising to all of them at empty.
- **Deterministic:** the slot pattern is a hash of the slot index, so a replay stutters the same way.
- **Measured:** 10 s at 1.0 g cuts 54 % of the time with 5 l and never with 30 l. The first cut comes at 1.50 s.
- **Running dry:** an empty tank stops the engine, and cranking won't start it. Once refuelled, it starts.

## World API

- `UDSVehicleSimComponent::Refuel(litres)`: a pump adds fuel, up to the brim.
- `SetFuelLitres`, `GetFuelLitres`, `IsFuelLow` (warning below 9 l), `GetRangeEstimateKm`.
- **Range estimate:** fuel and distance are both averaged with an exponential decay over about 20 km of driving. It starts from the WLTP combined midpoint (10.4 l/100 km).
- **Console:** `ds.fuel [litres]` sets the level (default full) and logs the mass and the range.
- **Telemetry:** the `FuelMass` and `FuelRate` (g/s) channels.
