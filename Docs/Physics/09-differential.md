# Differential

Phase 4.5. Code: `Source/DriveSimPhysics/Public/Sim/Powertrain/DSDifferential.h`; the driveline solve runs in the wheel substeps of `DSVehicleModel.cpp`. Tests: `DriveSim.Unit.Differential.*`, `DriveSim.Sim.Differential`.

The gearbox's output torque now reaches the wheels through differentials: one on each driven axle, and a centre one between the axles when both are driven. Each splits its input torque over two outputs and can limit how far their speeds differ.

## What the 911 has

**The 992.2 Carrera's rear differential is open**, so that is what the hero car runs. Porsche's lock comes with PTV Plus, which Porsche says "isn't available for all models" [PAG-13-2024]; third-party listings show it from the Carrera S up. No Porsche document found names the base car's differential outright, so this is listed as a gap in the reference sheet.

The other types are built and tested for the cars that have them, and for play-test comparison: `ds.diff open | locked | lsd | torsen | viscous` swaps the driven axle's differential on the running car.

## The model

Outputs A and B are the left and right wheels of an axle, or the front and rear axles of a centre differential.

```
T_A = s · T − X        T_B = (1 − s) · T + X        ω_in = s · ω_A + (1 − s) · ω_B
```

- **s** is the open torque split: 0.5 for an axle, anything from 0 to 1 for a centre differential. With s = 0 the input shaft is rigid with output B and the lock is a hang-on clutch to output A.
- **X** is the torque the lock moves from the faster output to the slower one. The torque difference it adds, 2X, is what the debug panel shows and the telemetry records: `DiffLockTorque` for the rear differential, `DiffLockTorqueFront` and `DiffLockTorqueCentre` for the others.
- Power is conserved: T · ω_in = T_A · ω_A + T_B · ω_B + X · (ω_A − ω_B), the last term being the heat in the lock.

**Lock capacity**, the largest torque difference the lock holds:

| Type | Capacity |
|---|---|
| Open | 0 |
| Clutch pack | preload + lock × \|T\|, with a locking value driving and another on the overrun |
| Torsen | the same, with lock = (TBR − 1)/(TBR + 1) from the torque bias ratio and little or no preload |
| Viscous | none: 2X = rate × \|ω_A − ω_B\|ⁿ, with n below 1 for a fluid that thins as it shears |
| Electronic | whatever its controller commands (PTV Plus; the controller is Phase 7's) |
| Locked | unlimited |

- **Driving or overrun** is decided by the torque's direction alone, as the ramps are: driving in reverse loads the coast ramps.
- **Ramp angles:** a ramp at angle θ to the axle's axis turns the cross pin's force into a clamp force 1/tan θ as large, so lock = μ · N · r_clutch / (r_ramp · tan θ) with N friction faces a side. Four faces, μ = 0.1, 45 and 40 mm radii: 0.45 at 45° and 0.78 at 30°. `RampLockValue()` gives it; the data stores the locking values.
- **Torsen** with one wheel in the air sends nothing to either: its capacity is proportional to the input torque, and a wheel in the air takes none.

### Locked or slipping, solved implicitly

As with the clutch (`08-clutch-gearbox.md`), each output's speed after the substep is linearised in its own torque, ω' ≈ ω₀ + g · T. The torque that leaves both at one speed is

```
X* = [ω_A0 + g_A · s T − ω_B0 − g_B · (1 − s) T] / (g_A + g_B)
```

- If |2X*| is inside the capacity, the differential is locked and carries X*.
- Otherwise it slips at the capacity in the direction of X*, plus the viscous part at the speed difference that is left (in closed form for n = 1, by bisection otherwise).

There is no separate locked state to chatter between: a lock whose outputs meet simply stays inside its capacity on the next substep.

The outputs are not really linear: a brake can hold a wheel, a tyre can saturate. So the solve is linearised twice, first at the open split and then at its own answer. A spool against one wheel held by its brake and one rolling free needs the second pass to break the held wheel loose.

An axle's response is found through its own differential, so the centre differential sees the axle differentials inside it.

The clutch coupling's two trial torques (`08-clutch-gearbox.md`) go through the whole driveline the same way. They now sit at the last substep's axle torque and 100 Nm beyond it, where they used to sit at 0 and 100 Nm: a limited-slip differential's capacity depends on the torque through it, so trials near zero would find it slipping when at the working torque it is locked.

An open differential skips the differential solve. The hero car's numbers move only by the trial torques' new place: its response is a straight line except where a brake holds a wheel. Measured after the change: 0–100 km/h 4.38 s, 0–200 km/h 14.20 s and upshifts of 150–152 ms, as in 4.4.

## Measured

`DriveSim.Unit.Differential.Solve`:
- A 60 Nm, 22 %/27 % clutch pack with 1000 Nm in and one wheel spinning sends 360 Nm to it and 640 Nm to the other (280 Nm apart); on the overrun, 330 Nm apart.
- Two wheels 5 rad/s apart under loads 100 Nm apart lock after 83 substeps, with one change of state in 2 s, and then carry exactly 100 Nm.

`DriveSim.Unit.Differential.Node`: a spool with one wheel held by 2000 Nm of brake and the other free at 5 rad/s moves 8500 Nm and leaves both at 2.167 rad/s. A wheel held at rest by 40 Nm of brake and already pushed backwards breaks away backwards, as the exact answer has it (−45 and −15 Nm).

`DriveSim.Unit.Perf.ModelStep`, mean cost of a 2 ms step: 20 µs with the open differential, 22 µs with a limited-slip one, 35 µs with four-wheel drive through three limited-slip differentials.

`DriveSim.Unit.Differential.Driveline`, the box car with all four wheels driven:
- All open: 300 Nm a wheel.
- A 30:70 centre split: the rear wheels get 7/3 of the fronts' torque.
- A locked centre turns both axles at 29.77 rad/s, where open they run at 30.58 and 29.04 (the front tyres are smaller).
- An on-demand coupling (s = 0, electronic lock) flat out: 1200 Nm to each rear wheel and none to the fronts with no command; commanded to 400 Nm, 100 Nm to each front wheel and 1100 Nm to each rear.
- Turning at 0.5 rad/s, the rear wheels run 2.25 rad/s apart open and together locked.

`DriveSim.Sim.Differential`, the 911:
- **Pulling away with the left wheels on ice**, 3 s flat out: open 10.5 km/h, the wheel on ice running up to 441 rad/s ahead; 22 %/27 % limited-slip 16.2 km/h; locked 37.2 km/h. Locked, the differential's outputs part by less than 10⁻¹⁰ rad in the 3 s, while the wheels, on their half-shafts, differ by up to 12 rad/s as the shafts wind and unwind (`10-driveline.md`).
- **Half lock at 20 km/h:** open, the rear wheels differ by 2.90 rad/s against the turn's 2.81 and the circle is 9.1 m in radius; locked, they turn as one (0.01 rad/s apart) and the car runs wide, at 10.9 m.
- **Throttle against overrun in that turn**, limited-slip, in 1st: on the throttle the lock carries 586 Nm at 2391 Nm into the differential (60 + 22 %); on the lift, 332 Nm at 1007 Nm of engine braking (60 + 27 %). It sends the torque to the inner wheel both times.

## Not yet

- (Since 4.6 the differential's outputs are the half-shafts' inner ends, not the wheels: `10-driveline.md`.)
- PTV Plus (an electronically controlled lock with brake torque vectoring) belongs with the driver aids in Phase 7. The electronic type is its lock; nothing commands it yet.
- The reference data takes open, locked, clutch-pack and Torsen differentials. A viscous one has no data fields until a car needs it.
