# Vehicle physics architecture

The vehicle model is our own (tyres, suspension, powertrain, aero). Chaos only integrates the chassis rigid body and handles its collisions.

## Layers
| Layer | Where | Rules |
|---|---|---|
| Sim core | `Source/DriveSimPhysics/Public/Sim/`, `Private/Sim/` | Pure C++, SI units, no engine headers (checked by `Tools/check_header_purity.py`). Deterministic. |
| Glue | `Source/DriveSimPhysics/*/Components/DSVehicleSimComponent.*` | Runs the model on the Chaos physics thread, converts units, applies forces. |
| Pawn | `Source/DriveSim/*/Vehicle/DSVehiclePawn.*` | Box chassis, wheel visuals, camera, temporary keyboard input. |

## Physics-thread coupling
- Each vehicle registers its own `Chaos::TSimCallbackObject<FDSSimCallbackInput, FDSSimCallbackOutput>` via `CreateAndRegisterSimCallbackObject_External`. `OnPreSimulate_Internal` runs once per async physics step: **dt = 0.002 s (500 Hz)**, from `AsyncFixedTimeStepSize` in `Config/DefaultEngine.ini`.
- Phase 20 traffic may need one shared callback for many cars. The per-vehicle callback keeps Phase 2 simple.
- **Game → physics:** every game frame, `TickComponent` (TG_PrePhysics) writes the latest driver inputs, the chassis physics proxy and the world into the producer input. When one frame runs several physics steps, every step reuses that input.
- **Physics → game:** every step publishes a full `FDSVehicleState` snapshot. `PopOutputData_External` hands it to the game thread once the interpolated results time reaches that step.
- **Rendering:** the meshes and the chase camera hang off a `VisualRoot` that follows `UDSVehicleSimComponent::AdvanceRenderPose`, not the physics body.
  - **Why:** a frame picks up a varying number of 2 ms steps (5–9 at 50–90 fps), and the body's game-thread transform jumped with them. The original plan relied on Chaos async interpolation, but measured flat out it doesn't smooth the body: the apparent speed jumped 40 % RMS from frame to frame, and visibly worse the faster the car went (fixed 2026-10-20).
  - **How:** a render clock runs at frame rate. It's held three steps plus 1.5 frames behind the newest published step and nudged toward that target with a 0.5 s time constant. Position is blended and rotation slerped between the two snapshots either side of it. A jump over 10 m between steps counts as a teleport and restarts the clock.
  - **Wheels:** they use the snapshot nearest the clock.
  - **Chase camera:** it trails the visual pose with a first-order lag (rate 10/s), solved exactly for a target moving steadily through the frame. The spring arm's own lag was dropped because its result depends on frame length.
  - **Test:** `DriveSim.Sim.FrameSmoothness` accelerates flat out at random 50–90 fps. Body worst frame-to-frame jump: 1.9 %; camera: 0.0 %.
  - **Cost:** about 20–30 ms of extra visual latency. Physics and inputs are unaffected.

## Units at the boundary
Chaos works in cm, kg and s. The model works in SI. Conversions happen only in the glue:

| Quantity | Model → Chaos |
|---|---|
| Position | m × 100 |
| Force | N × 100 (kg·cm/s²) |
| Torque | N·m × 10⁴ |
| Inertia | kg·m² × 10⁴ |

## Chassis body setup (in `BeginPlay` and the first physics step)
- The mass override comes from `FDSChassisParams::Mass`, and the centre of mass offset from `CoGOffset`.
- The inertia tensor (diagonal, kg·m²) is written directly with `SetI` and `SetInvI` on the physics thread.
- **Sleep is disabled** (`ESleepType::NeverSleep`). Chaos otherwise puts the resting car to sleep between our force applications. The car then freezes off equilibrium: the rest test measured 1.7 % extra spring load.
- **Linear and angular damping are set to 0.** Unreal's default 0.01 linear damping would act as about 0.5 m/s² of fake drag at 180 km/h. All resistance comes from the model.
- CCD is always on. The plan said "above 30 m/s"; switching it at runtime gains nothing yet.

## Fixed step order (`FDSVehicleModel::Step`)
1. Read the chassis state from Chaos: position, rotation, CoG, linear and angular velocity.
2. Steering → wheel steer angles.
3. Contact patch per wheel: a 5 × 3 ray grid under the wheel centre, a memory of road samples, and an effective road plane ([04-tyres.md](04-tyres.md)).
4. Corner vertical solve: suspension and tyre springs in series → compression, tyre deflection and tyre load Fz per wheel.
5. Aero forces (drag only until Phase 6).
6. Powertrain torque → driven wheels.
7. Brake torque requests. Phase 7 aids modulate these per wheel.
8. **Four substeps at 2 kHz:** tyre slip → tyre forces → implicit wheel spin ([01-wheel-integration.md](01-wheel-integration.md)) → forces averaged over the substeps. The chassis velocity is held fixed through the substeps, because Chaos integrates it once per step.
9. Sum the forces: each wheel's `n·Fz + forward·Fx + right·Fy` acts at its contact point, and aero acts at the CoG.
10. Write the accumulator. The glue reduces it to one force at the CoG plus a torque, then calls `AddForce` and `AddTorque`.

## Wheel contact
Contact uses `UWorld::LineTraceSingleByChannel` (ECC_WorldDynamic, ignoring the car itself), **called from the physics thread**. Chaos Vehicles does the same in `UChaosWheeledVehicleSimulation::PerformSuspensionTraces`, so spike option A works and the option B collision cache isn't needed. Since Phase 3.1 the interface offers `Raycast` and `SphereSweep` (`SweepSingleByChannel`), and `FDSContactModel` builds the multi-point patch from them ([04-tyres.md](04-tyres.md)).

## Spike results (UE 5.8.3)
| Question | Result |
|---|---|
| Physics-thread callback every async step | ✅ `OnPreSimulate_Internal` runs at 500 Hz. 69,744 calls for 139.5 s of sim across the test suite. |
| Forces on the physics thread | ✅ `FRigidBodyHandle_Internal::AddForce` and `AddTorque`. Resting load equals m·g within 0.01 %. |
| Scene queries from the physics thread | ✅ Option A, world line traces (see above). |
| Determinism | ✅ Two 60 s scripted runs end **0 m** apart after about 1.1 km of driving. Rendering at 30, 60 and 144 fps gives identical states at the same step index. Replays and ghosts can be pure re-simulation from recorded inputs. |

## Testing a vehicle in a headless world
`DS::Test::FTestWorld` does three things the engine loop normally does:
- It calls `NotifyBeginPlay` (there's no game mode).
- It advances `GFrameCounter` every tick. Tick functions run at most once per counter value, so without this only the first frame ticks actors and physics.
- It calls `EndPlay` before destroying the world, so the physics callback is unregistered before the scene goes away.

It also sets `bShouldSimulatePhysics`, which `CreateWorld` leaves off.
