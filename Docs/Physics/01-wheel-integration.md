# Wheel spin integration

Code: `Source/DriveSimPhysics/Public/Sim/Subsystems/DSWheelIntegrator.h` (`DS::IntegrateWheelSpin`). Tests: `DriveSim.Unit.Phys.WheelIntegrator`.

## Problem
Each wheel's spin ω obeys

  I·dω/dt = T_drive − r·Fx(ω) − T_friction·sign(ω)

- Fx is the tyre's longitudinal force, which depends on ω through the slip ratio κ = (ω·r − vx)/max(|vx|, v_min).
- T_friction is the brake torque plus rolling resistance. It always opposes rotation.

The tyre term is **stiff**. The placeholder tyre at low speed has d(r·Fx)/dω = C_κ·r²/v_min, about 5,000 N·m·s for a 0.33 m wheel. Explicit Euler is stable only for dt < 2I/(d(r·Fx)/dω), about 0.5 ms for I = 1.2 kg·m². That is right at our 2 kHz substep. A real Pacejka tyre near zero slip is stiffer still.

## Implicit tyre term
Linearise the tyre torque about the current spin: r·Fx(ω⁺) ≈ r·Fx₀ + k·(ω⁺ − ω), where k = d(r·Fx)/dω ≥ 0. Substituting gives backward Euler for the tyre term:

  I·(ω⁺ − ω) = dt·(T_drive − r·Fx₀ − k·(ω⁺ − ω))

  ⇒ ω⁺ = ω + dt·(T_drive − r·Fx₀) / I_eff, where I_eff = I + dt·k

This is unconditionally stable: with no other torque, ω⁺ − ω_eq = (I / I_eff)·(ω − ω_eq), and 0 < I/I_eff ≤ 1. When the tyre is saturated (on the friction circle), Fx no longer depends on ω, so k = 0 and the step is explicit with a bounded force.

## Friction torque clamp
Brake and rolling resistance are Coulomb friction: they can stop a wheel but never spin it backwards. Applying them as a plain torque makes ω flip sign every step around zero (chatter). Instead:

1. ω_free = ω + dt·(T_drive − r·Fx₀)/I_eff, the spin with no friction.
2. Δω_f = dt·T_friction/I_eff, the most friction can remove this step.
3. If |ω_free| ≤ Δω_f, then ω⁺ = 0 and the wheel is **locked**: friction absorbs the rest.
4. Otherwise ω⁺ = ω_free − sign(ω_free)·Δω_f.

A locked wheel therefore stays at exactly 0 while the brake torque exceeds what the drive and tyre need to move it. The unit test holds a wheel for 10 s against an alternating ±400 N·m tyre torque and requires ω == 0 at every step.

## Where it runs
`FDSVehicleModel::Step` calls it 4 times per 2 ms physics step (dt = 0.5 ms):
1. Evaluate the tyre at the current ω to get Fx₀ and k.
2. Integrate.
3. Re-evaluate the tyre at the new ω for the force sent to the chassis.

The chassis gets the average force over the 4 substeps.
