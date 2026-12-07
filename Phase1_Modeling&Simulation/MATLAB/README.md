# Furuta Pendulum Control

Phase 1 MATLAB and Simulink models for simulating a Furuta pendulum and designing an upright balancing controller. `Furuta.slx` includes DC motor dynamics, voltage saturation, Coulomb and viscous friction, and full-state feedback.

## Requirements

- MATLAB and Simulink. The model was saved in R2026b.
- Control System Toolbox for the pole-placement check in `furuta_init.m`.
- Symbolic Math Toolbox for `LinearizationSymbolically.m`, `symbolic2.m`, and `symbolicExample.m`.
- Signal Processing Toolbox for peak detection in `OscillationError.m`.
- Simulink Control Design for `mylinearize.m`.

## Getting Started

Set the MATLAB current folder to this `MATLAB` directory. Run the following commands to initialize and simulate the model.

```matlab
furuta_init
open_system("Furuta.slx")
out = sim("Furuta");
```

`furuta_init.m` sets the physical and motor parameters, the initial state `x0`, and the feedback gain `L`. The default release angle is 10° from upright. To change the controller's target poles, edit the natural frequencies `omega1` and `omega2` or the damping ratios `damp1` and `damp2`, then rerun initialization.

The state order is `[phi; phidot; theta; thetadot]`. `phi` is the rotary arm angle and `theta` is the pendulum angle, with `theta = 0` upright and `theta = pi` hanging down. Angles are in radians in the model. The motor command is limited to `±Vmax` (10 V by default). `out.NonLinear` logs the four states followed by motor torque in N·m.

To animate the simulation, run `NonLinear = out.NonLinear;` followed by `Furuta3D`.

## Analysis Scripts

| Script | Purpose |
| --- | --- |
| [`FullStateDesignComparison.m`](FullStateDesignComparison.m) | Compares angle and motor torque responses for three feedback designs at release angles of 19°, 20°, and 21°. The script currently computes gains using the torque-input equations. |
| [`maxTorque_and_RegionofAttraction.m`](maxTorque_and_RegionofAttraction.m) | Sweeps upright release angles and records peak absolute motor torque and maximum pendulum excursion over four seconds. The excursion plot caps values at 90°. |
| [`LinearizationSymbolically.m`](LinearizationSymbolically.m) | Derives the upright and downward linear models with viscous friction and motor dynamics, and solves for the upright feedback gains. |
| [`DataDrivenLinearization.m`](DataDrivenLinearization.m) and [`perturbAI.m`](perturbAI.m) | Estimate local dynamics using finite-difference perturbations. |
| [`mylinearize.m`](mylinearize.m) | Linearizes `Furuta` at a supplied operating point and analysis I/Os, then plots the step response. |
| [`OscillationError.m`](OscillationError.m) | Compares simulated oscillation and growth rates with linearized predictions. |
| [`PhaseSpaceAI.m`](PhaseSpaceAI.m) and [`EnergyPhaseSpaceAI.m`](EnergyPhaseSpaceAI.m) | Explore phase portraits and energy exchange. Run `furuta_init` before the energy analysis. |

The torque sweep needs two release angles for its time plots. Replace the two commented `plotOscillation` lines near the top of the script with the following lines to plot the 5° and 20° runs.

```matlab
plotOscillation = find(Release_Degrees == 5, 1);
plotOscillation2 = find(Release_Degrees == 20, 1);
```

## Running Build Tasks

Run `buildtool` from this folder to launch the configured MATLAB code checks and tests.

Keep generated `slprj/`, `simulink/`, and MATLAB cache files out of version control.
