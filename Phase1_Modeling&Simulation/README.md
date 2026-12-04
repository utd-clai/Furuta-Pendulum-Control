# Furuta Pendulum Control

MATLAB and Simulink models for analyzing and controlling a Furuta pendulum. The repository contains nonlinear simulation, linearization, phase-space analysis, symbolic derivation, and oscillation/energy analysis scripts.

## Requirements

- MATLAB
- Simulink
- MATLAB Symbolic Math Toolbox (required by `LinearizationSymbolically.m`, `symbolic2.m`, and `symbolicExample.m`)

The main scripts use only MATLAB and Simulink features unless noted above. A modern MATLAB release is recommended.

## Getting Started

1. Open MATLAB and set the repository folder as the current folder.
2. Open `Furuta.slx` in Simulink.
3. Run `furuta_init.m` to initialize model parameters and initial conditions.
4. Run the desired analysis script, for example:
   - `DataDrivenLinearization.m` — estimates state-space matrices from perturbations.
   - `PhaseSpaceAI.m` — generates pendulum phase portraits.
   - `EnergyPhaseSpaceAI.m` — examines energy and phase-space behavior.
   - `OscillationError.m` — evaluates oscillation errors across release conditions.
   - `Furuta3D.m` — animates a simulated nonlinear trajectory in 3D.

For symbolic derivations, open `LinearizationSymbolically.m`, `symbolic2.m`, or `symbolicExample.m` and run them with Symbolic Math Toolbox installed.

## Project Structure

- `Furuta.slx` — primary Simulink model.
- `furuta_init.m` — physical parameters and initial conditions.
- `DataDrivenLinearization.m` / `perturbAI.m` — data-driven linearization and perturbation analysis.
- `LinearizationSymbolically.m` / `symbolic*.m` — symbolic equation derivations.
- `PhaseSpaceAI.m` / `EnergyPhaseSpaceAI.m` — phase-space and energy analysis.
- `OscillationError.m` — oscillation and error sweeps.
- `Furuta3D.m` — 3D nonlinear simulation animation.
- `buildfile.m` — MATLAB build-tool tasks for checks and tests.

## Running Build Tasks

From the MATLAB Command Window:

```matlab
buildtool
```

This runs the configured code checks and tests when available.

## Notes

- Many scripts expect `furuta_init.m` to be run first.
- The `slprj/`, `simulink/`, and MATLAB cache directories are generated locally and should not be committed.
- Physical parameters are initialized in `furuta_init.m`; update them if the pendulum hardware or model differs.
