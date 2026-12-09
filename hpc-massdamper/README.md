# HPC Mass-Damper Batch Simulation

HPC-oriented, vectorized DP batch simulation on a mass-damper system: a small, fast problem for testing the parallel batch workflow before running it on bigger plants.

## Run

```matlab
ex02_dpa_mass
```

Run it from this folder with MATLAB + Simulink, the yadpf framework on your path, and the Parallel Computing Toolbox for the `parfor` batch step.

## What it does

- Moves a 1 kg mass with damping 0.1 from x = 0 to x = 0.5 in exactly 1 second, coming to rest at the destination, with force bounded between -4 N and 4 N.
- Solves the DP problem on grids X, V 0-1 and F -4-4 (step 0.1) on a 1-second horizon (`T_ocp = 0.1`), then traces the optimal trajectory from `[0 0]`.
- The state update runs the Simulink plant model in parallel: `simulink_state_update_fn.m` opens a parallel pool and steps every grid case one step ahead with `parfor`, calling `run_simulink_simulation.m` for each case.
- Validates the DP-optimal control by simulating it in the `massDamper` Simulink model and computes the objective `fval`.

## Output

- A three-panel figure: optimal position `x1`, velocity `x2` and control `u` over time (see `plot1.jpg` for an example).
- The run time in minutes, printed at the end.

## Files

| File | Purpose |
| --- | --- |
| `ex02_dpa_mass.m` | Main script: DP solve, trace, Simulink validation, plots |
| `massDamper.slx` | Simulink plant model |
| `simulink_state_update_fn.m` | Parallel (parfor) state-update hook for the batch step |
| `run_simulink_simulation.m` | Helper that runs one Simulink step for a single state/input pair |
