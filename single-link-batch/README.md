# Single-Link Batch Simulation

Vectorized batch-simulation variant of the single-link DP study: the same manipulator problem set up so many configurations can be swept efficiently in one run.

## Run

```matlab
ex02_dpa_singleLink
```

Run it from this folder with MATLAB + Simulink and the yadpf framework on your path.

## What it does

- Solves the DP problem on a smaller range - position X and velocity V 0-0.4, force F (-10-10) - on a 2-second horizon (`T_ocp = 0.05`), then traces the optimal trajectory from `[0 0]`.
- The stage cost penalizes deviation from the reference force 7.63 and the target position 0.4; the terminal target is `xf = [0.4 0]`.
- Validates the DP-optimal control by simulating it in the Simulink plant model, using the vectorized state-update hooks (`simulink_state_update_fn.m`, `trace_state_update_fn.m`) so the batch runs as one vectorized Simulink call instead of one call per state.

## Output

- A three-panel figure: optimal position `x1`, velocity `x2` and control `u` over time (see `plot1.jpg`-`plot3.jpg` for examples).
- The run time in minutes, printed at the end.

## Files

| File | Purpose |
| --- | --- |
| `ex02_dpa_singleLink.m` | Main script: DP solve, trace, Simulink validation, plots |
| `SingleLinkManipulator.slx` | Simulink plant model |
| `simulink_state_update_fn.m` | Vectorized batch state-update hook linking the DP solver to Simulink |
| `trace_state_update_fn.m` | State-update hook used while tracing the optimal trajectory |
| `zCheck.m` | Standalone DP check on a finer grid (X, V 0-0.4, step 0.0004) |
