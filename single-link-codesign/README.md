# Single-Link Control Co-Design

DP optimal control plus control co-design on a single-link manipulator: the plant (link mass) and the controller are optimized together, with the DP solution as the globally optimal benchmark.

## Run

```matlab
ex02_dpa_singleLink
```

Run it from this folder with MATLAB + Simulink and the yadpf framework on your path.

## What it does

- Solves the DP problem over position X (0-4), velocity V (0-5) and force F (-50-50) on a 2-second horizon (`T_ocp = 0.1`), then traces the optimal trajectory from `[0 0]`.
- Validates the DP-optimal control by simulating it in the Simulink plant model.
- Computes the co-design objective `f`, which trades control effort against link mass (mass = 3 kg) and the final position error against the target `xf = [4 0]`.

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
| `zCheck.m` | Standalone DP check on a finer grid (X, V 0-0.4) |
