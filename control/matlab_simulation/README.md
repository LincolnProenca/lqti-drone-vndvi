# Control Simulation & Gain Tuning (MATLAB)

## Overview
Nonlinear 4-DOF-controlled hexarotor simulation (modeled after the **DJI Matrice 600 Pro**) and discrete-time **LQT-I** controller design & optimization suite. Supports both ideal nominal flight and wind disturbances using real anemometer logs (`anemometer.mat`).

## Architecture
- `Simula.m` — Main closed-loop simulation script (50 Hz discrete controller driving a continuous-time nonlinear plant via ZOH sub-stepping at `hc = h/10`).
- `DroneINIT.m` / `DroneINIT6.m` — Hexarotor physical parameters (`m = 10.5 kg`, 6 rotors, `d = 0.57 m`), inertia tensors, inner PID loops, and wind profiles.
- `D.m` — Nonlinear Newton-Euler dynamics, aerodynamic drag, quaternion/attitude updates, and inner-loop attitude/velocity controllers.
- `Func.m` — Discrete LQT-I initialization, Riccati solver, delta-system control law, and optional RL policy updates.
- `OPT.m` / `costFunction.m` — Simulation-based tuning via MATLAB `fmincon` (Interior-Point, `UseParallel=true`) minimizing tracking error with quadratic control-saturation penalty (`umax > 3`).
- `GainFuncQeh.m` / `RLSreduction.m` — Auxiliary gain and recursive least-squares helper routines.
- `PLOT1.m` – `PLOT4.m` — Plotting scripts for tracking, errors, velocities, wind profiles, and 3D trajectories.
- `results/` — Saved simulation comparison plots (Cases 1–3, linear vs. nonlinear).

## Results
`fmincon` converged in **15 iterations (85 evaluations, ~10 min, 12 workers)** to `Qe = 0.0001`, `R = 0.4892`, `gamma = 0.9900`, reducing the cost from `1.630e3` to `9.292e2`. Case 1–3 plots in `results/` verify nominal equivalence, anemometer-wind stability, and abrupt wind-step rejection.

## Technical Challenges
- Coupling the nonlinear 6-DOF hexarotor plant with a discrete Riccati solver inside a black-box optimizer without analytical gradients.
- Handling simulation divergence gracefully (`J = 1e6` fallback inside `costFunction.m`) and preventing actuator saturation via quadratic barrier penalties.

## What I'd do differently
- Reconcile the saturation limit between `costFunction.m` (`umax > 3`) and the thesis text (`κ = 5`).
- Replace `assignin`/`evalin` calls to `Simula` inside `costFunction.m` with a pure function signature (`Simula(Qe, R, gamma)`) for safer parallel execution and cleaner unit testing.
- Auto-export synthesized gains directly to `ros_ws/src/rl_control/config/Parameters.yaml`.

## How to run
```matlab
% Run closed-loop simulation (set FLAG_OPT=0 inside Simula.m)
Simula;
PLOT2;

% Run parallel fmincon tuning (set FLAG_OPT=1 inside Simula.m)
OPT;
```
