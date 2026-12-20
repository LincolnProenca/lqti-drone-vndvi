# Field Experiments & Telemetry Analysis

## Overview
Experimental validation assets and MATLAB `rosbag` analysis scripts for the **DJI Matrice 600 Pro** outdoor flight tests at **Grêmio da COPPE/UFRJ** (December 2025): HIL simulation, nominal autonomous flight, and tethered rope-pull disturbance testing.

## Architecture
- `analysis/rosview.m` & `analysis/rosview2.m` — Extract `/dji_sdk/local_position`, `/rl_control/output_reference`, and `/dji_sdk/flight_control_setpoint_generic`, align timestamps, interpolate reference trajectories, and compute per-axis RMSE.
- `plots/` — Exported XY trajectories, time-series tracking plots, errors, control commands, HIL screenshot, and grass vNDVI maps.
- `media/` — Field-test photo (`m600_tethered_flight.jpg`) and local raw DJI flight videos/archives (`raw_videos/`, gitignored).
- `rosbags/` — 13 recorded `.bag` flight logs (gitignored; kept locally).

## Results
- **Case 2 (Nominal):** Stable closed-loop tracking with errors typically within **±0.5 m**.
- **Case 3 (Tethered Disturbance):** Transient deviations exceeding **1.0 m** during abrupt manual pulls, recovered cleanly by integral action without instability or control saturation.
- **Integrated vNDVI Map:** Aerial frames collected during autonomous flight produced clear vigor maps separating healthy turf from exposed soil (`plots/campo_ndvi_set.png`).

## Technical Challenges
- Synchronizing asynchronous ROS topic streams and handling a bag recording that lacked `/rl_control/output_reference` (handled in `rosview2.m` via analytical hypotrochoid fallback reconstruction with time-offset alignment).

## What I'd do differently
- Add a pure-Python analysis script using `rosbags` so anyone can reproduce RMSE tables and plots without MATLAB.
- Store synchronized camera trigger timestamps inside the same rosbag for exact pose-to-frame georeferencing.

## How to run
Requires MATLAB with ROS Toolbox and local `.bag` files in `rosbags/`:
```matlab
cd field_experiments/analysis
% Update bagFileName path if pointing to ../rosbags/<file>.bag
rosview2
```
