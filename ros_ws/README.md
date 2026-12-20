# ROS Noetic Control Workspace & Docker Environment

## Overview
Onboard C++ ROS package (`rl_control`) and Docker runtime implementing real-time **50 Hz** trajectory tracking for the **DJI Matrice 600 Pro** via the DJI Onboard SDK (3.9) and `Onboard-SDK-ROS` (3.8).

## Architecture
- `src/rl_control/` — Catkin C++ package (Eigen + `roscpp`):
  - `LQTI_control_node.cpp` — Discrete-time delta-system LQT-I controller (primary flight node used in field tests).
  - `Reference_generator_node.cpp` — Autonomous internal exosystem `m[k+1] = Am * m[k]` publishing reference state and `(x, y)` output.
  - `LQR_control_node.cpp`, `LQT_control_node.cpp`, `RL_LQR_control_node.cpp`, `RL_LQT_control_node.cpp`, `RL_LQTI_control_node.cpp` — Baseline and RL-based controller variants.
  - `Model_system_node.cpp` — Simulated plant node for software-in-the-loop (SIL) testing without DJI hardware.
  - `config/Parameters.yaml` — System matrices (`Am_LQTI`, `Ad`, `Bd`, `Cd`), initial states, and tuned gains (`Kx_LQTI`, `Ky_LQTI`).
  - `launch/lqti_a3.launch` — Launches `LQTI_control_node`, `Reference_generator_node`, and automatic `rosbag` recording.
- `docker/` — Ubuntu 20.04 + ROS Noetic Dockerfile, entrypoint, SSH helper, and setup guides (`docs/`).

### Key ROS Topics
- Subscribed: `/dji_sdk/local_position`, `/dji_sdk/velocity`, `/rl_control/ref_generator`
- Published: `/dji_sdk/flight_control_setpoint_generic` (`sensor_msgs/Joy`, `ground_ENU`, flag `73`), `/rl_control/output_reference`

## Results
Validated end-to-end on real DJI M600 Pro hardware across DJI Assistant 2 HIL, nominal outdoor flight (typically within `±0.5 m` error), and tethered pull-disturbance outdoor stress testing.

## Technical Challenges
- Patching `dji_sdk_node_publisher.cpp` to disable RTK publishing when operating without an RTK module (prevented an invalid publisher crash on startup).
- Matching container UID/GID, `dialout` serial group permissions, and X11 forwarding for reliable lab/field workflows.
- Sanitizing DJI credentials (`app_id`, `enc_key`) from documentation prior to publishing.

## What I'd do differently
- Add C++ unit tests for `LQTIController` delta-state updates and `param_loader.hpp`.
- Replace broad `-v /dev:/dev --device-cgroup-rule='c *:* rmw'` flags with dedicated `udev` rules for the FTDI USB-UART adapter.
- Enable closed-loop altitude (`z`) and yaw (`ψ`) commands alongside `(x, y)` in `LQTI_control_node.cpp`.

## How to run
```bash
cd ros_ws/docker
docker build -t m600-lqti-ros .
```
Follow [`docker/docs/docker_m600pro.md`](docker/docs/docker_m600pro.md) to configure your own DJI `app_id` and `enc_key`, build `~/dji_ws` with `catkin_make`, and run:
```bash
roslaunch dji_sdk sdk.launch
roslaunch rl_control lqti_a3.launch
```
