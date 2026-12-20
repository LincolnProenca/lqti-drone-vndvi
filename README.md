# Autonomous UAV Trajectory Tracking (LQT-I) & RGB vNDVI Pipeline

[![ROS](https://img.shields.io/badge/ROS-Noetic-22314E?logo=ros&logoColor=white)](http://wiki.ros.org/noetic)
[![C++](https://img.shields.io/badge/C%2B%2B-11%2B-00599C?logo=cplusplus&logoColor=white)](#architecture)
[![MATLAB](https://img.shields.io/badge/MATLAB-Control%20%26%20Optimization-0076A8)](#how-to-run)
[![Python](https://img.shields.io/badge/Python-3.8%2B-3776AB?logo=python&logoColor=white)](#how-to-run)
[![Docker](https://img.shields.io/badge/Docker-DJI%20M600%20Pro-2496ED?logo=docker&logoColor=white)](ros_ws/docker/Dockerfile)

> **B.Sc. Thesis (Control & Automation Engineering, UFRJ, 2025)** — End-to-end optimal trajectory tracking control (**LQT-I**) deployed in **ROS Noetic + Docker** on a **DJI Matrice 600 Pro** hexarotor, paired with a low-cost **RGB visible NDVI (vNDVI)** pipeline validated on real vineyard and field-test imagery.

*Author: **Lincoln Rodrigues Proença** — Escola Politécnica, Federal University of Rio de Janeiro (UFRJ)*  
*Advisors: Prof. Claudio Miceli de Farias (LabNet) & Prof. Alessandro Jacoud Peixoto (LEAD) · Partner: Fazenda IP Fittipaldi (Petrolina, PE, Brazil)*  
*Full Thesis PDF: [UFRJ Official Repository (projpoli10049599.pdf)](http://www.repositorio.poli.ufrj.br/monografias/projpoli10049599.pdf)*

---

## Overview

Precision viticulture in northeastern Brazil relies heavily on manual sampling—inspecting less than 0.01% of the vineyard area, introducing delays of 4–7 days, and limiting early detection of fungal diseases, irrigation failures, or canopy stress. Satellite imagery helps, but cloud cover and low revisit rates restrict continuous monitoring.

This project delivers an integrated, lower-cost autonomous monitoring stack combining two engineering pillars:

1. **Optimal Trajectory Tracking (LQT-I):** A discrete-time **Linear Quadratic Tracking with Integral Action** controller with an internal autonomous reference generator and **delta-system** formulation for constant wind/disturbance rejection. Tuned offline via **simulation-based nonlinear optimization** (`fmincon`) against a full 6-DOF/4-DOF-controlled nonlinear hexarotor model, then deployed in **C++/ROS Noetic** on a real **DJI Matrice 600 Pro**.
2. **RGB Vegetation Monitoring (vNDVI):** A computer-vision pipeline that replaces expensive multispectral cameras with standard RGB imagery using the **vNDVI** index (Costa et al., 2020), benchmarked against **NDVI<sub>Arai</sub>** (Arai et al., 2016) on real vineyard imagery from Fazenda IP Fittipaldi and aerial frames captured during autonomous field flights.

### Repository Highlights

- Core **C++ ROS control nodes** (`LQTI_control_node.cpp`, `Reference_generator_node.cpp`, plus LQR/LQT/RL variants) and **Dockerized DJI Onboard SDK 3.9** environment
- **MATLAB nonlinear hexarotor simulator** with measured anemometer wind profiles and `fmincon` Interior-Point gain tuning
- Standalone **Python CLI pipeline** (`vndvi_pipeline/compute_vndvi.py`) refactored from the research notebook with safe zero-pixel handling
- **Real field validation** progressing from DJI Assistant 2 HIL → nominal outdoor flight → tethered external-disturbance stress test
- Complete **LaTeX thesis source** under [`docs/thesis/`](docs/thesis/)

> **Note on Lab Ecosystem & Raw Media:** Some upstream flight/lab utilities and the DJI Onboard SDK live outside this repository (built inside the Docker image). Large raw `.MP4` flight videos (~12 GB), `.bag` telemetry logs, copyrighted reference papers, and the 52 MB `FinalThesis.pdf` are intentionally excluded via `.gitignore`. You can read the complete thesis PDF on the [UFRJ Official Repository](http://www.repositorio.poli.ufrj.br/monografias/projpoli10049599.pdf), browse the LaTeX source under [`docs/thesis/`](docs/thesis/), and view curated plots and field media in [Results](#results).

---

## Architecture

### System Pipeline

```mermaid
flowchart LR
    subgraph Offline["Offline Design & Tuning (MATLAB)"]
        A["Nonlinear Hexarotor Model<br/>(Newton-Euler + Drag + Wind)"]
        B["Trajectory Synthesis<br/>(Laplace + ZOH: Am, Cm)"]
        C["fmincon Interior-Point<br/>Optimizer (Qe, R, gamma)"]
        B --> C
        A --> C
    end

    subgraph Onboard["Onboard Computer (Docker · ROS Noetic · 50 Hz)"]
        D["Reference_generator_node<br/>m[k+1] = Am · m[k]"]
        E["LQTI_control_node<br/>Delta-System State Feedback"]
        F["dji_sdk_node<br/>(Onboard SDK 3.9 / 3.8 ROS)"]
        D -->|"/rl_control/ref_generator"| E
        E -->|"/dji_sdk/flight_control_setpoint_generic"| F
        F -->|"/dji_sdk/local_position<br/>/dji_sdk/velocity"| E
    end

    subgraph Hardware["UAV Platform"]
        G["DJI Matrice 600 Pro<br/>(A3 Flight Controller + RGB Camera)"]
    end

    subgraph Vision["Post-Flight Vegetation Pipeline (Python)"]
        H["RGB Aerial Frames"]
        I["vNDVI & NDVI_Arai<br/>compute_vndvi.py"]
        J["Comparative Vigor Maps"]
        H --> I --> J
    end

    C -->|"Parameters.yaml<br/>(Kx_LQTI, Ky_LQTI, Am, Cm)"| D
    C -->|"Optimal Gains"| E
    F <-->|"UART 921600 baud"| G
    G --> H
```

### Key Components

| Module | Path | Stack | Role |
| :--- | :--- | :--- | :--- |
| **Control Simulation & Tuning** | [`control/matlab_simulation/`](control/matlab_simulation/) | MATLAB | Nonlinear M600 model, wind profiles, LQT-I synthesis, `fmincon` optimization |
| **Onboard ROS Package** | [`ros_ws/src/rl_control/`](ros_ws/src/rl_control/) | ROS Noetic, C++, Eigen | Real-time 50 Hz LQT-I, LQR, LQT, and RL control nodes + reference generator |
| **Docker Runtime** | [`ros_ws/docker/`](ros_ws/docker/) | Docker, Ubuntu 20.04 | Reproducible ROS Noetic + DJI Onboard-SDK 3.9 + Onboard-SDK-ROS 3.8 image |
| **Field Experiment Analysis** | [`field_experiments/`](field_experiments/) | MATLAB, rosbag | Post-flight extraction, interpolation, RMSE calculation, and plotting |
| **vNDVI Pipeline** | [`vndvi_pipeline/`](vndvi_pipeline/) | Python, NumPy, Matplotlib | Standalone CLI for RGB-based vNDVI and NDVI<sub>Arai</sub> map generation |
| **Thesis & Docs** | [`docs/thesis/`](docs/thesis/) | LaTeX (COPPE/Poli UFRJ) | Full monograph source and figures |

### Mathematical Formulation: Discrete-Time LQT-I

For low-speed flight (< 3 m/s), each decoupled degree of freedom ($p_x, p_y, p_z, \psi$) around the internal A3 velocity loop is modeled as a discrete-time LTI system with constant additive input disturbance $d$:

$$
x_{k+1} = A_d x_k + B_d (u_k + d), \qquad y_k = C_d x_k
$$

In the thesis control design, the continuous-time design matrices per DoF are $A = \begin{bmatrix} 0 & 1 \\ 0 & -1.5 \end{bmatrix}$, $B = \begin{bmatrix} 0 \\ 1.5 \end{bmatrix}$, $C = \begin{bmatrix} 1 & 0 \end{bmatrix}$, discretized at sampling period $h = 0.02\ \text{s}$ (50 Hz).

#### 1. Integral Action & Delta-System Transformation

To reject constant wind gusts without knowing the steady-state equilibrium $(x_{ss}, u_{ss})$, an error integrator $\mu_{k+1} = \mu_k + h(y_{ss} - y_k)$ is appended and transformed into incremental **delta variables**:

$$
\tilde{x}_k = x_k - x_{k-1}, \qquad \tilde{\mu}_k = \mu_k - \mu_{k-1} = h(y_{ss} - y_{k-1}), \qquad \tilde{u}_k = u_k - u_{k-1}
$$

which eliminates the unknown constant terms $d$ and $y_{ss}$ cleanly:

$$
\begin{bmatrix} \tilde{x}_{k+1} \\ \tilde{\mu}_{k+1} \end{bmatrix}
=
\begin{bmatrix} A_d & 0 \\ -h C_d & 1 \end{bmatrix}
\begin{bmatrix} \tilde{x}_k \\ \tilde{\mu}_k \end{bmatrix}
+
\begin{bmatrix} B_d \\ 0 \end{bmatrix} \tilde{u}_k
$$

#### 2. Internal Reference Generator (Hypotrochoid Mission)

The smooth ($C^2$) hypotrochoid trajectory is synthesized via Laplace transform and Zero-Order Hold (ZOH) discretization as an autonomous exosystem:

$$
m_{k+1} = A_m m_k, \qquad y_k^m = C_m m_k, \qquad m_0 = B_m
$$

where:

$$
x(t) = (c_1 - c_2)\cos(c_3 t) + c_4 \cos\!\left(\frac{c_1 - c_2}{c_2} c_3 t\right) + y_{ss}, \qquad
y(t) = (c_1 - c_2)\sin(c_3 t) - c_4 \sin\!\left(\frac{c_1 - c_2}{c_2} c_3 t\right) + y_{ss}
$$

with $c_1 = 5$, $c_2 = 3$, $c_3 = 0.1571$, $c_4 = 5$, and $y_{ss} = 2$.

#### 3. Augmented System, Discounted ARE & Control Law

Stacking the delta state, integral increment, and reference state into $z_k = [\tilde{x}_k^T,\ \tilde{\mu}_k^T,\ m_k^T]^T$ yields:

$$
z_{k+1} = A_a z_k + B_a \tilde{u}_k, \qquad
A_a = \begin{bmatrix} A_d & 0 & 0 \\ -h C_d & 1 & 0 \\ 0 & 0 & A_m \end{bmatrix}, \quad
B_a = \begin{bmatrix} B_d \\ 0 \\ 0 \end{bmatrix}, \quad
C_a = \begin{bmatrix} C_d & -\tfrac{1}{h} & -C_m \end{bmatrix}
$$

With error weight $Q = C_a^T Q_e C_a$ and forgetting/discount factor $\gamma_h \in (0, 1)$ chosen so that $\sqrt{\gamma_h} A_m$ is Schur, the optimal feedback gain solves the discounted Algebraic Riccati Equation (ARE):

$$
P = Q + \gamma_h A_a^T P A_a - \gamma_h^2 A_a^T P B_a \left(R + \gamma_h B_a^T P B_a\right)^{-1} B_a^T P A_a
$$

$$
\bar{K}^* = \gamma_h \left(R + \gamma_h B_a^T P B_a\right)^{-1} B_a^T P A_a = \begin{bmatrix} \bar{K}_x^* & \bar{K}_i^* & \bar{K}_m^* \end{bmatrix}
$$

$$
\tilde{u}_k^* = -\bar{K}^* z_k, \qquad u_k = u_{k-1} + \tilde{u}_k^*
$$

#### 4. Simulation-Based Optimization (`fmincon`)

Rather than tuning $(Q_e, R, \gamma)$ heuristically, the controller is tuned inside a closed-loop nonlinear simulation using MATLAB's Interior-Point solver:

$$
\min_{Q_e,\, R,\, \gamma} \; J(Q_e, R, \gamma) = \sum_{t=0}^{T_{\text{sim}}} \|e(t)\|_2^2 + \phi(u), \qquad
\phi(u) = \begin{cases} \rho\,(\max|u| - \kappa)^2, & \max|u| > \kappa \\ 0, & \text{otherwise} \end{cases}
$$

subject to $Q_e > 0$, $R > 0$, and $0 < \gamma < 1$.

---

## Results

### 1. Gain Optimization Summary

Running `fmincon` (Interior-Point, 12 parallel workers, $T_{\text{sim}} = 120\ \text{s}$, $h = 0.02\ \text{s}$) converged in **15 major iterations (85 objective evaluations, ~10 min)**:

| Parameter | Initial Guess | Optimized Value |
| :--- | :---: | :---: |
| $Q_e$ (tracking error weight) | $1.0 \times 10^{-4}$ | **$1.0 \times 10^{-4}$** |
| $R$ (control effort weight) | $1.0000$ | **$0.4892$** |
| $\gamma$ (discount factor) | $0.5^{0.02} \approx 0.9862$ | **$0.9900$** |
| Cost $J(\theta)$ | $1.630 \times 10^3$ | **$9.292 \times 10^2$** (-43%) |
| Optimality norm | — | **$6.741 \times 10^{-3}$** |

<p align="center">
  <img src="assets/overview/optimization_loop.png" width="520" alt="Simulation-based optimization loop"/>
  <br/>
  <em>Closed-loop simulation-based tuning architecture coupling MATLAB <code>fmincon</code> with the nonlinear hexarotor simulator.</em>
</p>

---

### 2. Nonlinear Simulation (Nominal, Anemometer Wind & Wind Step)

| Scenario | Disturbance Profile | Tracking Behavior |
| :--- | :--- | :--- |
| **Case 1 — Nominal** | No wind / no torque disturbance | Linear and nonlinear responses closely match; smooth velocities and near-zero steady-state error |
| **Case 2 — Realistic Wind** | Measured anemometer data + synthetic gusts + rotor torque asymmetry | Minor bounded oscillations; stable 4-DOF tracking across the full 120 s mission |
| **Case 3 — Wind Step** | Abrupt step gust across $x, y, z$ | Transient spike absorbed and damped back to zero steady-state error via integral action |

<p align="center">
  <img src="assets/simulation/case3_pos_nonlinear.png" width="48%" alt="Case 3 Position Tracking"/>
  <img src="assets/simulation/case3_err_nonlinear.png" width="48%" alt="Case 3 Tracking Error"/>
</p>
<p align="center">
  <em>Case 3 (abrupt wind step on the full nonlinear hexarotor model): position tracking (left) and tracking error convergence (right) across x, y, z, and yaw.</em>
</p>

---

### 3. Hardware-in-the-Loop (HIL) & Outdoor Field Validation

Experiments were conducted at **Grêmio da COPPE/UFRJ** using a **DJI Matrice 600 Pro** running the exact 50 Hz `LQTI_control_node` in three progressive safety stages: (1) DJI Assistant 2 HIL, (2) nominal outdoor flight, and (3) tethered outdoor stress test with manual rope pulls simulating abrupt external forces.

<p align="center">
  <img src="assets/field/m600_tethered_flight.jpg" width="45%" alt="DJI M600 Pro tethered field test at COPPE/UFRJ"/>
  <img src="assets/field/hil_simulation.png" width="49%" alt="DJI Assistant 2 HIL simulation"/>
</p>
<p align="center">
  <em>Left: DJI M600 Pro executing the autonomous hypotrochoid trajectory under tethered pull disturbance at COPPE/UFRJ. Right: Pre-flight HIL validation in DJI Assistant 2.</em>
</p>

> **Field Flight Video:** Raw high-resolution DJI flight videos (`~520 MB`–`3.5 GB`) are excluded from git; upload a compressed highlight clip to GitHub Releases or YouTube and link it here.

| Nominal Flight (Case 2) | Tethered Disturbance Flight (Case 3) |
| :---: | :---: |
| <img src="assets/field/nominal_xy_trajectory.png" width="100%" alt="Nominal XY Trajectory"/> | <img src="assets/field/disturbed_xy_trajectory.png" width="100%" alt="Disturbed XY Trajectory"/> |
| <img src="assets/field/nominal_error.png" width="100%" alt="Nominal Error"/> | <img src="assets/field/disturbed_error.png" width="100%" alt="Disturbed Error"/> |
| Tracking error stays mostly within **±0.5 m** on both axes | Transient pull peaks exceed **1.0 m** (~1.7 m peak in Y) before recovering without divergence |

Control velocity commands remain smooth and well within safe bounds (`|u| ≤ 2 m/s`) even during strong rope-pull transients (see [`assets/field/nominal_control.png`](assets/field/nominal_control.png) and [`assets/field/disturbed_control.png`](assets/field/disturbed_control.png)).

---

### 4. RGB Vegetation Index Comparison: vNDVI vs. NDVI<sub>Arai</sub>

Two RGB-only vegetation indices were implemented and compared without requiring a multispectral sensor:

$$
\text{vNDVI} = 0.5268 \cdot R^{-0.1294} \cdot G^{0.3389} \cdot B^{-0.3118} \quad (\text{clipped to } [0, 1])
$$

$$
\text{NIR}_{\text{est}} = \frac{360.6 - G}{1.1941}, \qquad
\text{NDVI}_{\text{Arai}} = \frac{\text{NIR}_{\text{est}} - R}{\text{NIR}_{\text{est}} + R}
$$

In the literature (Costa et al., 2020), **vNDVI** achieves a **6.89% mean absolute percentage error (MAPE)** relative to traditional multispectral NDVI. On our real imagery from **Fazenda IP Fittipaldi** and the COPPE/UFRJ field flight:

<p align="center">
  <img src="assets/vndvi/vineyard_rows_young_comparison.png" width="100%" alt="Young vineyard rows comparison"/>
  <em>Fazenda IP Fittipaldi — young vineyard rows: original RGB (left), vNDVI (center), NDVI<sub>Arai</sub> (right).</em>
</p>

<p align="center">
  <img src="assets/vndvi/vineyard_road_comparison.png" width="100%" alt="Mature vineyard and dirt road comparison"/>
  <em>Fazenda IP Fittipaldi — mature vineyard canopy vs. bare dirt road &amp; tractor: vNDVI sharply isolates non-vegetated soil.</em>
</p>

<p align="center">
  <img src="assets/vndvi/field_test_grass_comparison.png" width="100%" alt="Field test grass comparison"/>
  <em>COPPE/UFRJ field-test flight — grass vigor map extracted during autonomous LQT-I flight.</em>
</p>

| Criterion | vNDVI (Costa et al., 2020) | NDVI<sub>Arai</sub> (Arai et al., 2016) |
| :--- | :--- | :--- |
| **Shaded soil discrimination** | Accurately marks shadowed bare ground near low/zero values | Overestimates vegetation density inside shadows |
| **Soil–canopy boundary contrast** | Crisp separation between vineyard rows, roads, and bare patches | More compressed mid-range contrast |
| **Uniform canopy** | Consistent vigor mapping | Consistent vigor mapping |
| **Primary limitation** | Unbounded power law near $R, B \to 0$ (handled by clipping &amp; `eps` clamping) | Sensitive to illumination changes and min-max scaling |

---

## Technical Challenges

1. **Non-linear tuning under actuator constraints:** Heuristic LQR/LQT weighting failed to keep velocity commands within the low-speed assumption where the decoupled first-order model holds. Solved by wrapping the full nonlinear hexarotor simulation inside MATLAB `fmincon` (Interior-Point) with a quadratic saturation penalty and parallel workers (`UseParallel=true`).
2. **Eliminating unknown steady-state offsets for integral action:** Standard augmented LQT with integral action retains constant disturbance $d$ and offset $y_{ss}$ terms, breaking the homogeneous LQR structure. Solved via the **delta-system formulation** ($\tilde{x}_k = x_k - x_{k-1}$, $\tilde{\mu}_k = h(y_{ss} - y_{k-1})$, $\tilde{u}_k = u_k - u_{k-1}$), directly mirrored line-for-line in [`LQTI_control_node.cpp`](ros_ws/src/rl_control/src/LQTI_control_node.cpp).
3. **Deploying ROS Noetic + DJI Onboard SDK without RTK:** The `dji_sdk_node` crashed at startup with an invalid publisher assertion when flying without an RTK module. Diagnosed and patched `dji_sdk_node_publisher.cpp` inside the Docker workflow, and documented serial device mapping (`/dev/ttyUSB0`, `dialout` group) and X11 permissions.
4. **Safe sim-to-real testing of a 10.5 kg hexarotor:** Validated the exact C++ control stack progressively: MATLAB nonlinear sim → DJI Assistant 2 HIL (props off) → nominal outdoor flight → tethered pull-disturbance stress test while logging synchronized `rosbag` telemetry.
5. **Numerical instability in RGB power-law vNDVI:** The original Colab notebook triggered `RuntimeWarning: divide by zero encountered in power` on dark pixels where $R = 0$ or $B = 0$. Refactored into [`vndvi_pipeline/compute_vndvi.py`](vndvi_pipeline/compute_vndvi.py) with epsilon clamping and safe division masking.

---

## What I Learned

- **Control theory meets embedded reality:** Translating a clean Riccati derivation into a 50 Hz C++/Eigen ROS node exposed subtle details—initial tick guarding (`flag_second_time`), coordinate frame conventions (`ground_ENU`), unit consistency, and synchronized bag timestamping (`rosview2.m` interpolation).
- **The value of staged validation (HIL before props-on):** Catching topic mismatches, frame issues, and SDK crashes in HIL saved both flight time and a very expensive airframe.
- **Optimization turns guesswork into trade-offs:** Seeing $R^* \gg Q_e^*$ emerge automatically from `fmincon` clarified *why* conservative velocity gains produce smoother, safer aerial imagery compared to aggressive tracking.
- **RGB-based sensing has real operational trade-offs:** vNDVI is a practical low-cost proxy for vigor mapping, but shadows, white balance, and lack of radiometric calibration demand careful post-processing and domain validation.
- **Reproducibility matters as much as math:** Packaging ROS + DJI SDK in Docker, stripping secrets from docs, and separating raw field data from source code are essential engineering habits when sharing robotics work publicly.

---

## What I'd do differently

- **Extend LQT-I to full 4-DOF flight validation:** The MATLAB simulation validates $(x, y, z, \psi)$, while the outdoor ROS node currently commands $(u_x, u_y)$ at fixed altitude/yaw. Next step would be activating closed-loop $z$ and $\psi$ control and integrating the onboard camera trigger directly with ROS timestamps.
- **Unify the saturation constraint & config source of truth:** Align `costFunction.m` (`umax > 3` m/s) with the thesis write-up ($\kappa = 5$), and add a script that exports MATLAB-computed `Am, Cm, Ad, Bd, Kx, Ky` directly into `Parameters.yaml` to eliminate manual copy-paste errors.
- **Add automated quantitative evaluation:** Write a Python `rosbags` analysis script (no MATLAB license required) to compute per-axis RMSE, MAE, settling time, and control effort across every flight bag, plus a synthetic ground-truth benchmark for vNDVI.
- **Georeferenced orthomosaics & time-series tracking:** Combine flight pose/GPS logs (or DJI `.SRT` telemetry) with photogrammetry stitching to produce georeferenced multi-date vigor maps for Fazenda IP Fittipaldi.
- **Tighten Docker device security & CI:** Replace broad `-v /dev:/dev --device-cgroup-rule='c *:* rmw'` permissions with targeted `udev` rules for the FTDI adapter, and add GitHub Actions linting (`flake8`/`pytest` for Python, `catkin_make` check where feasible).
- **Explore online RL / wind estimation:** Finish validating the included `RL_LQTI_control_node.cpp` under real wind disturbances and couple it with anemometer-free wind estimation.

---

## How to run

### 1. vNDVI Pipeline (Python — runs standalone anywhere)

```bash
cd vndvi_pipeline
pip install -r requirements.txt
python compute_vndvi.py path/to/aerial_image.png -o outputs --individual
```

### 2. MATLAB Nonlinear Simulation & Gain Tuning

Requires MATLAB (with Optimization Toolbox + Parallel Computing Toolbox for `OPT.m`):

```matlab
cd control/matlab_simulation
% 1. Nominal / wind simulation (edit FLAG_OPT=0 and FLAG_wind in Simula.m):
Simula; PLOT2;

% 2. Optimal gain tuning via fmincon (ensure FLAG_OPT=1 in Simula.m):
OPT;
```

To inspect real outdoor flight telemetry (requires MATLAB Robotics/ROS Toolbox and local `.bag` files in `field_experiments/rosbags/`):

```matlab
cd field_experiments/analysis
rosview2
```

### 3. ROS Noetic + Docker (DJI M600 Pro Control Stack)

```bash
cd ros_ws/docker
docker build -t m600-lqti-ros .
```

Run the container (configure your own DJI `app_id` and `enc_key` in `sdk.launch` as described in [`ros_ws/docker/docs/docker_m600pro.md`](ros_ws/docker/docs/docker_m600pro.md)):

```bash
docker run -it --name m600-ctrl --user ros --network=host --ipc=host \
  -v ~/volumes:/container_volume \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw --env=DISPLAY \
  -v /dev:/dev --device-cgroup-rule='c *:* rmw' \
  m600-lqti-ros
```

Copy `ros_ws/src/rl_control` into `~/dji_ws/src/`, build with `catkin_make`, and launch:

```bash
source ~/dji_ws/devel/setup.bash
roslaunch dji_sdk sdk.launch          # terminal 1 (requires DJI A3 or HIL)
roslaunch rl_control lqti_a3.launch   # terminal 2 (starts 50 Hz LQT-I + rosbag)
```

---

## Citation & References

- **L. R. Proença**, *LQT Control Applied to Drones for NDVI Monitoring in Agricultural Crops* (*Controle LQT Aplicado a Drones para Monitoramento NDVI em Culturas Agrícolas*), B.Sc. Thesis, Escola Politécnica, UFRJ, 2025. [[PDF — UFRJ Repository]](http://www.repositorio.poli.ufrj.br/monografias/projpoli10049599.pdf)
- **L. Costa et al.** (2020), *A new visible band index (vNDVI) for estimating NDVI values on RGB images utilizing genetic algorithms*, Computers and Electronics in Agriculture.
- **K. Arai et al.** (2016), *Method for NIR reflectance estimation with visible camera data*.
- **A. Resende et al.** (2025), *RL-based LQT-I tracking control for UAVs under constant disturbances* (thesis reference).
