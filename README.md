# Simulation-Based Design of Humanoid Robots (`HumanoidRobot_GSC2026`)

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![MATLAB](https://img.shields.io/badge/MATLAB-R2026b-orange.svg)](run_project.m)
[![Simscape Multibody](https://img.shields.io/badge/Simscape-Multibody%206--24%20DOF-0076A8.svg)](src/build_humanoid_models.m)
[![Tests](https://img.shields.io/badge/Tests-15%2F15%20Passing-brightgreen.svg)](tests/run_tests.m)
[![Project 170](https://img.shields.io/badge/MathWorks%20Challenge-Project%20%23170-red.svg)](docs/PROJECT_REPORT.md)

**MathWorks Global Student Challenge 2026 — Project #170 (Robotics)**  
**Author**: Sayandeep Dutta (`ra2411003050180@ist.srmtrichy.edu.in`), Department of Computer Science and Engineering, SRM Institute of Science and Technology  
**Repository**: [github.com/redhatsam09/Humanoid-matlab](https://github.com/redhatsam09/Humanoid-matlab) | **License**: [MIT](LICENSE)

---

![Project Overview](results/visual_results/01_project_overview.png)

## 3D Simulation Demo (GIF & 1080p MP4)

Click the preview below to open [`04_humanoid_3d_simulation.mp4`](results/visual_results/04_humanoid_3d_simulation.mp4) (`1920x1080`, `17.07 s`, `15 fps`):

[![3D Humanoid Simulation Demo](results/visual_results/04_humanoid_3d_simulation.gif)](results/visual_results/04_humanoid_3d_simulation.mp4)

Simulated 20-DOF coupled rigid-body scenes:
1. **WalkCycle with 180 N Lateral Push** (`VSA_Compliant`, `AdaptiveOscillator`)
2. **Vertical Jump** (`VSA_Compliant`, `0.332 m` apex height)
3. **Baseball Bat Strike** (`0.083 m` bat-ball intercept via arm/waist Jacobian)
4. **Dual-Robot I-Beam Carry** (`SEA_Compliant`, `IBeamConstruction`)

![3D Simulation Keyframes](results/visual_results/03_3d_simulation_keyframes.png)

---

## Background & Scope

The baseline 6-DOF sagittal walker in [`reference_example/`](reference_example/) is limited to ideal torque actuation, fixed `1.54 m` / `70 kg` sizing, flat ground, and forward walking without lateral roll or yaw control. This repository extends it in four areas:

1. **Degrees of Freedom**: Adds hip/ankle roll (`10-DOF`), hip/ankle yaw (`12-DOF`), compliant toes, waist, and 3-DOF arms (`6–24` DOFs in MATLAB; `10/12/18/20` DOFs in `.slx`).
2. **Physical Actuators**: Models `Ideal`, `DC_Motor` (back-EMF and current limits), `SEA_Compliant`, `VSA_Compliant`, `Hydraulic` (valve/bulk-modulus), and `Pneumatic_McKibben` dynamics.
3. **Froude Scaling & Co-Design**: Scales geometry, inertia, contact, sensors, and gains by geometric scale $s$ in [`RobotConfig.m`](src/+humanoid/RobotConfig.m) and optimizes parameters in [`optimizeGains.m`](src/+humanoid/optimizeGains.m).
4. **Tasks & Multi-Robot Coordination**: Supports Stateflow braking/crouching/recovery, jumping, reaching, baseball swing, leaning, uneven terrain, and dual-robot manipulation.

| Baseline 6-DOF CAD (`reference_example/`) | Benchmark Summary (`HumanoidRobot_GSC2026`) |
| :---: | :---: |
| ![Baseline 6-DOF Simscape Robot](reference_example/sm_humanoid_robot.PNG) | ![Benchmark Results Dashboard](results/visual_results/02_key_results_dashboard.png) |

---

## System Architecture

### Modeling, Control & Verification Pipeline

```mermaid
flowchart LR
    A["RobotConfig.m - Sizing and DOFs"] --> B["synthesizeControllers.m - LQR and CPG"]
    A --> C["build_humanoid_models.m - SLX Models"]
    B --> D["Control Layer - LQR, CPG, RL"]
    D --> E["Actuators - Ideal, DC, SEA, VSA, Fluid"]
    E --> F["Simulators - LIPM, Articulated, Simscape"]
    C --> F
    F --> G["computeMetrics.m - CoT and ZMP"]
    G --> H["optimizeGains.m - Co-Design"]
```

### Nested Feedback & Actuation Loop

```mermaid
flowchart TD
    T["Stateflow Supervisor - Walk, Stop, Crouch, Recover"] --> P["Rhythm and Policy - Adaptive CPG and 10-DOF RL"]
    P --> I["Inner Balance Loop - Schur LQR and Reflex"]
    I --> ACT["Actuator Dynamics - DC, SEA, VSA, Hydraulic, Pneumatic"]
    ACT --> DYN["Plant Dynamics - LIPM, 20-DOF RBD, Simscape"]
    DYN --> SEN["Sensor Pipeline - IMU Bias, Delay, Vision"]
    SEN --> I
    SEN --> P
    SEN --> T
```

### Stateflow Locomotion Supervisor

```mermaid
stateDiagram-v2
    [*] --> WALK : Initialize nominal gait
    WALK --> STOPPING : t >= tStop
    STOPPING --> CROUCH : t >= tCrouch
    CROUCH --> RECOVER : t >= tRecover
    RECOVER --> WALK : Speed restored
```

---

## Benchmark Results

### Directional Push Margin & Actuator Electrical CoT

```mermaid
xychart-beta
    title "12-DOF Critical Push-Over Force vs Azimuth in deg"
    x-axis ["0", "45", "90", "135", "180", "225", "270", "315"]
    y-axis "Critical Force in N" 0 --> 850
    bar [537.5, 737.5, 787.5, 737.5, 575.0, 737.5, 787.5, 737.5]
```

```mermaid
xychart-beta
    title "6-Actuator Electrical CoT at 0 N Nominal Walk"
    x-axis ["Ideal", "DC Motor", "SEA", "VSA", "Hydraulic", "Pneumatic"]
    y-axis "Electrical CoT" 0 --> 10
    bar [0.725, 0.479, 0.887, 0.763, 5.363, 8.957]
```

Under a `250 N` lateral push, `Ideal` (`0.740`), `SEA_Compliant` (`0.871`), `VSA_Compliant` (`0.780`), `Hydraulic` (`5.458`), and `Pneumatic_McKibben` (`9.645`) complete `15.00 s`, whereas `DC_Motor` falls at `7.62 s` (`0.516`). At `350 N`, `VSA_Compliant` reduces electrical CoT by `12.8%` vs. `SEA_Compliant` (`0.798` vs. `0.915`).

### Summary Table

Full experiment tables and Simscape Multibody logs are in [`docs/PROJECT_REPORT.md`](docs/PROJECT_REPORT.md), generated from [`results/experiment_summary_reduced.json`](results/experiment_summary_reduced.json) (`38.29 s`), [`results/experiment_summary_phase2.json`](results/experiment_summary_phase2.json) (`44.06 s`), and [`results/experiment_summary_simulink.json`](results/experiment_summary_simulink.json) (`2714.50 s`).

| Study | Key Outcome | Source |
| :--- | :--- | :--- |
| **Push Recovery (`6` vs `10` vs `12` DOF)** | Lateral critical push rises `0 -> 600 N` (`200 -> 300 N` in Simscape); `12-DOF` polar envelope `537.5–787.5 N` and survives `15–45 Nm` yaw impulses | [`run_experiments.m`](src/run_experiments.m), [`run_phase2_experiments.m`](src/run_phase2_experiments.m) |
| **Control & 10-DOF RL** | `RL_Policy` (`31->128->64->10` DAgger+ARS) passes `5/5` seeds (`Noisy` & `+150 N` push, `20.00 s`); `AdaptiveOscillator` completes `15.00 s` (`mCoT = 0.302`) | [`synthesizeControllers.m`](src/+humanoid/synthesizeControllers.m), [`trainRlPolicy.m`](src/+humanoid/trainRlPolicy.m) |
| **Froude Scaling (`s = 0.50..1.50`)** | Normalized time `19.98–20.00`, Froude speed `1.012–1.102`, peak torque scales as $s^4$ | [`RobotConfig.m`](src/+humanoid/RobotConfig.m) |
| **Morphology Co-Design** | `multistart` (`s = 1.320`, `footRel = 0.760`, `gear = 63.4`, `K_sea = 1341.7 Nm/rad`) cuts `elecCoT` by `44.6%` (`0.897 -> 0.497`) and `rmsRoll` by `55.1%` | [`optimizeGains.m`](src/+humanoid/optimizeGains.m) |
| **20-DOF Whole-Body & Dual-Robot** | `Jump` (`0.288 / 0.332 m`), `Reach` (`1.16e-4 / 1.58e-3 m`), `Baseball` (`0.0803 / 0.0834 m`), `WalkCycle` (`5.31 m`), `Leaning` (`2.59 / 2.55 deg`), `IBeamConstruction` & `HealthcareAssist` all complete with `0` falls in `reduced` and `articulated` RBD | [`simulateWholeBodyTask.m`](src/+humanoid/simulateWholeBodyTask.m), [`simulateDualRobot.m`](src/+humanoid/simulateDualRobot.m) |
| **Verification** | `15/15` tests pass in [`tests/run_tests.m`](tests/run_tests.m) with `0` `checkcode` warnings across all `16` `.m` files | [`tests/run_tests.m`](tests/run_tests.m) |

Additional experiment plots: [`summary_reduced.png`](results/summary_reduced.png), [`summary_phase2.png`](results/summary_phase2.png), [`summary_simulink.png`](results/summary_simulink.png).

---

## Quick Start

Run tests, reduced-order benchmarks, and figure generation from MATLAB at the repository root via [`run_project.m`](run_project.m):

```matlab
summary = run_project();
```

In a licensed MATLAB + Simulink + Simscape Multibody session, rebuild `models/*.slx` and run the Simscape suite:

```matlab
summary = run_project('RebuildSimulink', true, 'RunSimulinkSuite', true);
```

Run only the verification suite (`15` tests + `checkcode`) or regenerate figures:

```matlab
addpath('tests'); results = run_tests('runExperiments', false);
addpath('src');   generate_visual_results();
```

---

## Froude Scaling Laws (`RobotConfig.m`)

Under constant gravity ($g = 9.81\,\mathrm{m/s^2}$) and geometric scale $s$:

| Quantity | Scaling | Default ($s = 1.0$) |
| :--- | :---: | :--- |
| Lengths, CoM height $z_c$, crouch depth | $\propto s$ | $H_0 = 1.54\,\mathrm{m}$, $z_c = 0.92\,\mathrm{m}$ |
| Time, gait period, fluid lags | $\propto \sqrt{s}$ | $T_{\text{gait}} = 1.3537\,\mathrm{s}$ |
| Velocities (noise/bias $\propto s^{-0.5}$) | $\propto \sqrt{s}$ | $v_{\text{nom}} = 0.95\,\mathrm{m/s}$ |
| Mass, push forces, pneumatic max force | $\propto s^3$ | $M = 70.0\,\mathrm{kg}$ |
| Torques, joint/SEA/VSA/toe stiffness | $\propto s^4$ | $K_{\text{hip/knee/ank}} = 80\,\mathrm{Nm/rad}$ |
| Joint and actuator damping | $\propto s^{4.5}$ | $B_p = 1.0\,\mathrm{Nms/rad}$, $B_{\text{roll}} = 2.0\,\mathrm{Nms/rad}$ |
| Link and rotor inertias | $\propto s^5$ | $I_{\text{pitch}} = 0.25 M z_c^2$ |

---

## Repository Structure

```text
HumanoidRobot_GSC2026/
├── LICENSE                                  # MIT license
├── run_project.m                            # Main entry point (tests, benchmarks, figures)
├── README.md                                # Project summary, diagrams, and quick start
├── docs/
│   └── PROJECT_REPORT.md                    # Complete benchmark tables and engineering report
├── models/
│   ├── humanoid_gsc_lib.slx                 # Froude-scaled Simscape Multibody library
│   ├── humanoid_gsc_sim.slx                 # Simulink/Stateflow/Actuator testbench
│   ├── rl_actor_weights.mat                 # 6-DOF DDPG actor weights (31->400->300->6)
│   └── rl_actor_10dof_weights.mat           # 10-DOF DAgger+ARS actor weights (31->128->64->10)
├── reference_example/                       # Baseline 6-DOF MathWorks walker & CAD (.stp)
├── results/
│   ├── experiment_results_{reduced,phase2,simulink}.mat
│   ├── experiment_summary_{reduced,phase2,simulink}.json
│   ├── summary_{reduced,phase2,simulink}.png
│   └── visual_results/
│       ├── 01_project_overview.png          # System overview, block diagram & Froude plot
│       ├── 02_key_results_dashboard.png     # 4-panel benchmark figure
│       ├── 03_3d_simulation_keyframes.png   # 3D articulated task keyframes
│       ├── 04_humanoid_3d_simulation.gif    # Animated preview (800x450)
│       └── 04_humanoid_3d_simulation.mp4    # 1080p H.264 video (17.07 s, 15 fps)
├── src/
│   ├── build_humanoid_models.m              # Programmatic Simscape/Simulink model builder
│   ├── run_experiments.m                    # Phase 1 benchmark runner ('reduced' / 'simulink')
│   ├── run_phase2_experiments.m             # Phase 2/3 benchmark runner
│   ├── generate_visual_results.m            # Summary plots, 3D keyframes & video generator
│   └── +humanoid/
│       ├── RobotConfig.m                    # Froude configuration (DOFs, actuators, sensors, tasks)
│       ├── synthesizeControllers.m          # Schur CARE LQR, upper-body, VSA & fluid gains
│       ├── computeMetrics.m                 # CoT, ZMP margin, attitude RMS, task & dual metrics
│       ├── optimizeGains.m                  # Multi-start gain & morphology optimization
│       ├── simulateReducedOrder.m           # 3D LIPM + flywheel + 6..16-DOF legs + 6 actuators
│       ├── adaptiveCpgStep.m                # Hopf/Matsuoka CPG with touchdown reset & roll reflex
│       ├── trainRlPolicy.m                  # Multi-seed DAgger + ARS 10-DOF RL trainer
│       ├── simulateWholeBodyTask.m          # 20-DOF whole-body tasks
│       ├── simulateDualRobot.m              # Coupled dual-robot tasks
│       └── articulatedDynamics.m            # Coupled 20-DOF Lagrangian rigid-body dynamics
└── tests/
    └── run_tests.m                          # 15-test verification suite + checkcode check
```

---

## Tools & Generative AI Usage

- **MATLAB, Simulink & Simscape Multibody**: [`build_humanoid_models.m`](src/build_humanoid_models.m) constructs [`humanoid_gsc_lib.slx`](models/humanoid_gsc_lib.slx) and [`humanoid_gsc_sim.slx`](models/humanoid_gsc_sim.slx) using `.stp` CAD inertias, 3D GRF contact sensing, external `[Fx; Fy; Tz]` disturbances, Stateflow task logic, and 6-mode `ActuatorModel` blocks; pure-MATLAB solvers under [`src/+humanoid/`](src/+humanoid/) handle reduced-order, 20-DOF Lagrangian, RL, and optimization studies.
- **Generative AI**: Gemini CLI / Antigravity coding agents were used under human review to draft Froude scaling code, the Schur CARE solver, fluid/compliance ODEs, 20-DOF Lagrangian dynamics, the 10-DOF DAgger+ARS trainer, and the 15-test suite, with all outputs verified against live MATLAB and Simulink runs.
