# Simulation-Based Design of Humanoid Robots (`HumanoidRobot_GSC2026`)

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![MATLAB](https://img.shields.io/badge/MATLAB-R2026b-orange.svg)](run_project.m)
[![Simscape Multibody](https://img.shields.io/badge/Simscape-Multibody%206--24%20DOF-0076A8.svg)](src/build_humanoid_models.m)
[![Tests](https://img.shields.io/badge/Verification-15%2F15%20Tests%20Passing-brightgreen.svg)](tests/run_tests.m)
[![Project 170](https://img.shields.io/badge/MathWorks%20Challenge-Project%20%23170-red.svg)](docs/PROJECT_REPORT.md)

**MathWorks Excellence in Innovation / Global Student Challenge 2026 — Project #170 (Robotics)**  
**Author**: Sayandeep Dutta (`ra2411003050180@ist.srmtrichy.edu.in`) — Department of Computer Science and Engineering, SRM Institute of Science and Technology, India  
**Repository**: [github.com/redhatsam09/Humanoid-matlab](https://github.com/redhatsam09/Humanoid-matlab) | **License**: [MIT License](LICENSE)

---

![Project Overview](results/visual_results/01_project_overview.png)

## 3D Coupled Articulated Simulation Demo (GIF & 1080p MP4 Video)

> **Click the animation below to open/download the full 1080p H.264 MP4 video** ([`04_humanoid_3d_simulation.mp4`](results/visual_results/04_humanoid_3d_simulation.mp4), `1920×1080`, `17.07 s`, `15 fps`) showcasing four coupled 20-DOF articulated rigid-body simulations:
> 1. **WalkCycle + 180 N Lateral Push Recovery** (`VSA_Compliant` + `AdaptiveOscillator`)
> 2. **Explosive VSA Jump** (`0.332 m` apex height, takeoff, flight, and compliant landing)
> 3. **Whole-Body Baseball Strike** (`0.083 m` bat-ball intercept via arm/waist Jacobian)
> 4. **Dual-Robot Cooperative I-Beam Lift & Carry** (`SEA_Compliant`, `IBeamConstruction`)

[![3D Coupled Articulated Humanoid Simulation Demo](results/visual_results/04_humanoid_3d_simulation.gif)](results/visual_results/04_humanoid_3d_simulation.mp4)

🎥 **Direct Video File**: [`results/visual_results/04_humanoid_3d_simulation.mp4`](results/visual_results/04_humanoid_3d_simulation.mp4)

![3D Coupled Articulated Simulation Keyframes](results/visual_results/03_3d_simulation_keyframes.png)

---

## Problem Statement & Motivation

General-purpose humanoid robots are poised to assist across healthcare, assistive living, construction, and manufacturing, yet rapid design iteration and robust whole-body control remain challenging. Baseline humanoid templates (such as the 6-DOF sagittal Simscape Multibody walker in [`reference_example/`](reference_example/)) face four core bottlenecks:

1. **Lateral, Yaw & Toe Fragility**: Locked hip/ankle roll, hip/ankle yaw, and toe DOFs prevent rejection of lateral or rotational impulses, active steering, and agile push-off.
2. **Idealized Actuation**: Ideal torque sources ignore geared DC motor back-EMF and voltage/current limits, mechanical compliance (`SEA` / `VSA`), hydraulic valve/bulk-modulus lag, and pneumatic McKibben muscle pressure dynamics.
3. **Hardcoded Robot Sizing**: Link geometry, inertia, and feedback gains are tied to a single `1.54 m`, `70 kg` morphology rather than parametrically scaled across sizes.
4. **Single-Behavior Scope**: Standard walking templates lack Stateflow braking/crouching/recovery, jumping, object reaching, dynamic ball interception, leaning, and multi-robot physical collaboration.

| Baseline 6-DOF Simscape CAD (`reference_example/`) | Extended 6-to-24-DOF Testbench (`HumanoidRobot_GSC2026`) |
| :---: | :---: |
| ![Baseline 6-DOF Simscape Multibody Robot](reference_example/sm_humanoid_robot.PNG) | ![Verified Key Results Dashboard](results/visual_results/02_key_results_dashboard.png) |
| *Fixed 6 sagittal DOFs, ideal torque actuation, flat ground, single `1.54 m` scale.* | *6–24 DOFs, 6 physical actuators, Schur LQR + Adaptive CPG + 10-DOF RL, morphology co-design & dual-robot tasks.* |

---

## System Architecture (Mermaid Diagrams)

### 1. End-to-End Modeling, Control & Verification Pipeline

```mermaid
flowchart LR
    A["RobotConfig.m<br/>Froude Sizing s^1..s^5<br/>6-24 DOFs, Sensors & Terrain"] --> B["synthesizeControllers.m<br/>Schur CARE LQR + Fluid<br/>VSA & Adaptive CPG"]
    A --> C["build_humanoid_models.m<br/>humanoid_gsc_lib.slx<br/>humanoid_gsc_sim.slx"]
    B --> D["Control & AI Layer<br/>Adaptive CPG / Schur LQR<br/>10-DOF RL DAgger+ARS"]
    D --> E["6 Physical Actuators<br/>Ideal | DC_Motor | SEA<br/>VSA | Hydraulic | McKibben"]
    E --> F["Physics Solvers<br/>Reduced 3D LIPM<br/>Articulated 20-DOF RBD<br/>Simscape Multibody"]
    C --> F
    F --> G["computeMetrics.m<br/>CoT, ZMP Margin, GRF<br/>Task & Dual Metrics"]
    G --> H["optimizeGains.m<br/>MultiStart Co-Design<br/>Tests & Visuals"]
```

### 2. Nested Balance, CPG, RL & Actuation Feedback Loop

```mermaid
flowchart TD
    T["Task & Stateflow Supervisor<br/>WALK → STOPPING → CROUCH → RECOVER<br/>Jump | Reach | Baseball | Leaning | DualRobot"] --> P["Rhythm & Policy Layer<br/>Adaptive Hopf/Matsuoka CPG<br/>10-DOF RL Actor 31-128-64-10"]
    P --> I["Inner Balance Loop<br/>Schur CARE LQR Sag/Lat/Yaw<br/>Capture-Point & Ankle/Toe Reflex"]
    I --> ACT["Actuator & Compliance Dynamics<br/>DC Back-EMF | SEA | VSA Scheduling<br/>Hydraulic Bulk Mod. | McKibben Pressure"]
    ACT --> DYN["Plant Dynamics<br/>Reduced LIPM+Flywheel<br/>Articulated M(q)qdd + C(q,qd)qd + g(q)<br/>Simscape Multibody 3D Contact"]
    DYN --> SEN["Sensor Pipeline<br/>IMU Bias, Quantization<br/>Discrete Delay & Noisy Vision"]
    SEN --> I
    SEN --> P
    SEN --> T
```

### 3. Stateflow Locomotion Task Supervisor (`stateDiagram-v2`)

```mermaid
stateDiagram-v2
    [*] --> WALK : Initialize nominal gait
    WALK --> STOPPING : t >= tStop, capture-point braking
    STOPPING --> CROUCH : t >= tCrouch, vertical dz = -crouchDepth
    CROUCH --> RECOVER : t >= tRecover, stand-up and re-accelerate
    RECOVER --> WALK : Nominal forward speed restored
```

---

## Project 170 Goal Coverage Matrix

| Category | Project 170 Goal | Implementation | Key Verified Outcome |
| :--- | :--- | :--- | :--- |
| **Modeling** | Extra DOFs (hip/ankle roll, hip/ankle yaw, toe, waist, 3-DOF arms) | [`RobotConfig.m`](src/+humanoid/RobotConfig.m), [`build_humanoid_models.m`](src/build_humanoid_models.m), [`simulateReducedOrder.m`](src/+humanoid/simulateReducedOrder.m) | `6–24` DOFs in MATLAB sims; `10/12/18/20` DOFs in `.slx`; critical push rises `0 -> 600 N` (`10-DOF`) |
| **Modeling** | Real actuators (`DC_Motor`, `SEA`, `VSA`, `Hydraulic`, `Pneumatic_McKibben`) | [`simulateReducedOrder.m`](src/+humanoid/simulateReducedOrder.m), [`build_humanoid_models.m`](src/build_humanoid_models.m) | All 6 actuator ODEs across reduced, whole-body, dual-robot, and `ActuatorModel` `.slx` blocks |
| **Modeling** | Automated MATLAB sizing & co-design | [`RobotConfig.m`](src/+humanoid/RobotConfig.m), [`optimizeGains.m`](src/+humanoid/optimizeGains.m) | Froude similarity (`s = 0.50..1.50`); `morphology_codesign` cuts `elecCoT` by `44.6%` |
| **Research** | Balance & minimum push-over force | [`run_experiments.m`](src/run_experiments.m), [`run_phase2_experiments.m`](src/run_phase2_experiments.m) | `12-DOF` polar envelope `537.5–787.5 N` (`0..315 deg`); survives `15–45 Nm` yaw impulses |
| **Research** | Specific & complex tasks (stop, crouch, jump, reach, lean, baseball, dual-robot) | [`simulateWholeBodyTask.m`](src/+humanoid/simulateWholeBodyTask.m), [`simulateDualRobot.m`](src/+humanoid/simulateDualRobot.m) | All 5 whole-body tasks & `IBeamConstruction` / `HealthcareAssist` pass in `reduced` & `articulated` RBD |
| **Research** | Nested feedback, adaptive CPG, feedforward & RL | [`synthesizeControllers.m`](src/+humanoid/synthesizeControllers.m), [`adaptiveCpgStep.m`](src/+humanoid/adaptiveCpgStep.m), [`trainRlPolicy.m`](src/+humanoid/trainRlPolicy.m) | Pure-MATLAB Schur CARE LQR (`< 1e-10` residual), `AdaptiveOscillator` (`15 s`), `5/5` seed `RL_Policy` |
| **Research** | Mechanical compliance effects (`SEA`/`VSA`/fluid) | [`run_experiments.m`](src/run_experiments.m), [`run_phase2_experiments.m`](src/run_phase2_experiments.m) | At `350 N`, `VSA_Compliant` cuts `elecCoT` by `12.8%` vs. `SEA_Compliant` (`0.798` vs `0.915`) |

---

## Froude Dynamic Similarity Scaling (`RobotConfig.m`)

All link geometry, inertia, contact mechanics, actuator limits, sensor noise, and controller gains scale automatically under constant gravity ($g = 9.81\,\mathrm{m/s^2}$) for geometric scale $s$:

| Quantity | Scaling Law | Default ($s = 1.0$) |
| :--- | :---: | :--- |
| Link lengths, CoM height $z_c$, crouch depth | $\propto s$ | $H_0 = 1.54\,\mathrm{m}$, $z_c = 0.92\,\mathrm{m}$ |
| Independent foot polygon multiplier | `footScaleRel` ($\times s$) | `footScale = 1.0` |
| Time, gait period, valve/pressure lags | $\propto \sqrt{s}$ | $T_{\text{gait}} = 1.3537\,\mathrm{s}$ |
| Velocities, IMU/joint rate noise & gyro bias | $\propto \sqrt{s}$ (noise/bias $\propto s^{-0.5}$) | $v_{\text{nom}} = 0.95\,\mathrm{m/s}$ |
| Mass, external push force, pneumatic max force | $\propto s^3$ | $M = 70.0\,\mathrm{kg}$ |
| Torques, joint/SEA/VSA/toe/passive stiffness | $\propto s^4$ | $K_{\text{hip/knee/ank}} = 80\,\mathrm{Nm/rad}$ |
| Link & rotor inertias | $\propto s^5$ | $I_{\text{pitch}} = 0.25 M z_c^2$ |
| Joint, SEA, VSA, hydraulic & pneumatic damping | $\propto s^{4.5}$ | $B_p = 1.0\,\mathrm{Nms/rad}$, $B_{\text{roll}} = 2.0\,\mathrm{Nms/rad}$ |

---

## Quantitative Benchmark Visualizations & Key Results

### Mermaid Charts from Verified JSON Benchmarks

```mermaid
xychart-beta
    title "12-DOF Directional Critical Push-Over Force (N) vs Azimuth (deg)"
    x-axis "Azimuth (deg)" ["0", "45", "90", "135", "180", "225", "270", "315"]
    y-axis "Critical Force (N)" 0 --> 850
    bar [537.5, 737.5, 787.5, 737.5, 575.0, 737.5, 787.5, 737.5]
    line [537.5, 737.5, 787.5, 737.5, 575.0, 737.5, 787.5, 737.5]
```

```mermaid
xychart-beta
    title "6-Actuator Electrical CoT at 0 N Baseline (Bar) vs 250 N Push (Line)"
    x-axis "Actuator Mode" ["Ideal", "DC_Motor", "SEA", "VSA", "Hydraulic", "Pneumatic"]
    y-axis "Electrical Cost of Transport" 0 --> 10
    bar [0.725, 0.479, 0.887, 0.763, 5.363, 8.957]
    line [0.740, 0.516, 0.871, 0.780, 5.458, 9.645]
```

*Bars show `0 N` nominal walk (`15.00 s`, all 6 actuators survive); line shows `250 N` lateral push (`DC_Motor` falls at `7.62 s`, while the other 5 modes complete `15.00 s`).*

### Summary Highlights

Complete tables across [`results/experiment_summary_reduced.json`](results/experiment_summary_reduced.json) (`38.29 s`), [`results/experiment_summary_phase2.json`](results/experiment_summary_phase2.json) (`44.06 s`), and [`results/experiment_summary_simulink.json`](results/experiment_summary_simulink.json) (`2714.50 s`) are documented in [`docs/PROJECT_REPORT.md`](docs/PROJECT_REPORT.md):

- **10-DOF vs. 6-DOF Push Recovery & Polar Margin**: Enabling hip/ankle roll (`Nested_Balance_CPG`) raises the critical `0.2 s` lateral push force from `0 N` (6-DOF locked roll) to `600 N` (`120.0 Ns`) in reduced-order and `200 N -> 300 N` in full Simscape Multibody. Across azimuths `0:45:315 deg`, 12-DOF directional critical push spans `537.5–787.5 N`, and 12-DOF survives `15–45 Nm` yaw impulses where 10-DOF falls at `30–45 Nm`.
- **5/5 Multi-Seed 10-DOF RL & Adaptive CPG**: `RL_Policy` (`31 -> 128 -> 64 -> 10 tanh` via DAgger + ARS) survives **5/5** seeds (`[1, 7, 42, 107, 2026]`) under both `Noisy` (`mCoT = 0.601–0.651`) and `Noisy + 150 N Push` (`mCoT = 0.579–0.693`, all `20.00 s`), alongside `Nested_Balance_CPG`, `Hybrid_RL_Nested`, and `AdaptiveOscillator` (`15.00 s`, `mCoT = 0.302`).
- **6-Actuator Tradeoffs & Fluid Compensation**: Under `Fx = 0 / 250 N`, `Ideal` (`0.725 / 0.740`), `SEA_Compliant` (`0.887 / 0.871`), `VSA_Compliant` (`0.763 / 0.780`), compensated `Hydraulic` (`eCoT = 5.363 / 5.458`, `15.00 s`), and compensated `Pneumatic_McKibben` (`eCoT = 8.957 / 9.645`, `15.00 s`) all complete both conditions without falling. At `350 N`, `VSA_Compliant` reduces `elecCoT` by `12.8%` vs. `SEA_Compliant` (`0.798` vs `0.915`).
- **Morphology & Control Co-Design (`optimizeGains.m`)**: Converged `multistart` optimization (`exitflag = 1`) cuts `rmsRoll_deg` by `41.7%` (`2.04 -> 1.19 deg`) in `balance_gains`, cuts `elecCoT` by `15.8%` in `sea_stiffness`, and in `morphology_codesign` (`scale = 1.320, footRel = 0.760, gearRatio = 63.4, seaStiffness = 1341.7 Nm/rad`) cuts `elecCoT` by `44.6%` (`0.897 -> 0.497`) and `rmsRoll_deg` by `55.1%` (`3.27 -> 1.47 deg`).
- **20-DOF Whole-Body, Dual-Robot & Articulated Rigid-Body Dynamics**: All 5 whole-body tasks (`Jump = 0.288 / 0.332 m`, `Reach = 1.16e-4 / 1.58e-3 m`, `Baseball = 0.0803 / 0.0834 m`, `WalkCycle = 5.31 / 5.31 m`, `Leaning = 2.59 / 2.55 deg`) and both dual-robot tasks (`IBeamConstruction` `dualCoordError_m = 0.0435 / 0.0610 m`, `HealthcareAssist` `0.0287 / 0.0295 m`) complete with zero falls across both `'reduced'` and `'articulated'` dynamics modes.
- **Verification**: All **15/15** tests in [`tests/run_tests.m`](tests/run_tests.m) pass (including live 2 s Simscape execution `testSimulinkModelsIfLicensed` in licensed MATLAB Online) with **0 `checkcode` issues** across all 16 `.m` files.

<details>
<summary><strong>Click to view additional benchmark plots (Phase 1, Phase 2/3, and Simscape Multibody)</strong></summary>

| Phase 1 Reduced-Order (`summary_reduced.png`) | Phase 2/3 Multi-Study (`summary_phase2.png`) |
| :---: | :---: |
| ![Phase 1 Reduced-Order Summary](results/summary_reduced.png) | ![Phase 2 Summary](results/summary_phase2.png) |

| Post-Fix Simulink/Simscape Multibody (`summary_simulink.png`) |
| :---: |
| ![Simulink Multibody Summary](results/summary_simulink.png) |

</details>

---

## Quick Start (Single Main Entry Point)

Clone the repository, open MATLAB in the repository root, and run [`run_project.m`](run_project.m):

```matlab
% End-to-end execution: verification tests (15 tests), Phase 1 & Phase 2/3 benchmarks, and visual figures
summary = run_project();
```

In a licensed MATLAB + Simulink + Simscape Multibody session, you can also rebuild `models/*.slx` and run the full Simscape Multibody suite from the same entry point:

```matlab
summary = run_project('RebuildSimulink', true, 'RunSimulinkSuite', true);
```

To regenerate all summary figures and the 1080p MP4 animation directly:

```matlab
addpath('src');
generate_visual_results();
```

To run only the 15-test verification suite and `checkcode` audit:

```matlab
addpath('tests');
results = run_tests('runExperiments', false);
```

---

## How MATLAB, Simulink & Simscape Were Used

- **Simulink, Stateflow & Simscape Multibody**: [`src/build_humanoid_models.m`](src/build_humanoid_models.m) programmatically constructs [`models/humanoid_gsc_lib.slx`](models/humanoid_gsc_lib.slx) and [`models/humanoid_gsc_sim.slx`](models/humanoid_gsc_sim.slx) with Froude-scaled `.stp` CAD inertias, lumbar `sm_humanoid_walker_waist.stp`, 3D GRF foot contact sensing, 3-axis external push forces (`[Fx; Fy; Tz]`), Stateflow task supervision, 6-mode `ActuatorModel`, and `ControlLaw`.
- **MATLAB Numerical Computing & Toolboxes**: Configuration, Schur CARE LQR synthesis, reduced-order and coupled Lagrangian rigid-body simulators, multi-start/patternsearch optimization, 10-DOF RL training, benchmark suites, visual generation, and all 15 verification checks run natively in MATLAB (with automatic toolbox detection between full Simulink/Simscape execution and fast base-MATLAB simulation).

---

## How Generative AI Was Used

Generative AI coding assistants (Gemini CLI / Antigravity agentic coding workflow) were used throughout the engineering lifecycle alongside human review and live MATLAB/Simscape execution:

- **Architecture & Physics Authoring**: Assisted in deriving Froude dynamic similarity exponents across kinematics, actuators, and sensors; implementing the Hamiltonian Schur CARE LQR solver (`solveCareSchur`), Chou-Hannaford McKibben muscle & compressible hydraulic chamber ODEs, and the coupled 20-DOF Christoffel Lagrangian dynamics engine ([`articulatedDynamics.m`](src/+humanoid/articulatedDynamics.m)).
- **AI & Co-Design Prototyping**: Structured the pure-MATLAB 10-DOF DAgger + ARS reinforcement learning curriculum ([`trainRlPolicy.m`](src/+humanoid/trainRlPolicy.m)) and multi-start morphology co-design pipelines ([`optimizeGains.m`](src/+humanoid/optimizeGains.m)).
- **Simscape/Simulink Debugging & Parity Auditing**: Resolved signal routing bugs in [`build_humanoid_models.m`](src/build_humanoid_models.m) (3D GRF port ordering, inverse agonist/antagonist muscle strain signs, hydraulic flow feedforward & pump power over-counting, DC motor high-speed impact back-EMF guards, and parameter vector forwarding).
- **Automated Testing & Reproducibility**: Co-authored the 15-test verification harness ([`tests/run_tests.m`](tests/run_tests.m)), single entry point ([`run_project.m`](run_project.m)), `checkcode` clean-code enforcement (`0` warnings across all 16 `.m` files), and metric-verified reporting.

---

## Repository Structure

```text
HumanoidRobot_GSC2026/
├── LICENSE                                  # MIT open-source license
├── run_project.m                            # Single end-to-end entry point (tests, suites & visuals)
├── README.md                                # Visual overview, Mermaid diagrams, results & quick start
├── docs/
│   └── PROJECT_REPORT.md                    # Complete engineering report & full benchmark tables
├── models/
│   ├── humanoid_gsc_lib.slx                 # Rebuilt Froude-scaled Simscape Multibody library
│   ├── humanoid_gsc_sim.slx                 # Rebuilt Simulink/Stateflow/Actuator testbench
│   ├── rl_actor_weights.mat                 # Pretrained 6-DOF DDPG actor weights (31->400->300->6 ReLU/tanh)
│   └── rl_actor_10dof_weights.mat           # Retrained 10-DOF DAgger+ARS actor weights (31->128->64->10 tanh)
├── reference_example/                       # Baseline 6-DOF MathWorks reference walker & CAD (.stp)
├── results/
│   ├── experiment_results_reduced.mat       # Phase 1 reduced-order 6-study results struct
│   ├── experiment_summary_reduced.json
│   ├── summary_reduced.png
│   ├── experiment_results_phase2.mat        # Phase 2/3 reduced-order 6-study results struct
│   ├── experiment_summary_phase2.json
│   ├── summary_phase2.png
│   ├── experiment_results_simulink.mat      # Post-fix Simulink/Simscape Phase 1 results struct
│   ├── experiment_summary_simulink.json
│   ├── summary_simulink.png
│   └── visual_results/
│       ├── 01_project_overview.png          # System pipeline & KPI banner
│       ├── 02_key_results_dashboard.png     # 4-panel verified benchmark dashboard
│       ├── 03_3d_simulation_keyframes.png   # 3D articulated task keyframes
│       ├── 04_humanoid_3d_simulation.gif    # Inline animated simulation preview
│       └── 04_humanoid_3d_simulation.mp4    # Full 1080p H.264 MP4 animation (17.07 s)
├── src/
│   ├── build_humanoid_models.m              # Programmatic builder for 10/12/18/20-DOF .slx library & testbench
│   ├── run_experiments.m                    # Phase 1 6-study benchmark ('reduced' or 'simulink')
│   ├── run_phase2_experiments.m             # Phase 2/3 6-study benchmark (pure MATLAB)
│   ├── generate_visual_results.m            # High-res summary figures, 3D keyframes & MP4 generator
│   └── +humanoid/
│       ├── RobotConfig.m                    # Froude-parametric sizing, DOFs, 6 actuators, sensors, terrain & tasks
│       ├── synthesizeControllers.m          # Schur CARE LQR (sag/lat/yaw/ankYaw/toe), upper-body, VSA & fluids
│       ├── computeMetrics.m                 # CoT, energy, RMS attitude, unclipped ZMP margin, task & dual metrics
│       ├── optimizeGains.m                  # Multi-start Nelder-Mead / patternsearch gain & morphology co-design
│       ├── simulateReducedOrder.m           # 3D LIPM+flywheel + 6..16-DOF legs + 6 actuators + ZMP/GRF
│       ├── adaptiveCpgStep.m                # Phase-coupled Hopf/Matsuoka CPG with touchdown reset & roll reflex
│       ├── trainRlPolicy.m                  # Multi-seed DAgger + ARS 10-DOF RL policy trainer
│       ├── simulateWholeBodyTask.m          # 20-DOF whole-body simulator (Jump, Reach, Baseball, WalkCycle, Leaning)
│       ├── simulateDualRobot.m              # Coupled dual 20-DOF simulator (IBeamConstruction, HealthcareAssist)
│       └── articulatedDynamics.m            # Coupled 20-DOF Lagrangian M(q), C(q,qd)qd, g(q) rigid-body dynamics
└── tests/
    └── run_tests.m                          # 15-test verification suite + checkcode(0) across all 16 .m files
```
