# Simulation-Based Design of Humanoid Robots (`HumanoidRobot_GSC2026`)

**MathWorks Global Student Challenge 2026 | Project #170 (Robotics)**  
**Author**: Sayandeep Dutta (`ra2411003050180@ist.srmtrichy.edu.in`) — Department of Computer Science and Engineering, SRM Institute of Science and Technology (India)  
**License**: [MIT License](LICENSE)

---

## Problem Statement

General-purpose humanoid robots are poised to assist across healthcare, assistive living, construction, and industrial tasks, yet fast design iteration and robust locomotion/whole-body control remain challenging. Baseline humanoid templates (such as fixed 6-DOF sagittal walkers) suffer from four core bottlenecks:

1. **Lateral & Yaw Fragility**: Locked hip/ankle roll, yaw, and toe DOFs make robots unable to reject lateral push disturbances or turn actively.
2. **Idealized Actuation**: Assuming ideal torque sources omits DC motor back-EMF and voltage/current limits, mechanical compliance (`SEA`/`VSA`), hydraulic valve/bulk-modulus lag, and pneumatic McKibben muscle pressure dynamics.
3. **Hardcoded Sizing**: Link geometry, inertia, and feedback gains are tied to a single robot size (`1.54 m`, `70 kg`) rather than parametrically scaled.
4. **Single-Behavior Scope**: Standard walking templates lack state-machine stopping/crouching, jumping, object reaching, dynamic interception, leaning, and multi-robot physical collaboration.

---

## Solution Approach

Starting from MathWorks' 6-DOF Simscape Multibody walker in [`reference_example/`](reference_example/), this project builds an end-to-end, Froude-parametric simulation, control synthesis, reinforcement learning, co-design, and verification testbench scaling smoothly from **6 to 24 DOFs**:

1. **Froude-Parametric Scaling (`src/+humanoid/RobotConfig.m`)**: Scales lengths ($\propto s$), time ($\propto \sqrt{s}$), mass/forces ($\propto s^3$), torques/stiffness ($\propto s^4$), damping ($\propto s^{4.5}$), and inertia ($\propto s^5$), with independent `footScale`, mass/inertia/CoM multipliers, uneven/sloped terrain (`terrainSlopeDeg`, `terrainRoughness_m`), and sensor impairments (bias, ADC quantization, discrete delay, and noisy vision).
2. **6 Physical Actuators**: `Ideal`, geared `DC_Motor` (back-EMF, saturation, smooth gearbox efficiency), `SEA_Compliant`, `VSA_Compliant` (error/impact stiffness scheduling), `Hydraulic` (servo-valve + compressible chamber + flow feedforward), and `Pneumatic_McKibben` (antagonistic braided muscle pair + pressure-lead compensation).
3. **Hierarchical Control, CPG, RL & Optimization**:
   - **Nested Balance + CPG**: Adaptive Hopf/Matsuoka oscillators ([`adaptiveCpgStep.m`](src/+humanoid/adaptiveCpgStep.m)) with touchdown phase resets and lateral push reflexes wrapped around continuous-time Schur CARE LQR balance loops ([`synthesizeControllers.m`](src/+humanoid/synthesizeControllers.m)) and Stateflow `WALK -> STOPPING -> CROUCH -> RECOVER` supervision.
   - **10-DOF RL & Hybrid RL (`trainRlPolicy.m`)**: Pure-MATLAB Behavioral Cloning + DAgger + Augmented Random Search (ARS) (`31 -> 128 -> 64 -> 10 tanh` in [`models/rl_actor_10dof_weights.mat`](models/rl_actor_10dof_weights.mat)) surviving noisy push disturbances across 5/5 random seeds.
   - **Coupled Co-Design (`optimizeGains.m`)**: Automated multi-start tuning over balance gains, SEA stiffness/damping, and morphology sizing (`scale`, `footScaleRel`, `gearRatio`, `seaStiffness`).
4. **Coupled 20-DOF Rigid-Body Dynamics & Multi-Task Execution**:
   - Selectable `'reduced'` (3D LIPM + flywheel) or `'articulated'` ($\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}} + \mathbf{C}(\mathbf{q},\dot{\mathbf{q}})\dot{\mathbf{q}} + \mathbf{g}(\mathbf{q}) = \boldsymbol{\tau} + \boldsymbol{\tau}_{\text{ext}}$ via [`articulatedDynamics.m`](src/+humanoid/articulatedDynamics.m)) supporting `Jump`, `Reach`, `Baseball` (bat Jacobian impact), `WalkCycle`, `Leaning` ([`simulateWholeBodyTask.m`](src/+humanoid/simulateWholeBodyTask.m)), and dual-robot `IBeamConstruction` & `HealthcareAssist` ([`simulateDualRobot.m`](src/+humanoid/simulateDualRobot.m)).

---

## How MATLAB, Simulink & Simscape Were Used

- **Simulink, Stateflow & Simscape Multibody**: [`src/build_humanoid_models.m`](src/build_humanoid_models.m) programmatically constructs [`models/humanoid_gsc_lib.slx`](models/humanoid_gsc_lib.slx) and [`models/humanoid_gsc_sim.slx`](models/humanoid_gsc_sim.slx) with parametric `.stp` CAD inertias, lumbar `sm_humanoid_walker_waist.stp`, 3D GRF foot contact sensing, 3-axis external push forces (`[Fx; Fy; Tz]`), Stateflow task supervision, 6-mode `ActuatorModel`, and `ControlLaw`.
- **MATLAB Numerical Computing & Toolboxes**: All configuration, Schur CARE LQR synthesis, reduced-order and coupled Lagrangian rigid-body simulators, multi-start/patternsearch optimization, 10-DOF RL training, benchmark suites, and 15 automated verification checks run natively in MATLAB (with automatic toolbox detection between full Simulink/Simscape execution and fast base-MATLAB simulation).

---

## How Generative AI Was Used

Generative AI coding assistants (Gemini CLI / Antigravity agentic coding workflow) were used throughout the engineering lifecycle as an iterative design, implementation, and verification partner alongside human review and live MATLAB/Simscape execution:

- **Architecture & Physics Authoring**: Assisted in deriving Froude dynamic similarity exponents across kinematics, actuators, and sensors; implementing the Hamiltonian Schur CARE LQR solver (`solveCareSchur`), Chou-Hannaford McKibben muscle & compressible hydraulic chamber ODEs, and the coupled 20-DOF Christoffel Lagrangian dynamics engine (`articulatedDynamics.m`).
- **AI & Co-Design Prototyping**: Helped structure the pure-MATLAB 10-DOF DAgger + ARS reinforcement learning curriculum (`trainRlPolicy.m`) and multi-start morphology co-design pipelines (`optimizeGains.m`).
- **Simscape/Simulink Debugging & Parity Auditing**: Identified and resolved signal routing bugs in [`build_humanoid_models.m`](src/build_humanoid_models.m) (3D GRF port ordering, inverse agonist/antagonist muscle strain signs, hydraulic flow feedforward & pump power over-counting, DC motor high-speed impact back-EMF guards, and parameter vector forwarding).
- **Automated Testing & Reproducibility**: Co-authored the 15-test verification harness (`tests/run_tests.m`), single entry point (`run_project.m`), `checkcode` clean-code enforcement (`0` warnings across all 16 `.m` files), and metric-verified reporting (`README.md`, `docs/PROJECT_REPORT.md`). All generated code and claims were directly validated against MATLAB tests and Simscape simulations.

---

## Quick Start (Single Main Entry Point)

Clone or download the repository, open MATLAB in the repository root, and run the single end-to-end entry point [`run_project.m`](run_project.m):

```matlab
% End-to-end execution: verification tests (15 tests), Phase 1 & Phase 2/3 benchmarks, and visual results
summary = run_project();
```

In a licensed MATLAB + Simulink + Simscape Multibody session, you can also rebuild the `.slx` models and execute the full Simscape suite from the same entry point:

```matlab
summary = run_project('RebuildSimulink', true, 'RunSimulinkSuite', true);
```

To generate all visual figures and the 3D MP4 animation directly:

```matlab
addpath('src');
generate_visual_results();
```

---

## Repository Structure

```text
HumanoidRobot_GSC2026/
├── LICENSE                             # MIT open-source license
├── run_project.m                       # Single end-to-end entry point (tests, suites & visuals)
├── README.md                           # Project overview, methodology, AI workflow & key findings
├── docs/
│   └── PROJECT_REPORT.md               # Detailed engineering report & full benchmark tables
├── models/
│   ├── humanoid_gsc_lib.slx            # Rebuilt Froude-scaled Simscape Multibody library
│   ├── humanoid_gsc_sim.slx            # Rebuilt Simulink/Stateflow/Actuator testbench
│   ├── rl_actor_weights.mat            # Pretrained 6-DOF DDPG actor weights (31->400->300->6 ReLU/tanh)
│   └── rl_actor_10dof_weights.mat      # Retrained 10-DOF DAgger+ARS actor weights (31->128->64->10 tanh)
├── reference_example/                  # Baseline 6-DOF MathWorks reference walker & CAD (.stp)
├── results/
│   ├── experiment_results_reduced.mat  # Phase 1 reduced-order 6-study results struct
│   ├── experiment_summary_reduced.json
│   ├── summary_reduced.png
│   ├── experiment_results_phase2.mat   # Phase 2/3 reduced-order 6-study results struct
│   ├── experiment_summary_phase2.json
│   ├── summary_phase2.png
│   ├── experiment_results_simulink.mat # Post-fix Simulink/Simscape Phase 1 results struct
│   ├── experiment_summary_simulink.json
│   ├── summary_simulink.png
│   └── visual_results/                 # 16:9 figures, results dashboard, 3D keyframes & MP4 simulation
├── src/
│   ├── build_humanoid_models.m         # Programmatic builder for 10/12/18/20-DOF .slx library & testbench
│   ├── run_experiments.m               # Phase 1 6-study benchmark ('reduced' or 'simulink')
│   ├── run_phase2_experiments.m        # Phase 2/3 6-study benchmark (pure MATLAB)
│   ├── generate_visual_results.m       # High-res summary figures, 3D keyframes & animation generator
│   └── +humanoid/
│       ├── RobotConfig.m               # Froude-parametric sizing, DOFs, 6 actuators, sensors, terrain & tasks
│       ├── synthesizeControllers.m     # Schur CARE LQR (sag/lat/yaw/ankYaw/toe), upper-body, VSA & fluids
│       ├── computeMetrics.m            # CoT, energy, RMS attitude, unclipped ZMP margin, task & dual metrics
│       ├── optimizeGains.m             # Multi-start Nelder-Mead / patternsearch gain & morphology co-design
│       ├── simulateReducedOrder.m      # 3D LIPM+flywheel + 6..16-DOF legs + 6 actuators + ZMP/GRF
│       ├── adaptiveCpgStep.m           # Phase-coupled Hopf/Matsuoka CPG with touchdown reset & roll reflex
│       ├── trainRlPolicy.m             # Multi-seed DAgger + ARS 10-DOF RL policy trainer
│       ├── simulateWholeBodyTask.m     # 20-DOF whole-body simulator (Jump, Reach, Baseball, WalkCycle, Leaning)
│       ├── simulateDualRobot.m         # Coupled dual 20-DOF simulator (IBeamConstruction, HealthcareAssist)
│       └── articulatedDynamics.m       # Coupled 20-DOF Lagrangian M(q), C(q,qd)qd, g(q) rigid-body dynamics
└── tests/
    └── run_tests.m                     # 15-test verification suite + checkcode(0) across all 16 .m files
```

---

## Key Results

See [docs/PROJECT_REPORT.md](docs/PROJECT_REPORT.md) for complete benchmark tables across [`results/experiment_summary_reduced.json`](results/experiment_summary_reduced.json) (`38.29 s`), [`results/experiment_summary_phase2.json`](results/experiment_summary_phase2.json) (`44.06 s`), and [`results/experiment_summary_simulink.json`](results/experiment_summary_simulink.json) (`2714.50 s`):

- **10-DOF vs. 6-DOF Push Recovery & Polar Margin**: Enabling hip/ankle roll (`Nested_Balance_CPG`) raises the critical `0.2 s` lateral push force from `0 N` (6-DOF locked roll) to `600 N` (`120.0 Ns`) in reduced-order and `200 N -> 300 N` in full Simscape Multibody. Across azimuths `0:45:315 deg`, 12-DOF directional critical push spans `537.5–787.5 N`, and 12-DOF survives `15–45 Nm` yaw impulses where 10-DOF falls at `30–45 Nm`.
- **5/5 Multi-Seed 10-DOF RL & Adaptive CPG**: `RL_Policy` survives **5/5** seeds (`[1, 7, 42, 107, 2026]`) under both `Noisy` (`mCoT = 0.601–0.651`) and `Noisy + 150 N Push` (`mCoT = 0.579–0.693`, all `20.00 s`), alongside `Nested_Balance_CPG`, `Hybrid_RL_Nested`, and `AdaptiveOscillator` (`15.00 s`, `mCoT = 0.302`).
- **6-Actuator Tradeoffs & Fluid Compensation**: Under `Fx = 0 / 250 N`, `Ideal` (`0.725 / 0.740`), `SEA_Compliant` (`0.887 / 0.871`), `VSA_Compliant` (`0.763 / 0.780`), compensated `Hydraulic` (`eCoT = 5.363 / 5.458`, `15.00 s`), and compensated `Pneumatic_McKibben` (`eCoT = 8.957 / 9.645`, `15.00 s`) all complete both conditions without falling. At `350 N`, `VSA_Compliant` reduces `elecCoT` by `12.8%` vs. `SEA_Compliant` (`0.798` vs `0.915`).
- **Morphology & Control Co-Design (`optimizeGains.m`)**: Converged `multistart` optimization (`exitflag = 1`) cuts `rmsRoll_deg` by `41.7%` (`2.04 -> 1.19 deg`) in `balance_gains`, cuts `elecCoT` by `15.8%` in `sea_stiffness`, and in `morphology_codesign` (`scale = 1.320, footRel = 0.760, gearRatio = 63.4, seaStiffness = 1341.7 Nm/rad`) cuts `elecCoT` by `44.6%` (`0.897 -> 0.497`) and `rmsRoll_deg` by `55.1%` (`3.27 -> 1.47 deg`).
- **20-DOF Whole-Body, Dual-Robot & Articulated Rigid-Body Dynamics**: All 5 whole-body tasks (`Jump = 0.288 / 0.332 m`, `Reach = 1.16e-4 / 1.58e-3 m`, `Baseball = 0.0803 / 0.0834 m`, `WalkCycle = 5.31 / 5.31 m`, `Leaning = 2.59 / 2.55 deg`) and both dual-robot tasks (`IBeamConstruction` `dualCoordError_m = 0.0435 / 0.0610 m`, `HealthcareAssist` `0.0287 / 0.0295 m`) complete with zero falls across both `'reduced'` and `'articulated'` dynamics modes.
- **Verification**: All **15/15** tests in [`tests/run_tests.m`](tests/run_tests.m) pass (including live 2 s Simscape execution `testSimulinkModelsIfLicensed` in licensed MATLAB Online) with **0 `checkcode` issues** across all 16 `.m` files.

### Visual Results (`results/visual_results/`)
- [Project Overview](results/visual_results/01_project_overview.png)
- [Key Results Dashboard](results/visual_results/02_key_results_dashboard.png)
- [3D Articulated Simulation Keyframes](results/visual_results/03_3d_simulation_keyframes.png)
- [3D Simulation Animation (1080p MP4)](results/visual_results/04_humanoid_3d_simulation.mp4)
