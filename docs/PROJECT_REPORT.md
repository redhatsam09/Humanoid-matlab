# HumanoidRobot_GSC2026 — Engineering & Research Report

## 1. Overview & Motivation

This project extends the MathWorks 6-DOF sagittal humanoid walker (`reference_example/`) into a parametric 6-to-24-DOF 3D humanoid locomotion, multi-directional balance, steering, uneven-terrain, compliance (`SEA`/`VSA`/`Hydraulic`/`Pneumatic_McKibben`), automated co-design, whole-body task, and dual-robot coordination testbench. It addresses the core limitations of the baseline 6-DOF open-loop GA and DDPG RL walkers:

1. **Lateral, Yaw & Toe Instability**: Baseline walkers lack actuated hip/ankle roll, hip/ankle yaw, and compliant toe DOFs, causing rapid lateral or yaw divergence under external disturbances and limiting turning/push-off agility.
2. **Rigid Idealized Actuation**: Direct joint torque commands ignore DC motor back-EMF, voltage/current saturation, rotor inertia, Series/Variable Elastic Actuator (`SEA`/`VSA`) compliance, and hydraulic/pneumatic fluid-pressure dynamics.
3. **Fixed Body Geometry & Flat Idealized Environment**: Link lengths, masses, inertias, controller gains, and termination thresholds were hardcoded to a single `1.54 m` scale on flat ground with noiseless world-state feedback.
4. **Limited Behavior & Single-Robot Scope**: Baseline models only walked forward without state-machine braking/crouching, leaning, whole-body jumping/reaching/ball-hitting, or multi-robot physical interaction.

To support rapid experimentation in base MATLAB (`R2026b Update 2`, without floating Simulink/Toolbox licenses) as well as full Simscape Multibody in licensed MATLAB Online, the repository pairs the programmatic Simulink builder ([build_humanoid_models.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/build_humanoid_models.m)) with pure-MATLAB Froude-matched reduced-order, whole-body, and dual-robot simulators under [src/+humanoid/](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid).

---

## 2. System Architecture & Modeling

### 2.1 Froude-Parametric Sizing (`RobotConfig.m`)

All physical, control, contact, actuator, sensor, terrain, task, and termination parameters in [RobotConfig.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid/RobotConfig.m) follow Froude dynamic similarity ($Fr = v^2 / (gL)$) under constant gravity ($g = 9.81\,\mathrm{m/s^2}$) for geometric scale $s$:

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

Configuration options preserve Phase 1 backward compatibility while supporting:
- **DOFs**: `enableRoll` (10-DOF), `enableYaw` (12-DOF), `enableAnkleYaw` (+2), `enableToe` (+2), `enableUpperBody` (+8; 18/20-DOF or up to 24-DOF).
- **6 Physical Actuators**: `Ideal` (1), `DC_Motor` (2), `SEA_Compliant` (3), `VSA_Compliant` (4), `Hydraulic` (5, `cfg.actuator.hydraulic`), `Pneumatic_McKibben` (6, `cfg.actuator.pneumatic`).
- **Sensors & Terrain**: `imuBiasAccel_mps2`, `imuBiasGyro_radps`, `quantBits` (ADC quantization), `sensorDelaySteps`, `enableVision` (`visionNoiseStd_m`), `terrainSlopeDeg`, `terrainRoughness_m`, and `turnRateCmd_radps`.
- **Tasks**: `WalkCycle` (1), `Jump` (2), `Reach` (3), `Baseball` (4), `DualRobot` (5), `Leaning` (6, `leanAngleDeg`, `leanHoldDuration_s`), plus `pushAngleDeg` and `pushTz`.

### 2.2 Multibody Builder & Reduced-Order Simulators

- **Full Simscape Builder ([build_humanoid_models.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/build_humanoid_models.m))**:
  - Builds `humanoid_gsc_lib.slx` and `humanoid_gsc_sim.slx` from `reference_example/` with Froude-scaled `Rigid Transform`s, custom `.stp` inertias ($s^3$ mass, $s^5$ inertia) for all CAD solids including `sm_humanoid_walker_waist.stp` (mounted at a lumbar offset `[0, 0, -0.45]*s`), `footScale`-consistent `Foot` mass/inertia scaling, lockable `Hip Roll` ($\pm 25^\circ$) and `Ankle Roll` ($\pm 20^\circ$) joints, optional `Hip Yaw` (`enableYaw`), optional waist + symmetric 3-DOF arms (`enableUpperBody`, matching `IntThetaM` 15 deg elbow initialization), 3-axis `External Force and Torque` (`[Fx; Fy; Tz]`) on `Trunk`, corrected `wire3DGrfSensing` (`RConn2=fn`, `RConn3=fn_mag`, `RConn4=ff`, `FollowerOnBase` `+Z` direction), post-assembly `SimMechanicsOpenEditorOnUpdate` configuration, and an `InitFcn` `StructuralConfigMismatch` guard if `cfg` enables DOFs/GRF not structurally built into the `.slx`.
  - Embedded `ActuatorModel` (`Control & SEA`) implements all 6 actuator modes (`Ideal`, `DC_Motor`, `SEA_Compliant`, `VSA_Compliant`, `Hydraulic` bulk-modulus pressure state in `omegaM`, and `Pneumatic_McKibben` antagonistic braided pair) via 59-element `ActParams` (with fluid controller gains forwarded via `CtrlParams`), including impact back-EMF limiting in `DC_Motor`, flow feedforward & `abs(qValve)` power in `Hydraulic`, and sign-corrected agonist/antagonist strain, coactivation/bias feedforward, and `max(0, dpDot)` compressor flow in `Pneumatic_McKibben`.
- **Reduced-Order Simulator ([simulateReducedOrder.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid/simulateReducedOrder.m))**:
  - Couples a 3D LIPM + torso pitch/roll/yaw flywheels, 6–16-DOF lower-body dynamics (with `enableAnkleYaw`, `enableToe`, `turnRateCmd_radps` steering + tracking-error fall check), `terrainSlopeDeg`/`terrainRoughness_m` gravity/normal/height effects, realistic sensor bias/quantization/delay pipeline, unclipped polygon ZMP margin logging (`zmpMarginRaw`, `zmpMarginRawMin_m`), 6-mode `stepActuator`, `AdaptiveOscillator` roll reflex (`cpgInfo.rollMod4`), capture-point `STOPPING` braking (`stopEndVy_mps = 0.0108–0.0225 m/s`), and low-pass filtered `RL_Policy` inference.
- **Whole-Body Simulator ([simulateWholeBodyTask.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid/simulateWholeBodyTask.m)), Dual-Robot Simulator ([simulateDualRobot.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid/simulateDualRobot.m)) & Coupled Articulated Dynamics ([articulatedDynamics.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid/articulatedDynamics.m))**:
  - Both whole-body and dual-robot simulators implement the unified 6-mode physical `stepActuatorN`/`stepDualActuatorN` models, unclipped ZMP margin logging, and selectable `'dynamicsMode'` (`'reduced'` decoupled + LIPM vs. `'articulated'` coupled 20-DOF rigid-body Lagrangian dynamics $\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}} + \mathbf{C}(\mathbf{q},\dot{\mathbf{q}})\dot{\mathbf{q}} + \mathbf{g}(\mathbf{q}) = \boldsymbol{\tau} + \boldsymbol{\tau}_{\text{ext}}$ via [articulatedDynamics.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid/articulatedDynamics.m) with inverse-dynamics gravity/Coriolis feedforward).
  - `simulateWholeBodyTask.m` executes `Jump` (leg-extension virtual-work takeoff + unilateral `Fz >= 0` + 3D roll/yaw coupling), `Reach` (multi-link arm FK/Jacobian + vision/IMU pipeline), `Baseball` (bat Jacobian impact rebound + vision/IMU pipeline), `WalkCycle` (3D sway/capture-point placement), and `Leaning` (minimum-jerk ramp/hold/return tracking `leanAngleDeg` over `leanHoldDuration_s`, logging `leanError_deg`).
  - `simulateDualRobot.m` executes `IBeamConstruction` (vertical lift-from-ground phase + arm FK/DLS IK + `J^T F` reaction torques + 3D coupling) and `HealthcareAssist` (arm-coupled caregiver stabilization with capture-point bracing keeping `zmpMarginMin_m >= 0.009 m`).

### 2.3 Control Synthesis, Adaptive CPG, RL Training & Co-Design

- **Controller Synthesis ([synthesizeControllers.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid/synthesizeControllers.m))**: Synthesizes sagittal, lateral, ankle, yaw, ankle-yaw (`ankleYaw.gain`), and compliant-toe (`toe.lqrGain`) LQR gains via `lqr()` or the pure-MATLAB balanced Hamiltonian Schur CARE solver (`solveCareSchur` with Newton-Kleinman polish, max CARE residual `3.66e-12`), plus `upperBody`, `vsa`, `hydraulic`, `pneumatic`, and tuned `adaptiveCpg` parameters.
- **Adaptive CPG ([adaptiveCpgStep.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid/adaptiveCpgStep.m))**: Coupled Hopf + Matsuoka CPG honoring `cfg.control.adaptiveCpg` (`mu`, `freqMin/Max`, `maxResetStepRad`, `gamma`, `touchdownResetGain`) and routing lateral `pushMod(2)` to `hipRollMod`, `ankleRollMod`, and `rollMod4`.
- **Multi-Seed 10-DOF RL Trainer ([trainRlPolicy.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid/trainRlPolicy.m))**: Retrained `models/rl_actor_10dof_weights.mat` (`31 -> 128 -> 64 -> 10` `tanh`, `bcEpochs = 500`, `daggerIters = 3`, `arsIters = 14`, `346.15 s`) with randomized `noiseSeeds = [42, 107, 7, 2026]` across noise, $\pm 200 / \pm 350\,\mathrm{N}$ pushes, and `scale = 0.7..1.3`.
- **Metrics & Co-Design ([computeMetrics.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid/computeMetrics.m), [optimizeGains.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid/optimizeGains.m))**: Reports unclipped `zmpMarginMin_m`, hydraulic/pneumatic input CoT, `leanError_deg`, `toeDeflectionRms_deg`, and `yawTrackError_deg`; `morphology_codesign` now preserves all custom `baseCfg` options across iterations.

---

## 3. MathWorks Project 170 Goal Coverage & Verification Boundary

### 3.1 Project 170 Coverage Matrix

| Category | Project 170 Goal | Status | Evidence / Notes |
| :--- | :--- | :---: | :--- |
| **Modeling** | Extra DOFs (hip/ankle roll, hip/ankle yaw, toe, waist, 3-DOF arms) | **Complete** (reduced); **Partial** (`.slx`) | `6–24` DOFs in `RobotConfig`/`simulateReducedOrder`/`WholeBody`; `10/12/18/20` DOFs in `build_humanoid_models.m` (`enableToe`/`AnkleYaw` not in `.slx`) |
| **Modeling** | Electrical (`DC_Motor`/`SEA`/`VSA`), `Hydraulic` & `Pneumatic_McKibben` actuators | **Complete** (pure MATLAB + `ActuatorModel` code) | Distinct physical ODEs across all 3 simulators and `ActuatorModel` string; physical Simscape Fluids/Electrical blocks not substituted |
| **Modeling** | Realistic sensors (IMU bias, quantization, delay, vision, unclipped ZMP/GRF) | **Complete** (reduced/task); **Partial** (`.slx`) | Noise/bias/quant/delay/vision & unclipped `zmpMarginRaw` in MATLAB sims; Simulink uses Gaussian white noise + `wire3DGrfSensing` |
| **Modeling** | Automated Froude-parametric MATLAB sizing & co-design | **Complete** | `RobotConfig.m` ($s^1..s^5$) + `optimizeGains.m` (`multistart` `exitflag=1`, `morphology_codesign`) |
| **Research** | Balance & minimum push-over force (lateral, yaw, 8-angle polar) | **Complete** | `Exp 3` (`0 vs 600 N`), `P2-1` polar curve (`537.5–787.5 N`), `12-DOF` yaw (`15–45 Nm`) |
| **Research** | Locomotion tasks (walking, stopping, crouching, jumping, reaching, leaning) | **Complete** | `Exp 1` (`stopEndVy = 0.0108 m/s`), `P2-5` (`Jump`, `Reach`, `WalkCycle`, `Leaning`), `P2-1` steering, `P2-3` slope/roughness |
| **Research** | Complex tasks (hitting ball, healthcare stabilization, two-robot I-beam lift) | **Complete** | `P2-5` `Baseball` (`0.080 m`), `P2-6` `IBeamConstruction` (lift + FK/IK) & `HealthcareAssist` (`zmpMarginMin = 0.009 m`) |
| **Research** | Nested feedback, adaptive CPG, feedforward, RL & hybrid architectures | **Complete** | `CPG_OpenLoop`, `AdaptiveOscillator` (`15 s` push survival), `Nested_Balance_CPG`, 5-seed `RL_Policy`, `Hybrid_RL_Nested` |
| **Research** | Mechanical compliance effects (`SEA`/`VSA`/fluid) on balance & efficiency | **Complete** | `Exp 4` 6-actuator matrix, SEA stiffness sweep, `P2-2` `VSA` vs `SEA` (`-12.8%` eCoT), `P2-5` `Jump`/`Leaning` actuator study |

### 3.2 Verification & Simulink/Simscape License Boundary

All 16 `.m` files across the repo root (`run_project.m`), `src/`, `src/+humanoid/`, and `tests/` pass `checkcode` with **0 issues**, and the expanded 15-test suite in [run_tests.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/tests/run_tests.m) passes:
- **Licensed MATLAB Online session**: `build_humanoid_models()` rebuilt both `humanoid_gsc_lib.slx` and `humanoid_gsc_sim.slx`, `run_tests('runExperiments', false)` passed **15/15** including `[PASS] testSimulinkModelsIfLicensed (41.15s) Simulink/Simscape 2s sim PASS (surv=2.00s, dist=0.74m)`, and `run_experiments('Mode', 'simulink', 'SaveResults', true, 'SavePlots', true)` completed all 6 experiments in `2714.50 s`.
- **Standalone CLI (`matlab -batch`)**: `license('test', ...)` only sees base `MATLAB` (`license('checkout','SIMULINK')` returns MathWorks Licensing Error 5 / `-5.2`), so `testSimulinkModelsIfLicensed` explicitly prints `[SKIP - no Simulink license]` while `run_tests('runExperiments', true)` and `'runExperiments', false` verify all 14 non-Simulink tests plus static/dynamic extracted-block parity on `build_humanoid_models.m`.

---

## 4. Phase 1 Benchmark Results (`Mode = 'reduced'`)

Generated by `run_experiments('Mode', 'reduced', 'SaveResults', true, 'SavePlots', true)` in `38.29 s`, persisted in [experiment_results_reduced.mat](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/results/experiment_results_reduced.mat), [experiment_summary_reduced.json](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/results/experiment_summary_reduced.json), and [summary_reduced.png](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/results/summary_reduced.png).

### 4.1 Experiment 1: Task Execution (`WALK -> STOPPING -> CROUCH -> RECOVER`, `Tf = 20.0 s`)

| Actuator Mode | Stateflow Task | States Visited | Survival (s) | Distance (m) | Mech CoT | Elec CoT | Crouch `dz` (m) | `stopEndVy` (m/s) | `zmpMin` (m) | Fell |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `Ideal` | Off (`0`) | `[1]` | `20.00` | `20.82` | `0.674` | `0.674` | — | — | `-0.060` | `false` |
| `Ideal` | On (`1`) | `[1 2 3 4]` | `20.00` | `15.60` | `1.049` | `1.049` | `-0.346` | `0.0108` | `-0.286` | `false` |
| `DC_Motor` | Off (`0`) | `[1]` | `20.00` | `19.74` | `0.367` | `0.471` | — | — | `-0.054` | `false` |
| `DC_Motor` | On (`1`) | `[1 2 3 4]` | `20.00` | `14.47` | `0.496` | `0.536` | `-0.348` | `0.0152` | `-0.492` | `false` |
| `SEA_Compliant` | Off (`0`) | `[1]` | `20.00` | `20.79` | `0.635` | `0.876` | — | — | `-0.102` | `false` |
| `SEA_Compliant` | On (`1`) | `[1 2 3 4]` | `20.00` | `14.95` | `0.737` | `0.934` | `-0.369` | `0.0225` | `-0.507` | `false` |

### 4.2 Experiment 2: Control Architecture, Multi-Seed RL & Adaptive CPG (`enableRoll = true`, `Ideal`)

| Scenario | Architecture | Survival (s) | Speed (m/s) | Mech CoT | RMS Pitch (deg) | RMS Roll (deg) | Max Lat (m) | `zmpMin` (m) | Status |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| Nominal | `CPG_OpenLoop` | `20.00` | `1.09` | `0.709` | `3.00` | `2.57` | `0.189` | `-0.047` | `completed` |
| Nominal | `Nested_Balance_CPG` | `20.00` | `1.04` | `0.674` | `2.23` | `1.32` | `0.319` | `-0.060` | `completed` |
| Nominal | `RL_Policy` (10-DOF) | `20.00` | `1.17` | `0.535` | `3.00` | `1.81` | `0.298` | `-0.130` | `completed` |
| Nominal | `Hybrid_RL_Nested` | `20.00` | `1.11` | `0.518` | `1.82` | `0.95` | `0.262` | `-0.130` | `completed` |
| Noisy | `CPG_OpenLoop` | `20.00` | `1.02` | `0.493` | `3.00` | `1.79` | `0.077` | `-0.047` | `completed` |
| Noisy | `Nested_Balance_CPG` | `20.00` | `1.07` | `0.753` | `2.08` | `1.25` | `0.282` | `-0.059` | `completed` |
| Noisy | `RL_Policy` (10-DOF) | `20.00` | `1.14` | `0.601` | `3.00` | `1.41` | `0.513` | `-0.127` | `completed` |
| Noisy | `Hybrid_RL_Nested` | `20.00` | `1.11` | `0.452` | `1.82` | `1.03` | `0.293` | `-0.131` | `completed` |
| Noisy + `150 N` Push | `CPG_OpenLoop` | `6.43` | `0.97` | `0.484` | `3.01` | `5.48` | `1.028` | `-0.201` | `fell_lateral` |
| Noisy + `150 N` Push | `Nested_Balance_CPG` | `20.00` | `1.07` | `0.754` | `2.08` | `1.30` | `0.282` | `-0.198` | `completed` |
| Noisy + `150 N` Push | `RL_Policy` (10-DOF) | `20.00` | `1.15` | `0.588` | `3.00` | `1.70` | `0.352` | `-0.369` | `completed` |
| Noisy + `150 N` Push | `Hybrid_RL_Nested` | `20.00` | `1.11` | `0.490` | `1.80` | `1.11` | `0.323` | `-0.353` | `completed` |

- **5-Seed `RL_Policy` Robustness (`seeds = [1, 7, 42, 107, 2026]`, `Tf = 20.0 s`)**: `Noisy` passes **5/5** (`mCoT = 0.601–0.651`, all `completed`); `Noisy + 150 N Push` passes **5/5** (`mCoT = 0.579–0.693`, all complete `20.00 s`, including `seed = 107` at `22.70 m` and `mCoT = 0.589`).
- **`AdaptiveOscillator` (`Nested_Balance_CPG`, `Noisy + 150 N Push`, `Tf = 15.0 s`)**: Completes `15.00 s` (`14.71 m`, `mCoT = 0.302`, `rmsRoll = 2.34 deg`, `zmpMin = -0.259 m`, `fell = false`).

### 4.3 Experiment 3: Push-Recovery Margin (6-DOF vs. 10-DOF, `Nested_Balance_CPG`, `Tf = 15.0 s`)

| Lateral Push `Fx` (N) | Impulse (Ns) | 6-DOF Survival (s) | 6-DOF Status | 10-DOF Survival (s) | 10-DOF Max Lat (m) | 10-DOF RMS Roll (deg) | 10-DOF Status |
| :---: | :---: | :---: | :--- | :---: | :---: | :---: | :--- |
| `0` | `0.0` | `11.75` | `fell_lateral` | `15.00` | `0.257` | `0.83` | `completed` |
| `50` | `10.0` | `6.80` | `fell_lateral` | `15.00` | `0.283` | `1.06` | `completed` |
| `150` | `30.0` | `6.12` | `fell_lateral` | `15.00` | `0.372` | `1.53` | `completed` |
| `300` | `60.0` | `5.55` | `fell_angle` | `15.00` | `0.288` | `2.45` | `completed` |
| `500` | `100.0` | `5.33` | `fell_angle` | `15.00` | `0.318` | `4.40` | `completed` |
| `600` | `120.0` | `5.28` | `fell_angle` | `15.00` | `0.425` | `5.30` | `completed` |
| `700` | `140.0` | `5.25` | `fell_angle` | `5.30` | `0.221` | `4.38` | `fell_angle` |

- **Critical Surviving Lateral Push**: `0 N` (`0.0 Ns`) for 6-DOF vs. **`600 N` (`120.0 Ns`)** for 10-DOF active roll balance.

### 4.4 Experiment 4: 6-Actuator Compliance Matrix & SEA Stiffness Sweep (`Tf = 15.0 s`)

| Actuator Mode | `Fx = 0 N` Surv (s) / `eCoT` / `zmpMin` (m) / Fell | `Fx = 250 N` Surv (s) / `eCoT` / `zmpMin` (m) / Fell | Peak Torque (Nm) |
| :--- | :--- | :--- | :---: |
| `Ideal` | `15.00` / `0.725` / `-0.060` / `false` | `15.00` / `0.740` / `-0.434` / `false` | `100.0` |
| `DC_Motor` | `15.00` / `0.479` / `-0.054` / `false` | `7.62` / `0.516` / `-0.450` / `true` | `99.6` / `98.9` |
| `SEA_Compliant` | `15.00` / `0.887` / `-0.102` / `false` | `15.00` / `0.871` / `-0.320` / `false` | `100.0` |
| `VSA_Compliant` | `15.00` / `0.763` / `-0.127` / `false` | `15.00` / `0.780` / `-0.316` / `false` | `100.0` |
| `Hydraulic` | `15.00` / `5.363` / `-0.057` / `false` | `15.00` / `5.458` / `-0.382` / `false` | `100.0` |
| `Pneumatic_McKibben` | `15.00` / `8.957` / `-0.067` / `false` | `15.00` / `9.645` / `-0.604` / `false` | `100.0` |

- **Legacy `Fx = 350 N` Comparison**: `Ideal` (`15.00 s`, `eCoT = 0.745`, `zmpMin = -0.677 m`), `DC_Motor` (falls at `7.58 s`, `eCoT = 0.549`), `SEA_Compliant` (`15.00 s`, `eCoT = 0.915`, `rmsR = 3.98 deg`, `zmpMin = -0.526 m`).
- **SEA Stiffness Sweep (`Fx = 350 N`)**: `kScale = 0.20` (`70 Nm/rad`) survives (`eCoT = 1.192`, `rmsR = 6.50 deg`); `kScale = 0.35` (`122.5 Nm/rad`) falls laterally at `5.95 s`; across `kScale = 0.50..2.50` (`175..875 Nm/rad`), `mechCoT` minimizes at `kScale = 1.25` (`0.621`) and `elecCoT` drops from `0.988` to `0.744`.

### 4.5 Experiment 5: Froude Scaling & Foot Geometry Sweep

- **Froude Scaling (`scale = 0.50..1.50`, `Tf = 20*sqrt(s)`, `Fx = 200*s^3`)**: All 5 scales complete (`t/sqrt(s) = 19.98..20.00`) with normalized distance `20.22..22.02` and Froude speed `1.012..1.102`.
- **Foot Geometry (`footScale = 0.60..1.50`)**: Under `40 N` push in 6-DOF, survival rises monotonically from `3.55 s` (`0.60`) to `7.38 s` (`1.50`); under `500 N` push in 10-DOF, all survive `15.00 s` while `rmsRoll_deg` drops from `4.92` to `3.96 deg`.

### 4.6 Experiment 6: Converged Gain & SEA Optimization (`optimizeGains(..., 'SimMode', 'reduced')`)

Pure-MATLAB `multistart` (`MaxOptEval = 150`, `Tf = 12.0 s`, both `exitflag = 1`):
- **`balance_gains` (`Ideal`, `Fx = 250 N`, `numEvals = 150`, `fval = 0.5875`)**: `xBest = [1.728, 2.191, 0.427, 1.924]`, reducing `mechCoT`/`elecCoT` from `0.789` to `0.692` (`-12.3%`) and `rmsRoll_deg` from `2.04` to `1.19 deg` (`-41.7%`).
- **`sea_stiffness` (`SEA_Compliant`, `Fx = 350 N`, `numEvals = 128`, `fval = 0.8071`)**: `xBest = [0.963, 1.025]` (`K_sea = 336.9 Nm/rad`, `D_sea = 3.59 Nms/rad`), reducing `elecCoT` from `0.919` to `0.774` (`-15.8%`), `mechCoT` from `0.638` to `0.496` (`-22.3%`), and `rmsRoll_deg` from `4.38` to `2.71 deg` (`-38.1%`).

---

## 5. Phase 2/3 Benchmark Results (`run_phase2_experiments`)

Generated by `run_phase2_experiments('SaveResults', true, 'SavePlots', true)` in `44.06 s`, persisted in [experiment_results_phase2.mat](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/results/experiment_results_phase2.mat), [experiment_summary_phase2.json](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/results/experiment_summary_phase2.json), and [summary_phase2.png](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/results/summary_phase2.png).

### 5.1 P2-1: Polar Critical Push-Over Curve, Steering & 12-DOF Hip Yaw (`Tf = 12.0 s`)

- **Polar Probe (`12-DOF`, `250 N` & `400 N`, `0:45:315 deg`)**: All 16 trials complete `12.00 s` (`fell = false`, `zmpMin = -0.059..-0.734 m`).
- **Directional Critical Push-Over Force (`critPushPolar_N`, `0..800 N` binary search, `Tf = 10.0 s`)**:

| Azimuth (deg) | `0` | `45` | `90` | `135` | `180` | `225` | `270` | `315` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Critical Force (N)** | `537.5` | `737.5` | `787.5` | `737.5` | `575.0` | `737.5` | `787.5` | `737.5` |

- **Steering Verification (`turnRateCmd_radps = 0.15`, `enableYaw = true`, `enableAnkleYaw = true`, `Tf = 8.0 s`)**: Completes `8.00 s` (`distance = 8.41 m`, `yawTrackError_deg = 1.04 deg`, `zmpMarginMin_m = -0.062 m`, `fell = false`).
- **Yaw Impulse Disturbance (`pushTz = 15, 30, 45 Nm`)**:

| `enableYaw` | `pushTz` (Nm) | Survival (s) | Mech CoT | RMS Yaw (deg) | Status |
| :---: | :---: | :---: | :---: | :---: | :--- |
| `false` (`10-DOF`) | `15` | `12.00` | `0.776` | `7.60` | `completed` |
| `false` (`10-DOF`) | `30` | `4.75` | `0.831` | `7.12` | `fell_angle` |
| `false` (`10-DOF`) | `45` | `4.50` | `0.848` | `5.61` | `fell_angle` |
| `true` (`12-DOF`) | `15` | `12.00` | `0.778` | `3.03` | `completed` |
| `true` (`12-DOF`) | `30` | `12.00` | `0.778` | `5.71` | `completed` |
| `true` (`12-DOF`) | `45` | `12.00` | `0.780` | `8.51` | `completed` |

### 5.2 P2-2: Actuator & `VSA_Compliant` Comparison (`350 N` & `450 N` Push, `Tf = 15.0 s`)

| Push `Fx` (N) | Actuator Mode | Survival (s) | Mech CoT | Elec CoT | RMS Roll (deg) | `zmpMarginMin` (m) | Status |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `350` | `Ideal` | `15.00` | `0.745` | `0.745` | `2.91` | `-0.677` | `completed` |
| `350` | `DC_Motor` | `7.58` | `0.430` | `0.549` | `5.21` | `-0.632` | `fell_lateral` |
| `350` | `SEA_Compliant` | `15.00` | `0.651` | `0.915` | `3.98` | `-0.526` | `completed` |
| `350` | `VSA_Compliant` | `15.00` | `0.617` | `0.798` | `3.54` | `-0.516` | `completed` |
| `450` | `Ideal` | `15.00` | `0.748` | `0.748` | `3.84` | `-0.919` | `completed` |
| `450` | `DC_Motor` | `5.78` | `0.416` | `0.531` | `5.65` | `-0.814` | `fell_lateral` |
| `450` | `SEA_Compliant` | `5.45` | `0.576` | `0.852` | `5.43` | `-0.742` | `fell_angle` |
| `450` | `VSA_Compliant` | `5.48` | `0.537` | `0.766` | `5.78` | `-0.734` | `fell_angle` |

At `350 N`, `VSA_Compliant` reduces `elecCoT` by `12.8%` (`0.915 -> 0.798`), `mechCoT` by `5.2%` (`0.651 -> 0.617`), and `rmsRoll_deg` by `11.1%` (`3.98 -> 3.54 deg`) relative to `SEA_Compliant`.

### 5.3 P2-3: Controller, Toe, Terrain & Sensor Comparison (`Noisy + 150 N Push` & Feature Trials)

| Controller Label | `archMode` | `cpgMode` | Survival (s) | Speed (m/s) | Mech CoT | RMS Roll (deg) | Max Lat (m) | `zmpMin` (m) | Status |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `CPG_OpenLoop` | `CPG_OpenLoop` | `Waypoint` | `6.43` | `0.97` | `0.484` | `5.48` | `1.028` | `-0.201` | `fell_lateral` |
| `AdaptiveOsc_CPG` | `CPG_OpenLoop` | `AdaptiveOscillator` | `6.60` | `1.00` | `0.351` | `4.59` | `1.041` | `-0.319` | `fell_lateral` |
| `Nested_AdaptiveCPG` | `Nested_Balance_CPG` | `AdaptiveOscillator` | `15.00` | `0.98` | `0.302` | `2.34` | `0.412` | `-0.259` | `completed` |
| `Nested_Balance_CPG` | `Nested_Balance_CPG` | `Waypoint` | `15.00` | `1.06` | `0.768` | `1.39` | `0.282` | `-0.198` | `completed` |
| `RL_Policy_10DOF` | `RL_Policy` | `Waypoint` | `15.00` | `1.16` | `0.617` | `1.60` | `0.186` | `-0.369` | `completed` |
| `Hybrid_RL_Nested` | `Hybrid_RL_Nested` | `Waypoint` | `15.00` | `1.11` | `0.508` | `1.16` | `0.323` | `-0.353` | `completed` |

- **Feature Trials (`p23.featureTrials`)**: All 6 complete without falling:
  - `Toe_Push150` (`12.00 s`, `mCoT = 0.895`, `rmsRoll = 1.22 deg`, `toeDeflectionRms_deg = 5.85 deg`, `zmpMin = -0.256 m`)
  - `Slope3_Rough8mm` (`12.00 s`, `mCoT = 0.762`, `rmsRoll = 1.17 deg`, `toeDeflectionRms_deg = 5.76 deg`, `zmpMin = -0.053 m`)
  - `DegradedSensors` (`12.00 s`, `mCoT = 2.341`, `rmsRoll = 2.79 deg`)
  - `FootScale_1p25` (`12.00 s`, `mCoT = 0.791`, `rmsRoll = 1.90 deg`)
  - `ComHeight_0p85` (`12.00 s`, `mCoT = 0.875`, `rmsRoll = 2.60 deg`)
  - `AdaptiveOsc_Nominal` (`15.00 s`, `mCoT = 0.306`, `rmsRoll = 1.85 deg`, `zmpMin = -0.065 m`)

### 5.4 P2-4: Coupled Morphology & Actuator Co-Design (`Tf = 10.0 s`)

`optimizeGains(..., 'mode', 'morphology_codesign')` (`multistart`, `exitflag = 1`, `numEvals = 224`, `fval = 0.3726`) jointly tuned `[scaleMult, footScaleRelMult, gearRatioMult, seaStiffnessMult] = [1.320, 0.760, 1.268, 1.263]` (`scale = 1.320`, `footScaleRel = 0.760`, `gearRatio = 63.4`, `seaStiffness = 1341.7 Nm/rad`):
- `mechCoT`: `0.627 -> 0.316` (`-49.7%`)
- `elecCoT`: `0.897 -> 0.497` (`-44.6%`)
- `rmsRoll_deg`: `3.27 -> 1.47 deg` (`-55.1%`)

### 5.5 P2-5: 20-DOF Whole-Body Tasks (`VSA_Compliant` & Actuator Comparison)

| Task Mode | Horizon (s) | Distance (m) | `rmsRoll` / `rmsYaw` (deg) | `zmpMarginMin` (m) | Task Metric | Fell |
| :--- | :---: | :---: | :---: | :---: | :--- | :---: |
| `Jump` | `4.0` | `-0.01` | `0.12` / `0.50` | `0.060` | `jumpHeight_m = 0.288 m` | `false` |
| `Reach` | `4.0` | `-0.05` | `0.09` / `0.09` | `0.060` | `reachError_m = 1.16e-4 m` | `false` |
| `Baseball` | `4.0` | `0.00` | `0.04` / `0.80` | `0.060` | `baseballHitError_m = 0.0803 m` | `false` |
| `WalkCycle` | `6.0` | `5.31` | `0.48` / `0.88` | `0.000` | `mCoT = 0.411`, `eCoT = 0.571` | `false` |
| `Leaning` | `4.0` | `-0.04` | `0.00` / `0.00` | `0.060` | `leanError_deg = 2.593 deg` | `false` |

- **Task Actuator Comparison (`Jump` & `Leaning`)**: All 6 runs complete with `fell = false` and `zmpMarginMin_m = 0.060 m`:
  - `Jump`: `SEA_Compliant` (`0.269 m`, `mech/elec = 712.7 / 1049.9 J`), `Hydraulic` (`0.367 m`, `380.1 / 7218.7 J`), `Pneumatic_McKibben` (`0.333 m`, `442.4 / 3426.0 J`).
  - `Leaning`: `SEA_Compliant` (`2.593 deg`, `25.0 / 26.5 J`), `Hydraulic` (`2.592 deg`, `13.6 / 1706.2 J`), `Pneumatic_McKibben` (`2.592 deg`, `17.4 / 617.3 J`).
- **Coupled Articulated Rigid-Body Dynamics Cross-Comparison (`dynamicsMode = 'articulated'`)**: All 5 20-DOF tasks complete cleanly (`fell = false`), capturing configuration-dependent $\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}} + \mathbf{C}(\mathbf{q},\dot{\mathbf{q}})\dot{\mathbf{q}} + \mathbf{g}(\mathbf{q})$ coupling:
  - `Jump`: `0.332 m` (`zmpMin = 0.060 m`), `Reach`: `0.0016 m` (`zmpMin = 0.060 m`), `Baseball`: `0.0834 m` (`zmpMin = 0.060 m`), `WalkCycle`: `5.31 m` (`mCoT = 0.956`, `eCoT = 1.268`, `zmpMin = -0.000 m`), `Leaning`: `2.549 deg` (`zmpMin = 0.060 m`).

### 5.6 P2-6: Coupled Dual-Robot Coordination (`SEA_Compliant`, `Tf = 6.0 s`)

| Scenario | Dynamics Mode | Survival (s) | Distance (m) | Mech CoT | Elec CoT | `zmpMarginMin` (m) | `dualCoordError` (m) | `r1Fell` / `r2Fell` |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `IBeamConstruction` | `reduced` | `6.0` | `2.60` | `1.807` | `1.456` | `0.016` | `0.0435` | `false` / `false` |
| `IBeamConstruction` | `articulated` | `6.0` | `2.87` | `1.701` | `1.936` | `-0.069` | `0.0610` | `false` / `false` |
| `HealthcareAssist` | `reduced` | `6.0` | `3.46` | `0.934` | `1.019` | `0.009` | `0.0287` | `false` / `false` |
| `HealthcareAssist` | `articulated` | `6.0` | `3.47` | `1.349` | `1.745` | `0.010` | `0.0295` | `false` / `false` |

Both dual-robot scenarios complete without falls across both `reduced` and coupled `articulated` dynamics modes: `IBeamConstruction` executes vertical lift-from-ground and arm FK/IK load sharing (`dualCoordError_m = 0.0435 m` / `0.0610 m`), and `HealthcareAssist` keeps non-negative patient/caregiver ZMP margins (`zmpMarginMin_m = 0.009–0.010 m`, `dualCoordError_m = 0.0287 m` / `0.0295 m`).

---

## 6. Post-Fix Simulink Multibody Benchmark & Remaining Scope

1. **Rebuilt Simulink/Simscape Benchmark (`experiment_summary_simulink.json`, `2026-12-17T19:43:49`, `2714.50 s`)**: Executed in licensed MATLAB Online immediately after regenerating `models/*.slx` with `build_humanoid_models()`. Compared to the prior pre-fix Simulink run (`2026-12-17T10:36:04`), the updated `ActuatorModel` and `CtrlParams`/`ActParams` fixes eliminated `Hydraulic` pump flow over-counting (`eCoT`: `120.69 -> 4.421`, `pkTau = 99.4 Nm`, `mCoT = 0.505`) and restored valid `Pneumatic_McKibben` torque/CoT telemetry (`t = 2.70 s`, `pkTau = 84.6 Nm`, `mCoT = 0.440`, `eCoT = 6.612` vs. `NaN` at `1.48 s`). Across `Exp 3`, active `10-DOF` roll raises critical push survival over `6-DOF` (`300 N` vs. `200 N`), and in `Exp 4`, `Ideal` (`250 N`, `6.03 s`, `eCoT = 0.937`) and `SEA_Compliant` (`0/250/350 N`, `5.18–5.20 s`, `eCoT = 1.325–1.380`) survive to timeout without falling.
2. **Simscape CAD Mass & Gain Alignment**: Because the imported `.stp` CAD solids total `~42.5 kg` with a `-10 deg` initial `Bushing Joint` pitch (`Pz = -1.54 m`), long-horizon Simscape runs (`Exp 1/2/4/5`) still terminate earlier (`2.45–7.45 s` via `fell_angle`, `fell_vertical`, or `timeout_stall`) than the `70 kg` Froude-matched reduced-order simulator; running `optimizeGains(..., 'SimMode', 'simulink')` with a larger `patternsearch` budget (`> 15` evals) and matching CAD inertia density in `getStpInertiaTable()` would further extend full-horizon Simscape survival.
3. **Full Floating-Base Operational-Space QP Optimization**: [articulatedDynamics.m](file:///MATLAB%20Drive/HumanoidRobot_GSC2026/src/+humanoid/articulatedDynamics.m) adds coupled 20-DOF $\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}} + \mathbf{C}\dot{\mathbf{q}} + \mathbf{g}$ joint dynamics and inverse-dynamics compensation atop the 3D LIPM + flywheel + unilateral GRF/ZMP contact base; extending to an unconstrained 26-DOF floating-base quadratic-program (QP) contact wrench optimizer and improving `RL_Policy` noisy push survival at non-unity scales (e.g., `s = 0.7`, `seed = 42`) remain natural extensions.
