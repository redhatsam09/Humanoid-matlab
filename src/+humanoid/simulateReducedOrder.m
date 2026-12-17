function simOut = simulateReducedOrder(cfg, opts)
%SIMULATEREDUCEDORDER Fast pure-MATLAB 3D reduced-order humanoid simulator.
%   simOut = humanoid.simulateReducedOrder(cfg) simulates a 3D LIPM +
%   torso pitch/roll/yaw flywheel + 6/10/12/14/16-DOF leg kinematics/dynamics +
%   swing-leg capture-point step placement + Ideal/DC_Motor/SEA/VSA/Hydraulic/
%   Pneumatic_McKibben actuators + realistic sensor noise/bias/quantization/delay +
%   multi-directional push disturbance + Stateflow-equivalent task supervisor +
%   multi-architecture ControlLaw (Waypoint or Adaptive CPG, 6/10-DOF RL, LQR
%   Nested Balance) + terrain slope/roughness + yaw steering + continuous 3D GRF
%   & unclipped ZMP logging.
%
%   The returned struct contains tout, yout, logsout (13 core timeseries
%   plus 3D GRF/ZMP signals), and diagnostic meta fields, so
%   humanoid.computeMetrics(simOut, cfg) works identically to Simulink
%   SimulationOutput.
%
%   Name-Value Arguments:
%     rlWeights - Optional preloaded RL actor weight struct (W1,b1,W2,b2,W3,b3)
%     substeps  - Physics integration substeps per Ts (default 10)

arguments
    cfg (1,1) struct = humanoid.RobotConfig()
    opts.rlWeights = []
    opts.substeps (1,1) double {mustBePositive, mustBeInteger} = 10
end

%% 1. Extract & validate configuration parameters
s = cfg.sizing.scale;
if isfield(cfg.sizing, 'footScale')
    footScaleAbs = cfg.sizing.footScale;
else
    footScaleAbs = s;
end
M  = cfg.sizing.nominalMass_kg;
zc = cfg.sizing.nominalComHeight_m;
g  = 9.81;

Ts     = cfg.simulation.Ts;
Tf     = cfg.simulation.Tf;
nSteps = max(1, floor(Tf / Ts) + 1);
tGrid  = (0:(nSteps - 1)).' * Ts;
dt     = Ts / opts.substeps;

enableRoll     = cfg.dofs.enableRoll > 0.5;
enableYaw      = isfield(cfg.dofs, 'enableYaw') && cfg.dofs.enableYaw > 0.5;
enableAnkleYaw = isfield(cfg.dofs, 'enableAnkleYaw') && cfg.dofs.enableAnkleYaw > 0.5;
enableToe      = isfield(cfg.dofs, 'enableToe') && cfg.dofs.enableToe > 0.5;
archMode       = cfg.control.archMode;
actMode        = cfg.actuator.mode;
cpgMode        = 1;
if isfield(cfg.control, 'cpgMode')
    cpgMode = cfg.control.cpgMode;
end

% Terrain & steering task parameters
slopeRad = 0.0;
terrainRoughness = 0.0;
terrainSeed = 101;
if isfield(cfg, 'terrain')
    if isfield(cfg.terrain, 'slopeRad'),           slopeRad = double(cfg.terrain.slopeRad); end
    if isfield(cfg.terrain, 'terrainRoughness_m'), terrainRoughness = double(cfg.terrain.terrainRoughness_m); end
    if isfield(cfg.terrain, 'seed'),               terrainSeed = double(cfg.terrain.seed); end
elseif isfield(cfg, 'task')
    if isfield(cfg.task, 'terrainSlopeDeg'),       slopeRad = deg2rad(double(cfg.task.terrainSlopeDeg)); end
    if isfield(cfg.task, 'terrainRoughness_m'),    terrainRoughness = double(cfg.task.terrainRoughness_m); end
end
turnRateCmd = 0.0;
if isfield(cfg, 'task') && isfield(cfg.task, 'turnRateCmd_radps')
    turnRateCmd = double(cfg.task.turnRateCmd_radps);
end

% Load & cache RL weights only when needed
rlWeights = [];
if archMode == 3 || archMode == 4
    rlWeights = loadRlWeights(opts.rlWeights, cfg, enableRoll);
end
has10DofRl = ~isempty(rlWeights) && isfield(rlWeights, 'W3') && size(rlWeights.W3, 1) >= 10;

%% 2. Physical parameters (Froude-consistent)
L_thigh = 0.40 * s;
L_shank = 0.42 * s;
L_leg   = L_thigh + L_shank;
W_hip   = 0.105 * s;

% Foot support polygon (cfg.sizing.footScale already includes scale * footScaleRel)
L_foot = 0.14 * footScaleAbs;
W_foot = 0.06 * footScaleAbs;

% Rotational inertias & damping (consistent with synthesizeControllers.m)
mt     = 0.65 * M;
lt     = 0.35 * zc;
Ipitch = 0.25 * M * zc^2;
Iroll  = 0.20 * M * zc^2;
Iyaw   = 0.12 * M * zc^2;
bpitch = 1.5 * s^4.5;
broll  = 1.5 * s^4.5;
byaw   = 1.2 * s^4.5;
bworld = cfg.simulation.worldDamping;

% Joint inertias, passive damping, and joint limits
% Indices 1..10:  [R_HipP, R_Knee, R_AnkleP, L_HipP, L_Knee, L_AnkleP, R_HipR, R_AnkleR, L_HipR, L_AnkleR]
% Indices 11..12: [R_HipY, L_HipY] (always allocated when any extended DOF active; locked if !enableYaw)
% Indices 13..14: [R_AnkleY, L_AnkleY] (when enableAnkleYaw || enableToe)
% Indices 15..16: [R_ToeP, L_ToeP] (when enableToe)
hasExtDofs = enableYaw || enableAnkleYaw || enableToe;
nDofs = 10 + 2 * double(enableYaw) + 2 * double(enableAnkleYaw) + 2 * double(enableToe);
% Use canonical slot mapping when extended DOFs are enabled so indices stay consistent
idxHipY   = [];
idxAnkY   = [];
idxToe    = [];
nextIdx   = 11;
if enableYaw
    idxHipY = [nextIdx, nextIdx + 1];
    nextIdx = nextIdx + 2;
end
if enableAnkleYaw
    idxAnkY = [nextIdx, nextIdx + 1];
    nextIdx = nextIdx + 2;
end
if enableToe
    idxToe = [nextIdx, nextIdx + 1];
end

J_base = [0.45; 0.25; 0.08; 0.45; 0.25; 0.08; 0.30; 0.08; 0.30; 0.08] * (s^5);
J_ext = [];
if enableYaw,      J_ext = [J_ext; 0.25 * (s^5); 0.25 * (s^5)]; end
if enableAnkleYaw, J_ext = [J_ext; 0.08 * (s^5); 0.08 * (s^5)]; end
if enableToe,      J_ext = [J_ext; 0.03 * (s^5); 0.03 * (s^5)]; end
J_joint = [J_base; J_ext];
b_joint = 2.5 * (s^4.5) * ones(nDofs, 1);
if ~isempty(idxToe)
    b_joint(idxToe) = max(cfg.controller.toeDamping, 0.4 * s^4.5);
end
K_lock  = 3000.0 * cfg.sizing.torqueScale;
D_lock  = 40.0 * (s^4.5);
K_lim   = 1.0e4 * cfg.sizing.torqueScale;
D_lim   = 10.0 * (s^4.5);

jl = cfg.jointLimits;
qMin10 = deg2rad([ ...
    jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit; ...
    jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit; ...
    jl.hipRollLowerLimit;    jl.ankleRollLowerLimit; ...
    jl.hipRollLowerLimit;    jl.ankleRollLowerLimit]);
qMax10 = deg2rad([ ...
    jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit; ...
    jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit; ...
    jl.hipRollUpperLimit;    jl.ankleRollUpperLimit; ...
    jl.hipRollUpperLimit;    jl.ankleRollUpperLimit]);
Tmax10 = [ ...
    cfg.torqueLimits.hipFrontal; cfg.torqueLimits.knee; cfg.torqueLimits.ankle; ...
    cfg.torqueLimits.hipFrontal; cfg.torqueLimits.knee; cfg.torqueLimits.ankle; ...
    cfg.torqueLimits.hipRoll;    cfg.torqueLimits.ankleRoll; ...
    cfg.torqueLimits.hipRoll;    cfg.torqueLimits.ankleRoll];

qMin = qMin10;
qMax = qMax10;
Tmax_vec = Tmax10;
if enableYaw
    if isfield(jl, 'hipYawLowerLimit')
        yawLim = deg2rad([jl.hipYawLowerLimit, jl.hipYawUpperLimit]);
    else
        yawLim = deg2rad([-25, 25]);
    end
    if isfield(cfg.torqueLimits, 'hipYaw')
        tMaxYaw = cfg.torqueLimits.hipYaw;
    else
        tMaxYaw = 50.0 * (s^4);
    end
    qMin     = [qMin; yawLim(1); yawLim(1)];
    qMax     = [qMax; yawLim(2); yawLim(2)];
    Tmax_vec = [Tmax_vec; tMaxYaw; tMaxYaw];
end
if enableAnkleYaw
    if isfield(jl, 'ankleYawLowerLimit')
        ayLim = deg2rad([jl.ankleYawLowerLimit, jl.ankleYawUpperLimit]);
    else
        ayLim = deg2rad([-20, 20]);
    end
    tMaxAy = 35.0 * (s^4);
    if isfield(cfg.torqueLimits, 'ankleYaw'), tMaxAy = cfg.torqueLimits.ankleYaw; end
    qMin     = [qMin; ayLim(1); ayLim(1)];
    qMax     = [qMax; ayLim(2); ayLim(2)];
    Tmax_vec = [Tmax_vec; tMaxAy; tMaxAy];
end
if enableToe
    if isfield(jl, 'toeLowerLimit')
        toeLim = deg2rad([jl.toeLowerLimit, jl.toeUpperLimit]);
    else
        toeLim = deg2rad([-20, 45]);
    end
    tMaxToe = 30.0 * (s^4);
    if isfield(cfg.torqueLimits, 'toe'), tMaxToe = cfg.torqueLimits.toe; end
    qMin     = [qMin; toeLim(1); toeLim(1)];
    qMax     = [qMax; toeLim(2); toeLim(2)];
    Tmax_vec = [Tmax_vec; tMaxToe; tMaxToe];
end
dofIdx = struct('enableYaw', enableYaw, 'enableAnkleYaw', enableAnkleYaw, ...
    'enableToe', enableToe, 'hasExtDofs', hasExtDofs, ...
    'hipY', idxHipY, 'ankY', idxAnkY, 'toe', idxToe);

% Actuator / SEA / VSA / Hydraulic / Pneumatic parameters
N_gear = cfg.actuator.gearRatio;
Kt     = cfg.actuator.Kt;
Ke     = cfg.actuator.Ke;
Ra     = cfg.actuator.Ra;
Vmax   = cfg.actuator.Vmax;
Imax   = cfg.actuator.Imax;
Jref   = max(cfg.actuator.Jrotor * N_gear^2, 1e-4);
bRotor = cfg.actuator.bRotor;
bRef   = bRotor * N_gear^2;
eta    = max(cfg.actuator.etaGear, 0.1);
Ksea   = cfg.actuator.seaStiffness;
Dsea   = cfg.actuator.seaDamping;

hydCfg  = extractHydraulicParams(cfg, s);
pneuCfg = extractPneumaticParams(cfg, s);
hydCtrl = extractHydraulicCtrl(cfg, s);
pneuCtrl = extractPneumaticCtrl(cfg, s);

% Sensor noise, bias, quantization & delay parameters
enableNoise = cfg.sensors.enableNoise > 0.5;
imuBiasAcc  = 0.0;
imuBiasGyro = 0.0;
if isfield(cfg.sensors, 'imuBiasAccel_mps2'), imuBiasAcc  = double(cfg.sensors.imuBiasAccel_mps2); end
if isfield(cfg.sensors, 'imuBiasGyro_radps'), imuBiasGyro = double(cfg.sensors.imuBiasGyro_radps); end
if isfield(cfg.sensors, 'quantBits'),         quantBits   = round(double(cfg.sensors.quantBits)); end
if isfield(cfg.sensors, 'sensorDelaySteps'),  sensDelayIn = round(double(cfg.sensors.sensorDelaySteps)); else, sensDelayIn = 0; end
sensDelaySteps = max(0, sensDelayIn);
hasSensorImpairment = enableNoise || abs(imuBiasAcc) > 0 || abs(imuBiasGyro) > 0 || quantBits > 0 || sensDelaySteps > 0;
if enableNoise
    rngStream = RandStream('mt19937ar', 'Seed', cfg.sensors.noiseSeed);
else
    rngStream = [];
end

%% 3. Initial states
q0_10 = deg2rad([-30; 30; -10; -30; 30; -10; 0; 0; 0; 0]);
q0    = [q0_10; zeros(nDofs - 10, 1)];
q      = q0;
qd     = zeros(nDofs, 1);
thetaM = q0;
omegaM = zeros(nDofs, 1);
% Hydraulic chamber pressure state (Pa) and Pneumatic agonist/antagonist pressures (Pa)
hydP   = zeros(nDofs, 1);
pneuP  = 0.35 * pneuCfg.supplyPressure_Pa * ones(nDofs, 2);

% Torso & CoM states
y0   = 0.2674 * s;
y    = y0;
vy   = 0.0;
xLat = 0.0;
vx   = 0.0;
dz   = 0.0;
vz   = 0.0;

qx = deg2rad(-3.0) + 0.35 * slopeRad;
qy = 0.0;
qz = 0.0;
wx = 0.0;
wy = 0.0;
wz = 0.0;

h0_leg = L_thigh * cos(q0(1)) + L_shank * cos(q0(1) + q0(2));

xStepAnchor = 0.0;
cR_prev = 1.0;
cL_prev = 0.0;

% Sensor delay ring buffers and EMA denoiser state for noisy RL observations
torsoRing = repmat([qx; qy; qz; wx; wy; wz; xLat; dz; vx; vy; vz], 1, max(1, sensDelaySteps + 1));
jointRing = repmat([q; qd], 1, max(1, sensDelaySteps + 1));
rlObsFilt = [];

% Stateflow Task Supervisor internal state
sfState = struct( ...
    'taskState',    1.0, ...
    'speedScale',   1.0, ...
    'crouchOffset', 0.0, ...
    'tEnter',       0.0, ...
    'cycleDone',    0.0);

% ControlLaw & Adaptive CPG persistent-equivalent state
ctrlState = struct( ...
    'spFilt',     1.0, ...
    'crFilt',     0.0, ...
    'yStopRef',   y0, ...
    'prevTask',   1.0, ...
    'prevTauCmd', []);
prevAct  = zeros(6, 1);
cpgState = [];
cpgInfo  = struct();

% RewardAndDone stall tracking
walkStartTime   = 0.0;
prevTaskForDone = 1.0;
delaySteps      = max(1, round(cfg.stoppingCriteria.timeoutTime / Ts));
yHist           = y0 * ones(nSteps, 1);

%% 4. Pre-allocate logging arrays
log_qx        = zeros(nSteps, 1);
log_qy        = zeros(nSteps, 1);
log_qz        = zeros(nSteps, 1);
log_xLat      = zeros(nSteps, 1);
log_dz        = zeros(nSteps, 1);
log_yPos      = zeros(nSteps, 1);
log_pMech     = zeros(nSteps, 1);
log_pElec     = zeros(nSteps, 1);
log_tau       = zeros(nSteps, nDofs);
log_curr      = zeros(nSteps, nDofs);
log_task      = zeros(nSteps, 1);
log_rew       = zeros(nSteps, 1);
log_done      = zeros(nSteps, 1);
log_q         = zeros(nSteps, nDofs);
log_qd        = zeros(nSteps, nDofs);
log_c         = zeros(nSteps, 2);
log_vel       = zeros(nSteps, 3);
log_rates     = zeros(nSteps, 3);
log_zmpX      = zeros(nSteps, 1);
log_zmpY      = zeros(nSteps, 1);
log_zmpMargin = zeros(nSteps, 1);
log_zmpRaw    = zeros(nSteps, 1);
log_xSup      = zeros(nSteps, 1);
log_wEff      = zeros(nSteps, 1);
log_grfLeft   = zeros(nSteps, 3);
log_grfRight  = zeros(nSteps, 3);
log_vsaK      = zeros(nSteps, 1);
log_vsaD      = zeros(nSteps, 1);

omega0   = sqrt(g / zc);
tauAct_k = zeros(nDofs, 1);
I_m_k    = zeros(nDofs, 1);
pMech_k  = 0.0;
pElec_k  = 0.0;

% Initial GRF/ZMP snapshot at t=0
grfRight_k    = [0.0, 0.0, M * g];
grfLeft_k     = [0.0, 0.0, 0.0];
zmpX_k        = 0.0;
zmpY_k        = y0;
zmpMargin_k   = min(W_foot, L_foot);
zmpMarginRaw_k = zmpMargin_k;
xSupCenter_k  = 0.0;
wEff_k        = W_foot;

%% 5. Main discrete-control + continuous-substep simulation loop
kEnd = nSteps;
for k = 1:nSteps
    t = tGrid(k);

    % 5a. Contact detection (geometry + phase tie-breaker)
    hR = L_thigh * cos(qx + q(1)) + L_shank * cos(qx + q(1) + q(2));
    hL = L_thigh * cos(qx + q(4)) + L_shank * cos(qx + q(4) + q(5));
    if ctrlState.spFilt <= 0.15
        cR = 1.0;
        cL = 1.0;
    elseif t < 0.05 * cfg.control.gaitPeriod
        cR = 1.0;
        cL = 0.0;
    else
        if archMode == 1 || archMode == 2
            if cpgMode == 2 && ~isempty(cpgState) && isfield(cpgState, 'phi')
                phaseBias = 0.015 * s * sin(cpgState.phi(1));
            else
                phaseBias = 0.015 * s * sin(2 * pi * t / max(cfg.control.gaitPeriod, 0.2));
            end
        else
            phaseBias = 0.0;
        end
        cR = double((hR + phaseBias) >= hL - 0.008 * s);
        cL = double(hL >= (hR + phaseBias) - 0.008 * s);
        if cR < 0.5 && cL < 0.5
            if (hR + phaseBias) >= hL
                cR = 1.0;
            else
                cL = 1.0;
            end
        end
    end
    contact = [cR; cL];

    % 5b. True torso & joint vectors
    torsoTrue = [qx; qy; qz; wx; wy; wz; xLat; dz; vx; vy; vz];
    jointTrue = [q; qd];

    % 5c. Sensor noise, bias, quantization, and discrete delay
    if hasSensorImpairment
        torsoSample = torsoTrue;
        jointSample = jointTrue;
        if enableNoise
            w = randn(rngStream, 11 + 2 * nDofs, 1);
            posEstStd = 0.003 * s;
            velEstStd = 0.012 * sqrt(s);
            torsoSample = torsoSample + [ ...
                cfg.sensors.imuAngleNoiseStd * w(1:3); ...
                cfg.sensors.imuRateNoiseStd  * w(4:6); ...
                posEstStd * w(7:8); ...
                velEstStd * w(9:11)];
            angNoise = cfg.sensors.angleNoiseStd * w(12:(11 + nDofs));
            velNoise = cfg.sensors.velNoiseStd   * w((12 + nDofs):(11 + 2 * nDofs));
            jointSample = jointSample + [angNoise; velNoise];
        end
        if abs(imuBiasAcc) > 0
            % Accelerometer tilt bias (~ bias / g) on pitch/roll attitude estimate
            attBias = max(-0.15, min(0.15, imuBiasAcc / g));
            torsoSample(1:2) = torsoSample(1:2) + attBias;
        end
        if abs(imuBiasGyro) > 0
            torsoSample(4:6) = torsoSample(4:6) + imuBiasGyro;
        end
        if quantBits > 0
            qLevels = 2^quantBits - 1;
            torsoSample(1:3) = quantizeVal(torsoSample(1:3), 1.0, qLevels);
            torsoSample(4:6) = quantizeVal(torsoSample(4:6), 6.0 / sqrt(s), qLevels);
            jointSample(1:nDofs) = quantizeVal(jointSample(1:nDofs), pi, qLevels);
            jointSample((nDofs+1):(2*nDofs)) = quantizeVal(jointSample((nDofs+1):(2*nDofs)), 12.0 / sqrt(s), qLevels);
        end
        if sensDelaySteps > 0
            torsoRing = [torsoRing(:, 2:end), torsoSample];
            jointRing = [jointRing(:, 2:end), jointSample];
            torsoMeas = torsoRing(:, 1);
            jointMeas = jointRing(:, 1);
        else
            torsoMeas = torsoSample;
            jointMeas = jointSample;
        end
    else
        torsoMeas = torsoTrue;
        jointMeas = jointTrue;
    end

    % 5d. Stateflow-equivalent Task Supervisor
    sfState = stepTaskSupervisor(t, torsoMeas, sfState, cfg);
    taskState    = sfState.taskState;
    speedScale   = sfState.speedScale;
    crouchOffset = sfState.crouchOffset;

    % External push vector at step k (used by Adaptive CPG reflex when active)
    [Fx_step, Fy_step, ~] = samplePushDisturbance(t, cfg);

    % 5e. Multi-architecture ControlLaw (10..16-DOF, Waypoint/Adaptive CPG, 6/10-DOF RL, LQR)
    [tauCmd, tau_p_pure, tau_bal_cmd, prevAct, ctrlState, cpgState, cpgInfo, rlObsFilt] = stepControlLaw( ...
        t, contact, torsoMeas, jointMeas, y, prevAct, taskState, speedScale, crouchOffset, ...
        ctrlState, cpgState, cpgInfo, [Fx_step; Fy_step], cfg, rlWeights, dofIdx, rlObsFilt);

    % Compute VSA adaptive stiffness & damping for this step (if actMode == 4)
    if actMode == 4
        [K_eff, D_eff] = computeVsaParams( ...
            torsoMeas, ctrlState.spFilt, vz, cR, cL, t, Jref, cfg);
    else
        K_eff = Ksea;
        D_eff = Dsea;
    end

    % 5f. Reward & Done check
    yHist(k) = y;
    if k > delaySteps
        yDelay = yHist(k - delaySteps);
    else
        yDelay = y0;
    end
    [rew_k, done_k, walkStartTime, prevTaskForDone] = evalRewardAndDone( ...
        torsoTrue, y, yDelay, pMech_k, t, taskState, walkStartTime, prevTaskForDone, cfg);

    % Record step k outputs
    log_qx(k)        = qx;
    log_qy(k)        = qy;
    log_qz(k)        = qz;
    log_xLat(k)      = xLat;
    log_dz(k)        = dz;
    log_yPos(k)      = y;
    log_pMech(k)     = pMech_k;
    log_pElec(k)     = pElec_k;
    log_tau(k,:)     = tauAct_k.';
    log_curr(k,:)    = I_m_k.';
    log_task(k)      = taskState;
    log_rew(k)       = rew_k;
    log_done(k)      = done_k;
    log_q(k,:)       = q.';
    log_qd(k,:)      = qd.';
    log_c(k,:)       = contact.';
    log_vel(k,:)     = [vx, vy, vz];
    log_rates(k,:)   = [wx, wy, wz];
    log_zmpX(k)      = zmpX_k;
    log_zmpY(k)      = zmpY_k;
    log_zmpMargin(k) = zmpMargin_k;
    log_zmpRaw(k)    = zmpMarginRaw_k;
    log_xSup(k)      = xSupCenter_k;
    log_wEff(k)      = wEff_k;
    log_grfLeft(k,:) = grfLeft_k;
    log_grfRight(k,:)= grfRight_k;
    log_vsaK(k)      = K_eff;
    log_vsaD(k)      = D_eff;

    if done_k > 0.5
        kEnd = k;
        break;
    end
    if k == nSteps
        break;
    end

    % 5g. Sub-stepped continuous plant + actuator integration over [t, t + Ts]
    spEffNow = ctrlState.spFilt;
    if abs(taskState - 4) < 0.5
        cFracNow = min(1.0, max(0.0, ctrlState.crFilt / max(cfg.control.taskSchedule.crouchDepth, 0.05 * s)));
        spEffNow = spEffNow * max(0.0, 1.0 - cFracNow);
    end

    for sub = 1:opts.substeps
        tSub = t + (sub - 1) * dt;

        % External push disturbance (World Fx, Fy, Tz on Trunk)
        [Fx_push, Fy_push, Tz_push] = samplePushDisturbance(tSub, cfg);

        % Actuator & SEA/VSA/Hydraulic/Pneumatic step (sub-stepped 4x for dynamic modes 3..6)
        if actMode >= 3
            nActSub = 4;
            dtAct = dt / nActSub;
            for aSub = 1:nActSub
                [tauAct_k, I_m_k, pMech_k, pElec_k, omegaMdot, hydPdot, pneuPdot] = stepActuator( ...
                    tauCmd, q, qd, thetaM, omegaM, hydP, pneuP, actMode, N_gear, Kt, Ke, Ra, ...
                    Vmax, Imax, bRotor, eta, K_eff, D_eff, Jref, bRef, Tmax_vec, hydCfg, pneuCfg, hydCtrl, pneuCtrl);
                if actMode == 3 || actMode == 4
                    omegaM = omegaM + dtAct * omegaMdot;
                    thetaM = thetaM + dtAct * omegaM;
                elseif actMode == 5
                    hydP = max(-hydCfg.supplyPressure_Pa, min(hydCfg.supplyPressure_Pa, hydP + dtAct * hydPdot));
                elseif actMode == 6
                    pneuP = max(0.0, min(pneuCfg.supplyPressure_Pa, pneuP + dtAct * pneuPdot));
                end
            end
        else
            [tauAct_k, I_m_k, pMech_k, pElec_k, ~, ~, ~] = stepActuator( ...
                tauCmd, q, qd, thetaM, omegaM, hydP, pneuP, actMode, N_gear, Kt, Ke, Ra, ...
                Vmax, Imax, bRotor, eta, K_eff, D_eff, Jref, bRef, Tmax_vec, hydCfg, pneuCfg, hydCtrl, pneuCtrl);
            thetaM = q;
            omegaM = qd;
        end

        % Contact & stance weights at sub-step
        hR_s = L_thigh * cos(qx + q(1)) + L_shank * cos(qx + q(1) + q(2));
        hL_s = L_thigh * cos(qx + q(4)) + L_shank * cos(qx + q(4) + q(5));
        if spEffNow <= 0.15
            cR_s = 1.0; cL_s = 1.0;
        elseif tSub < 0.05 * cfg.control.gaitPeriod
            cR_s = 1.0; cL_s = 0.0;
        else
            if archMode == 1 || archMode == 2
                if cpgMode == 2 && ~isempty(cpgState) && isfield(cpgState, 'phi')
                    phaseBias = 0.015 * s * sin(cpgState.phi(1));
                else
                    phaseBias = 0.015 * s * sin(2 * pi * tSub / max(cfg.control.gaitPeriod, 0.2));
                end
            else
                phaseBias = 0.0;
            end
            cR_s = double((hR_s + phaseBias) >= hL_s - 0.008 * s);
            cL_s = double(hL_s >= (hR_s + phaseBias) - 0.008 * s);
            if cR_s < 0.5 && cL_s < 0.5
                if (hR_s + phaseBias) >= hL_s, cR_s = 1.0; else, cL_s = 1.0; end
            end
        end
        wR_s = cR_s / max(cR_s + cL_s, 1e-6);
        wL_s = cL_s / max(cR_s + cL_s, 1e-6);

        % Joint soft limits & roll-lock stiffness/damping
        tauLim   = zeros(nDofs, 1);
        overMax  = q > qMax;
        underMin = q < qMin;
        tauLim(overMax)  = -K_lim * (q(overMax)  - qMax(overMax))  - D_lim * qd(overMax);
        tauLim(underMin) = -K_lim * (q(underMin) - qMin(underMin)) - D_lim * qd(underMin);

        K_diag = zeros(nDofs, 1);
        D_diag = b_joint;
        if ~enableRoll
            K_diag(7:10) = K_lock;
            D_diag(7:10) = D_diag(7:10) + D_lock;
        end

        % Semi-implicit joint update (stance joints carry coupled body inertia)
        J_eff = J_joint;
        J_eff([1 2 3 7 8])  = J_eff([1 2 3 7 8])  + wR_s * [6.0; 3.0; 2.0; 10.0; 4.0] * (s^5);
        J_eff([4 5 6 9 10]) = J_eff([4 5 6 9 10]) + wL_s * [6.0; 3.0; 2.0; 10.0; 4.0] * (s^5);
        if enableYaw
            J_eff(idxHipY(1)) = J_eff(idxHipY(1)) + wR_s * 3.0 * (s^5);
            J_eff(idxHipY(2)) = J_eff(idxHipY(2)) + wL_s * 3.0 * (s^5);
        end
        if enableAnkleYaw
            J_eff(idxAnkY(1)) = J_eff(idxAnkY(1)) + wR_s * 1.5 * (s^5);
            J_eff(idxAnkY(2)) = J_eff(idxAnkY(2)) + wL_s * 1.5 * (s^5);
        end
        if enableToe
            % Compliant passive/active toe spring-damper
            K_diag(idxToe) = K_diag(idxToe) + cfg.controller.toeStiffness;
            D_diag(idxToe) = D_diag(idxToe) + cfg.controller.toeDamping;
            J_eff(idxToe(1)) = J_eff(idxToe(1)) + wR_s * 0.4 * (s^5);
            J_eff(idxToe(2)) = J_eff(idxToe(2)) + wL_s * 0.4 * (s^5);
        end
        denomJ = J_eff + dt * D_diag + (dt^2) * K_diag;
        rhs_qd = J_eff .* qd + dt * (tauAct_k + tauLim - K_diag .* q);
        qd = rhs_qd ./ denomJ;
        q  = q + dt * qd;

    % Actuated balance fraction (reflects motor/SEA/VSA/Hyd/Pneu limits & lag)
        tauBalAct = tauAct_k - [tau_p_pure; zeros(nDofs - 6, 1)];
        balScale  = ones(nDofs, 1);
        nz = abs(tauCmd) > 1e-3;
        balScale(nz) = max(-0.5, min(1.5, tauAct_k(nz) ./ tauCmd(nz)));
        tauBalEff = tau_bal_cmd .* balScale;
        if actMode == 3 || actMode == 4
            tauBalEff = 0.35 * tauBalEff + 0.65 * tauBalAct;
        elseif actMode >= 5
            tauBalEff = 0.85 * tauBalEff + 0.15 * tauBalAct;
        end

        % Swing-leg lateral foot placement on heel-strike
        rStrike = (cR_s > 0.5) && (cR_prev < 0.5);
        lStrike = (cL_s > 0.5) && (cL_prev < 0.5);
        if enableRoll
            if spEffNow > 0.15
                if archMode == 2 || archMode == 4
                    if (rStrike && ~lStrike) || (lStrike && ~rStrike)
                        swingGainPlant = min(1.0, spEffNow + 0.35 * double(abs(taskState - 4) < 0.5));
                        if rStrike
                            jIdx = 7;
                        else
                            jIdx = 9;
                        end
                        rollAuth = max(0.35, min(1.0, 1.0 - 0.55 * abs(tauCmd(jIdx) - tauAct_k(jIdx)) / Tmax_vec(jIdx)));
                        dxCap = (0.28 * xLat + 1.15 * (vx / omega0)) * swingGainPlant * rollAuth;
                        xStepAnchor = xLat + dxCap;
                    end
                elseif archMode == 3 && has10DofRl
                    if (rStrike && ~lStrike) || (lStrike && ~rStrike)
                        if rStrike
                            jIdx = 7;
                        else
                            jIdx = 9;
                        end
                        % 10-DOF RL policy places swing foot via hip roll kinematics
                        xStepAnchor = xLat + L_leg * sin(q(jIdx));
                    end
                else
                    if (rStrike && ~lStrike) || (lStrike && ~rStrike)
                        xStepAnchor = xLat;
                    end
                end
            else
                % Double-support stopping/crouching: plant feet cleanly under CoM
                xStepAnchor = xStepAnchor + min(1.0, 3.0 * dt / sqrt(s)) * (xLat - xStepAnchor);
            end
        else
            xStepAnchor = 0.0;
        end
        cR_prev = cR_s;
        cL_prev = cL_s;

        % Bound step placement within physical leg reach
        xStepAnchor = max(xLat - 0.42 * L_leg, min(xLat + 0.42 * L_leg, xStepAnchor));

        % Gait rhythmic sagittal & lateral perturbations
        T_gait    = max(cfg.control.gaitPeriod, 0.2);
        omegaGait = 2 * pi / T_gait;
        if spEffNow > 0.15
            tauGaitPitch = 3.5 * (s^4) * sin(2 * omegaGait * tSub);
            tauGaitRoll  = 1.6 * (s^4) * sin(omegaGait * tSub);
            xGaitSway    = 0.012 * s * (cR_s - cL_s);
        else
            tauGaitPitch = 0.0;
            tauGaitRoll  = 0.0;
            xGaitSway    = 0.0;
        end

        % Sagittal dynamics: torso pitch flywheel + slope gravity + toe push-off + braking
        tauSagControl = (tauBalEff(1) + tauBalEff(4)) / 0.28 + ...
                        (tauBalEff(3) + tauBalEff(6)) / 0.32;
        if enableToe
            tauToePush = 0.35 * (tauAct_k(idxToe(1)) * wR_s + tauAct_k(idxToe(2)) * wL_s);
            L_footSag  = L_foot + 0.045 * footScaleAbs;
        else
            tauToePush = 0.0;
            L_footSag  = L_foot;
        end
        tauSagFoot = -M * g * max(-L_footSag, min(L_footSag, 0.15 * L_leg * (qx - deg2rad(-3.0))));
        if archMode == 1 || archMode == 3
            tauSagPosture = -0.85 * mt * g * lt * (qx - deg2rad(-3.0));
        else
            tauSagPosture = 0.0;
        end
        tauPitchPush = 0.35 * zc * Fy_push;
        qx_dd = (mt * g * lt * (qx - deg2rad(-3.0)) - (bpitch + bworld) * wx + ...
                 0.42 * tauSagControl + tauSagFoot + tauSagPosture + tauGaitPitch + tauPitchPush) / Ipitch;

        % Sagittal forward velocity & position (with slope gravity and active STOPPING braking)
        if archMode == 3 || archMode == 4
            vStrideBase = 1.05 * cfg.task.nominalSpeed;
        else
            vStrideBase = 0.96 * cfg.task.nominalSpeed;
        end
        legActivity = 0.5 * (abs(qd(1)) + abs(qd(4))) * L_thigh;
        if abs(taskState - 2) < 0.5 || abs(taskState - 3) < 0.5
            % Active capture-point & foot-braking stops velocity cleanly to ~0 m/s
            vGaitTarget = 0.0;
            kBrakeVy    = 5.5 * M / sqrt(s);
            F_stopBrake = -0.35 * kBrakeVy * vy;
        else
            vGaitTarget = spEffNow * (0.78 * vStrideBase + 0.35 * min(1.5 * cfg.task.nominalSpeed, legActivity));
            kBrakeVy    = 2.8 * M / sqrt(s);
            F_stopBrake = 0.0;
        end
        % Terrain slope gravity along forward y (+slopeRad is uphill -> opposes +vy)
        F_slope_y = -M * g * sin(slopeRad);
        % Uphill pitch/ankle feedforward assists climbing
        F_slopeFF = M * g * sin(slopeRad) * (1.0 - 0.15 * double(abs(taskState - 2) < 0.5)) + ...
                    0.25 * tauToePush / max(zc, 0.1);
        F_drive_y = kBrakeVy * (vGaitTarget - vy) + F_stopBrake - ...
                    0.45 * M * g * (qx - spEffNow * deg2rad(-3.0)) - ...
                    0.35 * (tauBalEff(3) + tauBalEff(6)) / zc + F_slopeFF;
        F_tract_max = cfg.contact.staticFriction * M * g * cos(slopeRad);
        F_drive_y   = max(-F_tract_max, min(F_tract_max, F_drive_y));
        vy_dd = (F_drive_y + F_slope_y - bworld * vy + Fy_push) / M;

        % Lateral dynamics: 3D LIPM + torso roll flywheel + foot support polygon + turn centripetal coupling
        if enableRoll
            tauLatControl = (tauBalEff(7) + tauBalEff(9)) / 0.70;
            tauAnkR_eff   = (tauBalEff(8) + tauBalEff(10));
            if cR_s > 0.5 && cL_s > 0.5
                W_eff = W_foot + 0.85 * W_hip;
            else
                W_eff = W_foot;
            end
            xZMP_roll   = max(-W_eff, min(W_eff, 1.35 * (xLat - xStepAnchor) - 1.20 * tauAnkR_eff / (M * g)));
            xCoP        = xStepAnchor + xZMP_roll + xGaitSway;
            tauLatReact = 0.40 * tauLatControl + 0.30 * tauAnkR_eff;
        else
            W_eff        = W_foot;
            xZMP_passive = max(-W_foot, min(W_foot, 1.35 * xLat));
            xCoP         = xZMP_passive + xGaitSway;
            tauLatReact  = 0.0;
        end

        tauFootRoll = -M * g * max(-W_foot, min(W_foot, 0.35 * (xLat - xCoP) + 0.75 * zc * qy));
        tauRollPush = 0.42 * zc * Fx_push;
        qy_dd = (mt * g * lt * qy - (broll + bworld) * wy + ...
                 tauLatReact + tauFootRoll + tauGaitRoll + tauRollPush) / Iroll;

        F_lipm_x = M * (g / zc) * (xLat - xCoP);
        vx_dd    = (F_lipm_x - bworld * vx + Fx_push) / M;

        % Torso yaw coupling (12-DOF Hip Yaw + optional 14-DOF Ankle Yaw + steering command)
        tauYawAct = 0.0;
        if enableYaw
            tauYawAct = tauYawAct + 0.55 * (tauAct_k(idxHipY(1)) + tauAct_k(idxHipY(2)));
        end
        if enableAnkleYaw
            tauYawAct = tauYawAct + 0.45 * (tauAct_k(idxAnkY(1)) + tauAct_k(idxAnkY(2)));
        end
        qzRefSub = turnRateCmd * tSub;
        tauYawCoup = 0.012 * (tauAct_k(1) - tauAct_k(4)) + 0.03 * s * Fx_push + ...
                     Tz_push + tauYawAct - 18.0 * (s^4) * (qz - qzRefSub);
        qz_dd      = (tauYawCoup - (byaw + bworld) * (wz - turnRateCmd)) / Iyaw;

        % Vertical CoM height (stance leg geometry + crouch offset + terrain roughness)
        hStance  = wR_s * hR_s + wL_s * hL_s;
        dzRough  = 0.0;
        if terrainRoughness > 0.0
            % Deterministic multi-harmonic spatial terrain profile y -> delta_z(y)
            kFreq = 2.0 * pi / max(0.85 * s, 0.1);
            dzRough = terrainRoughness * (0.65 * sin(kFreq * y + terrainSeed) + ...
                                          0.35 * cos(1.7 * kFreq * y + 0.5 * terrainSeed));
        end
        dzTarget = 0.55 * (hStance - h0_leg) - 0.85 * ctrlState.crFilt + dzRough;
        if spEffNow > 0.15
            dzTarget = dzTarget - 0.018 * s * abs(sin(omegaGait * tSub));
        end
        Kz_vert = 4500.0 * (s^2);
        Dz_vert = 650.0  * (s^2.5);
        vz_dd   = (Kz_vert * (dzTarget - dz) - (Dz_vert + bworld) * vz) / M;

        % Semi-implicit Euler integration of CoM & torso attitude
        wx = wx + dt * qx_dd;
        wy = wy + dt * qy_dd;
        wz = wz + dt * qz_dd;
        qx = qx + dt * wx;
        qy = qy + dt * wy;
        qz = qz + dt * wz;

        vx = vx + dt * vx_dd;
        vy = vy + dt * vy_dd;
        vz = vz + dt * vz_dd;
        xLat = xLat + dt * vx;
        y    = y    + dt * vy;
        dz   = dz   + dt * vz;

        % Continuous 3D GRF (rotated by terrain slope) and unclipped physical ZMP
        Fz_tot = max(0.0, M * (g * cos(slopeRad) + vz_dd));
        Fx_grf = M * vx_dd - Fx_push;
        Fy_grf = M * vy_dd - Fy_push - F_slope_y;
        grfRight_k = [wR_s * Fx_grf, wR_s * Fy_grf, wR_s * Fz_tot];
        grfLeft_k  = [wL_s * Fx_grf, wL_s * Fy_grf, wL_s * Fz_tot];

        % True unclipped LIPM+flywheel ZMP computed from CoM acceleration & ankle/torso moments
        zmpX_raw = xLat - (zc / max(g + vz_dd, 0.5 * g)) * vx_dd - ...
                   (Iroll * qy_dd) / max(Fz_tot, 1.0);
        zmpY_raw = y    - (zc / max(g + vz_dd, 0.5 * g)) * vy_dd + ...
                   (Ipitch * qx_dd) / max(Fz_tot, 1.0);

        if enableRoll
            xSupCenter_k = xStepAnchor + xGaitSway;
        else
            xSupCenter_k = xGaitSway;
        end
        wEff_k = W_eff;

        latMarginRaw = W_eff - abs(zmpX_raw - xSupCenter_k);
        sagMarginRaw = L_footSag - abs(zmpY_raw - y);
        zmpMarginRaw_k = min(latMarginRaw, sagMarginRaw);

        % Clamped CoP for legacy zmpX/zmpY/zmpMargin signals, while preserving raw ZMP margin
        zmpX_k = xCoP;
        zmpY_k = y + max(-L_footSag, min(L_footSag, zmpY_raw - y));
        zmpMargin_k = zmpMarginRaw_k;
    end
end

%% 6. Trim to actual survival length (early stop support)
idx  = 1:kEnd;
tOut = tGrid(idx);

logsout = struct();
logsout.torsoPitch           = timeseries(log_qx(idx),        tOut, 'Name', 'torsoPitch');
logsout.torsoRoll            = timeseries(log_qy(idx),        tOut, 'Name', 'torsoRoll');
logsout.torsoYaw             = timeseries(log_qz(idx),        tOut, 'Name', 'torsoYaw');
logsout.lateralPosition      = timeseries(log_xLat(idx),      tOut, 'Name', 'lateralPosition');
logsout.verticalDisplacement = timeseries(log_dz(idx),        tOut, 'Name', 'verticalDisplacement');
logsout.forwardPosition      = timeseries(log_yPos(idx),      tOut, 'Name', 'forwardPosition');
logsout.mechPower            = timeseries(log_pMech(idx),     tOut, 'Name', 'mechPower');
logsout.elecPower            = timeseries(log_pElec(idx),     tOut, 'Name', 'elecPower');
logsout.jointTorques         = timeseries(log_tau(idx,:),     tOut, 'Name', 'jointTorques');
logsout.motorCurrents        = timeseries(log_curr(idx,:),    tOut, 'Name', 'motorCurrents');
logsout.taskState            = timeseries(log_task(idx),      tOut, 'Name', 'taskState');
logsout.reward               = timeseries(log_rew(idx),       tOut, 'Name', 'reward');
logsout.isdone               = timeseries(log_done(idx),      tOut, 'Name', 'isdone');
logsout.zmpX                 = timeseries(log_zmpX(idx),      tOut, 'Name', 'zmpX');
logsout.zmpY                 = timeseries(log_zmpY(idx),      tOut, 'Name', 'zmpY');
logsout.zmpMargin            = timeseries(log_zmpMargin(idx), tOut, 'Name', 'zmpMargin');
logsout.zmpMarginRaw         = timeseries(log_zmpRaw(idx),    tOut, 'Name', 'zmpMarginRaw');
logsout.grfLeft              = timeseries(log_grfLeft(idx,:), tOut, 'Name', 'grfLeft');
logsout.grfRight             = timeseries(log_grfRight(idx,:),tOut, 'Name', 'grfRight');

simOut = struct();
simOut.tout    = tOut;
simOut.yout    = log_rew(idx);
simOut.logsout = logsout;

meta = struct( ...
    'jointAngles',     log_q(idx,:), ...
    'jointVelocities', log_qd(idx,:), ...
    'footContact',     log_c(idx,:), ...
    'torsoVelocity',   log_vel(idx,:), ...
    'torsoRates',      log_rates(idx,:), ...
    'zmpX',            log_zmpX(idx), ...
    'zmpY',            log_zmpY(idx), ...
    'zmpMargin',       log_zmpMargin(idx), ...
    'zmpMarginRaw',    log_zmpRaw(idx), ...
    'zmpMarginMin_m',  min(log_zmpMargin(idx)), ...
    'zmpMarginRawMin_m', min(log_zmpRaw(idx)), ...
    'xSupCenter',      log_xSup(idx), ...
    'supportHalfWidth',log_wEff(idx), ...
    'grfLeft',         log_grfLeft(idx,:), ...
    'grfRight',        log_grfRight(idx,:), ...
    'omega0',          omega0, ...
    'substeps',        opts.substeps);
if enableYaw
    meta.hipYawAngles     = log_q(idx, idxHipY);
    meta.hipYawVelocities = log_qd(idx, idxHipY);
end
if enableAnkleYaw
    meta.ankleYawAngles     = log_q(idx, idxAnkY);
    meta.ankleYawVelocities = log_qd(idx, idxAnkY);
end
if enableToe
    meta.toeAngles     = log_q(idx, idxToe);
    meta.toeVelocities = log_qd(idx, idxToe);
end
if actMode == 4
    meta.vsaStiffness = log_vsaK(idx);
    meta.vsaDamping   = log_vsaD(idx);
end
simOut.meta = meta;

end

%% ========================================================================
function rlWeights = loadRlWeights(userWeights, cfg, enableRoll)
    persistent cacheMap
    if isempty(cacheMap)
        cacheMap = containers.Map('KeyType', 'char', 'ValueType', 'any');
    end
    if ~isempty(userWeights)
        rlWeights = userWeights;
        return;
    end

    thisDir  = fileparts(mfilename('fullpath'));
    repoRoot = fileparts(fileparts(thisDir));

    if enableRoll && isfield(cfg.control, 'rl10WeightsPath') && ...
            ~isempty(cfg.control.rl10WeightsPath) && exist(cfg.control.rl10WeightsPath, 'file') == 2
        matPath = cfg.control.rl10WeightsPath;
    elseif isfield(cfg.control, 'rlWeightsPath') && ...
            ~isempty(cfg.control.rlWeightsPath) && exist(cfg.control.rlWeightsPath, 'file') == 2
        matPath = cfg.control.rlWeightsPath;
    else
        default10 = fullfile(repoRoot, 'models', 'rl_actor_10dof_weights.mat');
        default6  = fullfile(repoRoot, 'models', 'rl_actor_weights.mat');
        if enableRoll && exist(default10, 'file') == 2
            matPath = default10;
        else
            matPath = default6;
        end
    end

    if exist(matPath, 'file') ~= 2
        error('humanoid:simulateReducedOrder:MissingRLWeights', ...
            'RL weights file not found: %s', matPath);
    end

    info = dir(matPath);
    stamp = 0.0;
    if ~isempty(info)
        stamp = info(1).datenum;
    end
    if isKey(cacheMap, matPath)
        entry = cacheMap(matPath);
        if entry.datenum == stamp
            rlWeights = entry.weights;
            return;
        end
    end
    S = load(matPath, 'rlWeights');
    rlWeights = S.rlWeights;
    cacheMap(matPath) = struct('datenum', stamp, 'weights', rlWeights);
end

%% ========================================================================
function [Fx, Fy, Tz] = samplePushDisturbance(tQuery, cfg)
    if cfg.disturbance.enable > 0.5 && ...
       tQuery >= cfg.disturbance.tStart && ...
       tQuery <= (cfg.disturbance.tStart + cfg.disturbance.duration)
        Fx = cfg.disturbance.Fx;
        Fy = cfg.disturbance.Fy;
        if isfield(cfg.disturbance, 'Tz')
            Tz = cfg.disturbance.Tz;
        else
            Tz = 0.0;
        end
    else
        Fx = 0.0;
        Fy = 0.0;
        Tz = 0.0;
    end
end

%% ========================================================================
function [K_vsa, D_vsa] = computeVsaParams(torsoMeas, spFilt, vz, cR, cL, t, Jref, cfg)
    s = max(cfg.sizing.scale, 1e-3);
    rtScale = sqrt(s);
    qx = torsoMeas(1);
    qy = torsoMeas(2);
    xLat = torsoMeas(7);
    vx = torsoMeas(9);
    vy = torsoMeas(10);

    vsa = cfg.control.vsa;
    comErr = hypot(xLat / s, qx - deg2rad(-3.0)) + abs(qy);
    velErr = hypot(vx / rtScale, (vy - spFilt * cfg.task.nominalSpeed) / rtScale);
    impactFlag = double(abs(vz) > 0.15 * rtScale || (cR > 0.5 && cL > 0.5 && t > 0.1));

    modArg = 1.5 * vsa.kComErrGain * s * comErr + ...
             1.2 * vsa.kVelErrGain * rtScale * velErr + ...
             0.4 * vsa.kImpactGain * impactFlag;
    modFrac = tanh(modArg);

    kNomLow = 0.85 * vsa.kNom;
    K_vsa = kNomLow + (vsa.kMax - kNomLow) * modFrac;
    K_vsa = max(vsa.kMin, min(vsa.kMax, K_vsa));

    D_raw = 2.0 * vsa.dampingRatioTarget * sqrt(Jref * K_vsa);
    D_vsa = max(vsa.dMin, min(vsa.dMax, D_raw));
end

%% ========================================================================
function sf = stepTaskSupervisor(t, torsoMeas, sf, cfg)
    enableTask = cfg.control.enableStateflowTask > 0.5;
    if ~enableTask
        sf.taskState    = 1.0;
        sf.speedScale   = 1.0;
        sf.crouchOffset = 0.0;
        return;
    end

    scale        = max(cfg.sizing.scale, 1e-3);
    rtScale      = sqrt(scale);
    tStop        = cfg.control.taskSchedule.tStop;
    tCrouch      = cfg.control.taskSchedule.tCrouch;
    tRecover     = cfg.control.taskSchedule.tRecover;
    crouchDepth  = cfg.control.taskSchedule.crouchDepth;

    qx = torsoMeas(1);
    qy = torsoMeas(2);
    vx = torsoMeas(9);
    vy = torsoMeas(10);

    switch sf.taskState
        case 1 % WALK
            if t > 0.8 * rtScale && (max(abs(qx), abs(qy)) > 0.22 || abs(vx) > 0.45 * rtScale)
                sf.taskState    = 4.0;
                sf.speedScale   = 1.0;
                sf.crouchOffset = 0.0;
                sf.tEnter       = t;
            elseif sf.cycleDone < 0.5 && t >= tStop
                sf.taskState    = 2.0;
                sf.speedScale   = 0.0;
                sf.crouchOffset = 0.0;
                sf.tEnter       = t;
            end
        case 2 % STOPPING
            settled = (t - sf.tEnter) >= 0.8 * rtScale && ...
                      abs(vy) < 0.03 * rtScale && ...
                      abs(vx) < 0.08 * rtScale && ...
                      max(abs(qx), abs(qy)) < 0.08;
            if (t >= tCrouch && (t - sf.tEnter) >= 0.4 * rtScale) || settled
                sf.taskState    = 3.0;
                sf.speedScale   = 0.0;
                sf.crouchOffset = crouchDepth;
                sf.tEnter       = t;
            end
        case 3 % CROUCH
            if t >= tRecover || max(abs(qx), abs(qy)) > 0.26
                sf.cycleDone    = 1.0;
                sf.taskState    = 4.0;
                sf.speedScale   = 1.0;
                sf.crouchOffset = 0.0;
                sf.tEnter       = t;
            end
        case 4 % RECOVER
            settledRec = ((t - sf.tEnter) >= 1.5 * rtScale && ...
                          max(abs(qx), abs(qy)) < 0.12 && abs(vx) < 0.20 * rtScale) || ...
                         (t - sf.tEnter) >= 3.0 * rtScale;
            if settledRec
                sf.taskState    = 1.0;
                sf.speedScale   = 1.0;
                sf.crouchOffset = 0.0;
                sf.tEnter       = t;
            end
    end
end

%% ========================================================================
function [tauCmd, tau_p, tauBalFull, rlActOut, ctrlState, cpgState, cpgInfo, rlObsFilt] = stepControlLaw( ...
        t, contact, torso, joint, yPos, prevAct, taskState, speedScale, crouchOffset, ...
        ctrlState, cpgState, cpgInfo, pushForce, cfg, rlWeights, dofIdx, rlObsFilt)

    archMode     = cfg.control.archMode;
    enableRoll   = cfg.dofs.enableRoll;
    enableYaw    = dofIdx.enableYaw;
    enableAnkYaw = dofIdx.enableAnkleYaw;
    enableToe    = dofIdx.enableToe;
    gaitPeriod   = cfg.control.gaitPeriod;
    scale        = max(cfg.sizing.scale, 1e-3);
    nominalSpeed = cfg.task.nominalSpeed;
    Ts           = max(cfg.simulation.Ts, 1e-4);
    crouchDepth  = max(cfg.control.taskSchedule.crouchDepth, 0.05 * scale);
    zc           = max(cfg.sizing.nominalComHeight_m, 0.10 * scale);
    rtScale      = sqrt(scale);
    wp           = cfg.control.waypoints.value;
    cpgMode      = 1;
    if isfield(cfg.control, 'cpgMode')
        cpgMode = cfg.control.cpgMode;
    end
    slopeRad = 0.0;
    if isfield(cfg, 'terrain') && isfield(cfg.terrain, 'slopeRad')
        slopeRad = double(cfg.terrain.slopeRad);
    end
    turnRateCmd = 0.0;
    if isfield(cfg, 'task') && isfield(cfg.task, 'turnRateCmd_radps')
        turnRateCmd = double(cfg.task.turnRateCmd_radps);
    end

    jl = cfg.jointLimits;
    L_p_deg = [jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit; ...
               jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit];
    U_p_deg = [jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit; ...
               jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit];
    L_r = deg2rad([jl.hipRollLowerLimit; jl.ankleRollLowerLimit; ...
                   jl.hipRollLowerLimit; jl.ankleRollLowerLimit]);
    U_r = deg2rad([jl.hipRollUpperLimit; jl.ankleRollUpperLimit; ...
                   jl.hipRollUpperLimit; jl.ankleRollUpperLimit]);

    Kp_p = [cfg.controller.hipFrontalStiffness; cfg.controller.kneeStiffness; cfg.controller.ankleStiffness; ...
            cfg.controller.hipFrontalStiffness; cfg.controller.kneeStiffness; cfg.controller.ankleStiffness];
    Kp_r = [cfg.controller.hipRollStiffness; cfg.controller.ankleRollStiffness; ...
            cfg.controller.hipRollStiffness; cfg.controller.ankleRollStiffness];
    Kd_p = [cfg.controller.hipFrontalDamping; cfg.controller.kneeDamping; cfg.controller.ankleDamping; ...
            cfg.controller.hipFrontalDamping; cfg.controller.kneeDamping; cfg.controller.ankleDamping];
    Kd_r = [cfg.controller.hipRollDamping; cfg.controller.ankleRollDamping; ...
            cfg.controller.hipRollDamping; cfg.controller.ankleRollDamping];
    Tmax10 = [cfg.torqueLimits.hipFrontal; cfg.torqueLimits.knee; cfg.torqueLimits.ankle; ...
              cfg.torqueLimits.hipFrontal; cfg.torqueLimits.knee; cfg.torqueLimits.ankle; ...
              cfg.torqueLimits.hipRoll;    cfg.torqueLimits.ankleRoll; ...
              cfg.torqueLimits.hipRoll;    cfg.torqueLimits.ankleRoll];

    K_sag = cfg.control.lqrSagittalGain;
    K_lat = cfg.control.lqrLateralGain;
    K_ap  = cfg.control.anklePitchGain;
    K_ar  = cfg.control.ankleRollGain;

    nDofs = 10 + 2 * double(enableYaw) + 2 * double(enableAnkYaw) + 2 * double(enableToe);
    q  = joint(1:nDofs);
    qd = joint((nDofs + 1):(2 * nDofs));
    qx = torso(1); qy = torso(2); qz = torso(3);
    wx = torso(4); wy = torso(5); wz = torso(6);
    xLat = torso(7); vx = torso(9); vy = torso(10);

    % Ts-invariant smooth Stateflow speed & crouch modulation + stop target latching
    if t <= 1e-6
        ctrlState.spFilt   = speedScale;
        ctrlState.crFilt   = crouchOffset;
        ctrlState.yStopRef = yPos;
        ctrlState.prevTask = taskState;
    end
    tauFilt = max(0.40 * rtScale, Ts);
    alpha   = 1.0 - exp(-Ts / tauFilt);
    ctrlState.spFilt = (1.0 - alpha) * ctrlState.spFilt + alpha * speedScale;
    ctrlState.crFilt = (1.0 - alpha) * ctrlState.crFilt + alpha * crouchOffset;
    spFilt = ctrlState.spFilt;
    crFilt = ctrlState.crFilt;

    omega0 = sqrt(9.81 / zc);
    if abs(taskState - 2) < 0.5 && abs(ctrlState.prevTask - 2) >= 0.5
        ctrlState.yStopRef = yPos + max(-0.4 * scale, min(0.4 * scale, 0.35 * vy / omega0));
    elseif abs(taskState - 3) < 0.5 && abs(ctrlState.prevTask - 3) >= 0.5 && abs(ctrlState.prevTask - 2) >= 0.5
        ctrlState.yStopRef = yPos;
    end
    ctrlState.prevTask = taskState;
    yStopRef = ctrlState.yStopRef;

    % Standing normalized pose & parameterized crouch flexion
    uStand  = [0.0; -0.4117647; -0.5; 0.0; -0.4117647; -0.5];
    cFrac   = min(1.0, max(0.0, crFilt / crouchDepth));
    cAmp    = crFilt / max(0.25 * scale, 0.05);
    uCrouch = [-0.45; 0.75; -0.35; -0.45; 0.75; -0.35] * cAmp;
    if abs(taskState - 4) < 0.5
        walkBlend = max(0.0, 1.0 - cFrac);
    else
        walkBlend = 1.0;
    end
    spEff = spFilt * walkBlend;

    % Outer CPG: Waypoint (Phase 1 default) vs AdaptiveOscillator (Phase 2)
    T = max(gaitPeriod, 0.2);
    if (archMode == 1 || archMode == 2) && cpgMode == 2
        [uCPG, cpgState, cpgInfo] = humanoid.adaptiveCpgStep( ...
            cpgState, Ts, contact, torso, cfg, ...
            'speedScale', spEff, 'crouchFrac', cFrac, 'pushForce', pushForce);
    else
        trg    = [0.0; 0.25; 0.5; 0.75] * T;
        phaseR = mod(t, T);
        idxR   = min(4, max(1, sum(phaseR >= trg)));
        if t >= T / 2
            phaseL = mod(t - T / 2, T);
            idxL   = min(4, max(1, sum(phaseL >= trg)));
            uL_cpg = wp(:, idxL);
        else
            uL_cpg = uStand(4:6);
        end
        uR_cpg   = wp(:, idxR);
        uCPG_raw = [uR_cpg; uL_cpg];
        uCPG     = spEff * uCPG_raw + (1.0 - spEff) * uStand + uCrouch;
    end

    % RL Actor Policy (31 -> 400 -> 300 -> 6 ReLU/tanh OR 31 -> 128 -> 64 -> 10 tanh)
    uRL_p      = zeros(6, 1);
    uRL_r      = zeros(4, 1);
    has10DofRl = false;
    if archMode == 3 || archMode == 4
        % Light low-pass filtering on noisy IMU/velocity/joint-rate channels prevents
        % zero-mean Gaussian noise from inducing lateral random-walk drift in pure RL_Policy
        if cfg.sensors.enableNoise > 0.5 && archMode == 3
            rawRates = [wx * rtScale; wy * rtScale; wz * rtScale; ...
                        xLat / scale; torso(8) / scale; vx / rtScale; vy / rtScale; torso(11) / rtScale; ...
                        qd(1) * rtScale; qd(2) * rtScale; qd(3) * rtScale; ...
                        qd(4) * rtScale; qd(5) * rtScale; qd(6) * rtScale];
            if isempty(rlObsFilt)
                rlObsFilt = rawRates;
            else
                alphaObs = 0.28;
                rlObsFilt = (1.0 - alphaObs) * rlObsFilt + alphaObs * rawRates;
            end
            obs = [contact(1); contact(2); qx; qy; qz; rlObsFilt(1:8); ...
                   q(1); rlObsFilt(9);  q(2); rlObsFilt(10); q(3); rlObsFilt(11); ...
                   q(4); rlObsFilt(12); q(5); rlObsFilt(13); q(6); rlObsFilt(14); prevAct(:)];
        else
            obs = [contact(1); contact(2); qx; qy; qz; wx * rtScale; wy * rtScale; wz * rtScale; ...
                   xLat / scale; torso(8) / scale; vx / rtScale; vy / rtScale; torso(11) / rtScale; ...
                   q(1); qd(1) * rtScale; q(2); qd(2) * rtScale; q(3); qd(3) * rtScale; ...
                   q(4); qd(4) * rtScale; q(5); qd(5) * rtScale; q(6); qd(6) * rtScale; prevAct(:)];
        end
        useTanhHidden = isfield(rlWeights, 'hiddenActivation') && ...
                        strcmpi(string(rlWeights.hiddenActivation), "tanh");
        z1 = double(rlWeights.W1) * obs + double(rlWeights.b1);
        if useTanhHidden
            h1 = tanh(z1);
            h2 = tanh(double(rlWeights.W2) * h1 + double(rlWeights.b2));
        else
            h1 = max(0.0, z1);
            h2 = max(0.0, double(rlWeights.W2) * h1 + double(rlWeights.b2));
        end
        uRLRaw = tanh(double(rlWeights.W3) * h2 + double(rlWeights.b3));
        uRL_p  = uRLRaw(1:6);
        has10DofRl = numel(uRLRaw) >= 10;
        if has10DofRl
            uRL_r = uRLRaw(7:10);
        end
        if spEff < 0.99 || cFrac > 0.01
            uRL_p = spEff * uRL_p + (1.0 - spEff) * uStand + uCrouch;
            uRL_r = spEff * uRL_r;
        end
    end

    if archMode == 1 || archMode == 2
        uPitch   = uCPG;
        rlActOut = zeros(6, 1);
    else
        uPitch   = uRL_p;
        rlActOut = uRL_p;
    end
    uPitch = max(-1.0, min(1.0, uPitch));

    % Convert normalized pitch demands to target angles (rad)
    L_p    = deg2rad(L_p_deg);
    U_p    = deg2rad(U_p_deg);
    qRef_p = (L_p + U_p) / 2 + uPitch .* (U_p - L_p) / 2;
    tau_p  = Kp_p .* (qRef_p - q(1:6)) - Kd_p .* qd(1:6);

    % Nested Inner Balance LQR/PD (Arch 2 & Arch 4) with taskState-aware modes
    tau_bal_p = zeros(6, 1);
    tau_bal_r = zeros(4, 1);
    qRef_r    = zeros(4, 1);
    cR = contact(1);
    cL = contact(2);
    hasContact = (cR + cL) > 0.5;
    wR = cR / max(cR + cL, 1e-6);
    wL = cL / max(cR + cL, 1e-6);

    tau_ff_r = zeros(4, 1);
    if archMode == 3 && has10DofRl && enableRoll > 0.5
        uRollClip = max(-1.0, min(1.0, uRL_r));
        qRef_r    = (L_r + U_r) / 2 + uRollClip .* (U_r - L_r) / 2;
        tau_ff_r  = 0.65 * Tmax10(7:10) .* uRollClip;
    end

    if archMode == 2 || archMode == 4
        if hasContact
            velRamp = min(1.0, max(0.0, (t - 0.5 * rtScale) / max(0.5, rtScale)));
            eVyPhys = (vy - spEff * nominalSpeed) * velRamp;
            eVyNorm = eVyPhys / rtScale;

            if abs(taskState - 2) < 0.5
                balGain   = 1.20;
                eY        = max(-0.5 * scale, min(0.5 * scale, yPos - yStopRef));
                xiSagNorm = (vy / omega0) / scale;
                qxNom     = deg2rad(-3.0) * spEff + max(-0.10, min(0.10, 0.05 * eVyNorm + 0.06 * xiSagNorm));
            elseif abs(taskState - 3) < 0.5
                balGain = 1.25;
                eY      = max(-0.5 * scale, min(0.5 * scale, yPos - yStopRef));
                qxNom   = deg2rad(-2.0) * cFrac + max(-0.08, min(0.08, 0.04 * eVyNorm));
            elseif abs(taskState - 4) < 0.5
                balGain = 1.35;
                eY      = 0.0;
                qxNom   = deg2rad(-3.0) * spEff + max(-0.10, min(0.10, 0.06 * eVyNorm));
            else
                balGain = 1.00;
                eY      = 0.0;
                qxNom   = deg2rad(-3.0) * spEff + max(-0.08, min(0.08, 0.05 * eVyNorm)) + 0.35 * slopeRad;
            end

            % Gain scheduling for fluid actuators (compensates valve/pressure phase lag)
            sagBalMult   = 1.0;
            rollBalMult  = 1.0;
            rollRateMult = 1.0;
            if cfg.actuator.mode == 5
                hydC = extractHydraulicCtrl(cfg, scale);
                sagBalMult   = hydC.sagBalBoost;
                rollBalMult  = hydC.rollBalBoost;
                rollRateMult = hydC.rollRateBoost;
            elseif cfg.actuator.mode == 6
                pneuC = extractPneumaticCtrl(cfg, scale);
                sagBalMult   = pneuC.sagBalBoost;
                rollBalMult  = pneuC.rollBalBoost;
                rollRateMult = pneuC.rollRateBoost;
            end

            ePitch = qx - qxNom;
            uSag   = -balGain * sagBalMult * (0.55 * K_sag(1) * ePitch + 1.25 * K_sag(2) * wx - 0.60 * K_sag(3) * eY - 0.60 * K_sag(4) * eVyPhys);
            uAnkP  = -balGain * sagBalMult * (0.60 * K_ap(1)  * ePitch + 1.10 * K_ap(2)  * wx - 0.25 * K_sag(3) * eY - 0.25 * K_sag(4) * eVyPhys);

            tau_bal_p(1) = 0.14 * wR * uSag;
            tau_bal_p(4) = 0.14 * wL * uSag;
            tau_bal_p(3) = 0.16 * wR * uAnkP;
            tau_bal_p(6) = 0.16 * wL * uAnkP;

            if enableRoll > 0.5
                latLeanFF = 0.0;
                if abs(turnRateCmd) > 1e-6 && isfield(cfg.control, 'turnRate') && isfield(cfg.control.turnRate, 'latLeanFeedforward')
                    latLeanFF = -0.35 * cfg.control.turnRate.latLeanFeedforward * turnRateCmd * spEff;
                end
                qyErr = qy - latLeanFF;
                uLat  = -balGain * rollBalMult * (K_lat(1) * qyErr + rollRateMult * K_lat(2) * wy + 0.45 * abs(K_lat(3)) * xLat + 0.45 * rollRateMult * abs(K_lat(4)) * vx);
                uAnkR = -balGain * rollBalMult * (K_ar(1)  * qyErr + rollRateMult * K_ar(2)  * wy + 0.45 * abs(K_lat(3)) * xLat + 0.45 * rollRateMult * abs(K_lat(4)) * vx);
                tau_bal_r(1) = 0.35 * wR * uLat;
                tau_bal_r(3) = 0.35 * wL * uLat;
                tau_bal_r(2) = 0.25 * wR * uAnkR;
                tau_bal_r(4) = 0.25 * wL * uAnkR;

                stanceBias = -0.25 * qyErr - 0.20 * (xLat / scale);
                xiLatNorm  = (xLat / scale) + (vx / rtScale) / sqrt(9.81 / (zc / scale));
                swingGain  = min(1.0, spEff + 0.35 * double(abs(taskState - 4) < 0.5));
                swingBias  = 0.28 * xiLatNorm * swingGain;
                swingR     = double(cR < 0.5);
                swingL     = double(cL < 0.5);
                qRef_r(1)  = max(-0.25, min(0.25, (1.0 - swingR) * stanceBias + swingR * swingBias));
                qRef_r(3)  = max(-0.25, min(0.25, (1.0 - swingL) * stanceBias + swingL * swingBias));
                qRef_r(2)  = max(-0.20, min(0.20, -0.70 * swingR * qRef_r(1)));
                qRef_r(4)  = max(-0.20, min(0.20, -0.70 * swingL * qRef_r(3)));
                % Wire Adaptive CPG lateral push modulation into roll references when active
                if cpgMode == 2 && isfield(cpgInfo, 'rollMod4') && numel(cpgInfo.rollMod4) >= 4
                    qRef_r = max(L_r, min(U_r, qRef_r + 0.35 * cpgInfo.rollMod4(:)));
                end
                if archMode == 4 && has10DofRl
                    qRef_r_rl = (L_r + U_r) / 2 + max(-1.0, min(1.0, uRL_r)) .* (U_r - L_r) / 2;
                    qRef_r    = max(L_r, min(U_r, 0.90 * qRef_r + 0.10 * qRef_r_rl));
                end
            end
        end
    end

    if enableRoll > 0.5
        tau_r = Kp_r .* (qRef_r - q(7:10)) - Kd_r .* qd(7:10) + tau_bal_r + tau_ff_r;
    else
        tau_r = zeros(4, 1);
    end

    tau10      = [tau_p + tau_bal_p; tau_r];
    tauBal10   = [tau_bal_p; tau_r];

    tauExt    = [];
    tauBalExt = [];
    TmaxExt   = [];

    qzRef = turnRateCmd * t;
    wzErr = wz - turnRateCmd;
    qzErr = qz - qzRef;

    if enableYaw
        if isfield(cfg.controller, 'hipYawStiffness')
            Kp_yaw = cfg.controller.hipYawStiffness;
            Kd_yaw = cfg.controller.hipYawDamping;
        else
            Kp_yaw = 70.0 * scale^4;
            Kd_yaw = 1.5 * scale^4.5;
        end
        if isfield(cfg.torqueLimits, 'hipYaw')
            tMaxYaw = cfg.torqueLimits.hipYaw;
        else
            tMaxYaw = 50.0 * scale^4;
        end
        if isfield(cfg.control, 'lqrYawGain') && numel(cfg.control.lqrYawGain) >= 2
            K_yaw = cfg.control.lqrYawGain;
        else
            K_yaw = [35.0 * scale^4, 4.0 * scale^4.5];
        end
        if cpgMode == 2 && isfield(cpgInfo, 'hipYawMod')
            yawOsc = cpgInfo.hipYawMod;
        else
            yawOsc = 0.06 * spEff * sin(2.0 * pi * t / T);
        end
        yawSteerFF = 0.20 * turnRateCmd * spEff;
        qRef_yaw = [yawOsc + yawSteerFF; -yawOsc + yawSteerFF];
        if (archMode == 2 || archMode == 4) && hasContact
            uYawBal = -(K_yaw(1) * qzErr + K_yaw(2) * wzErr);
            tauBalYaw = [wR; wL] * 0.45 * uYawBal;
        elseif archMode == 3 && hasContact
            uYawBal = -(K_yaw(1) * qzErr + K_yaw(2) * wzErr);
            tauBalYaw = [wR; wL] * 0.25 * uYawBal;
        else
            tauBalYaw = [0.0; 0.0];
        end
        tauYaw    = Kp_yaw * (qRef_yaw - q(dofIdx.hipY)) - Kd_yaw * qd(dofIdx.hipY) + tauBalYaw;
        tauExt    = [tauExt; tauYaw];
        tauBalExt = [tauBalExt; tauYaw];
        TmaxExt   = [TmaxExt; tMaxYaw; tMaxYaw];
    end

    if enableAnkYaw
        Kp_ay = cfg.controller.ankleYawStiffness;
        Kd_ay = cfg.controller.ankleYawDamping;
        tMaxAy = cfg.torqueLimits.ankleYaw;
        if isfield(cfg.control, 'ankleYaw') && isfield(cfg.control.ankleYaw, 'gain')
            K_ay = cfg.control.ankleYaw.gain;
        else
            K_ay = [Kp_ay, Kd_ay];
        end
        yawFF = 0.15 * turnRateCmd * spEff;
        qRef_ay = [yawFF; yawFF];
        if (archMode == 2 || archMode == 4) && hasContact
            tauBalAy = -[wR; wL] * 0.40 * (K_ay(1) * qzErr + K_ay(2) * wzErr);
        else
            tauBalAy = [0.0; 0.0];
        end
        tauAy     = Kp_ay * (qRef_ay - q(dofIdx.ankY)) - Kd_ay * qd(dofIdx.ankY) + tauBalAy;
        tauExt    = [tauExt; tauAy];
        tauBalExt = [tauBalExt; tauAy];
        TmaxExt   = [TmaxExt; tMaxAy; tMaxAy];
    end

    if enableToe
        Kp_toe = cfg.controller.toeStiffness;
        Kd_toe = cfg.controller.toeDamping;
        tMaxToe = cfg.torqueLimits.toe;
        pushAng = deg2rad(22.0);
        if isfield(cfg.control, 'toe') && isfield(cfg.control.toe, 'pushOffAngleRad')
            pushAng = cfg.control.toe.pushOffAngleRad;
        end
        phR = mod(t, T) / T;
        phL = mod(t - 0.5 * T, T) / T;
        toePushR = pushAng * spEff * max(0.0, sin(2.0 * pi * phR));
        toePushL = pushAng * spEff * max(0.0, sin(2.0 * pi * phL));
        qRef_toe = [toePushR; toePushL];
        tauToe    = Kp_toe * (qRef_toe - q(dofIdx.toe)) - Kd_toe * qd(dofIdx.toe);
        tauExt    = [tauExt; tauToe];
        tauBalExt = [tauBalExt; 0.25 * tauToe];
        TmaxExt   = [TmaxExt; tMaxToe; tMaxToe];
    end

    TmaxFull   = [Tmax10; TmaxExt];
    tauBalFull = [tauBal10; tauBalExt];
    tauRawCmd  = [tau10; tauExt];
    if cfg.actuator.mode == 5 || cfg.actuator.mode == 6
        if cfg.actuator.mode == 5
            fc = extractHydraulicCtrl(cfg, scale);
        else
            fc = extractPneumaticCtrl(cfg, scale);
        end
        alphaLead = min(0.65, max(0.0, fc.pressureLeadTau_s / Ts));
        if isempty(ctrlState.prevTauCmd) || numel(ctrlState.prevTauCmd) ~= numel(tauRawCmd)
            ctrlState.prevTauCmd = tauRawCmd;
        end
        tauComp = tauRawCmd + alphaLead * (tauRawCmd - ctrlState.prevTauCmd);
        ctrlState.prevTauCmd = tauRawCmd;
        tauCmd = max(-TmaxFull, min(TmaxFull, tauComp));
    else
        tauCmd = max(-TmaxFull, min(TmaxFull, tauRawCmd));
    end
end

%% ========================================================================
function [tauAct, I_m, P_mech, P_elec, omegaMdot, hydPdot, pneuPdot] = stepActuator( ...
        tauCmd, q, qd, thetaM, omegaM, hydP, pneuP, mode, N, Kt, Ke, Ra, ...
        Vmax, Imax, bRotor, eta, Ksea, Dsea, Jref, bRef, Tmax, hydCfg, pneuCfg, hydCtrl, pneuCtrl)

    n = numel(tauCmd);
    pRef = max(0.005 * Vmax * Imax, 1e-3);
    omegaMdot = zeros(n, 1);
    hydPdot   = zeros(n, 1);
    pneuPdot  = zeros(n, 2);

    if mode == 1
        tauAct    = max(-Tmax, min(Tmax, tauCmd));
        I_m       = zeros(n, 1);
        P_mech    = sum(abs(tauAct .* qd));
        P_elec    = P_mech;
    elseif mode == 2
        omegaMotor = N * qd;
        sCmd   = 0.5 * (1.0 + tanh((tauCmd .* qd) / pRef));
        etaCmd = (1.0 / eta) + (eta - 1.0 / eta) * sCmd;
        I_cmd  = max(-Imax, min(Imax, tauCmd ./ (N * Kt * etaCmd)));
        V_req  = I_cmd * Ra + Ke * omegaMotor;
        V_m    = max(-Vmax, min(Vmax, V_req));
        I_m    = max(-Imax, min(Imax, (V_m - Ke * omegaMotor) / Ra));
        sOut   = 0.5 * (1.0 + tanh(((N * Kt * I_m) .* qd) / pRef));
        etaOut = (1.0 / eta) + (eta - 1.0 / eta) * sOut;
        tauRaw = N * Kt * etaOut .* I_m - N * bRotor * omegaMotor;
        tauAct = max(-Tmax, min(Tmax, tauRaw));
        P_mech = sum(abs(tauAct .* qd));
        P_elec = sum(max(0.0, V_m .* I_m));
    elseif mode == 3 || mode == 4
        % SEA_Compliant (mode==3) and VSA_Compliant (mode==4)
        tauSea      = Ksea * (thetaM - q) + Dsea * (omegaM - qd);
        kdSea       = 0.25 * sqrt(Jref * max(Ksea, 1e-3));
        tauMotorCmd = tauCmd + 0.5 * (tauCmd - tauSea) - kdSea * (omegaM - qd);
        omegaMotor  = N * omegaM;
        sCmd   = 0.5 * (1.0 + tanh((tauMotorCmd .* omegaM) / pRef));
        etaCmd = (1.0 / eta) + (eta - 1.0 / eta) * sCmd;
        I_cmd  = max(-Imax, min(Imax, tauMotorCmd ./ (N * Kt * etaCmd)));
        V_req  = I_cmd * Ra + Ke * omegaMotor;
        V_m    = max(-Vmax, min(Vmax, V_req));
        I_m    = max(-Imax, min(Imax, (V_m - Ke * omegaMotor) / Ra));
        sOut   = 0.5 * (1.0 + tanh(((N * Kt * I_m) .* omegaM) / pRef));
        etaOut = (1.0 / eta) + (eta - 1.0 / eta) * sOut;
        tauMotorOut = N * Kt * etaOut .* I_m;
        omegaMdot   = (tauMotorOut - bRef * omegaM - tauSea) / Jref;
        tauAct = max(-Tmax, min(Tmax, tauSea));
        P_mech = sum(abs(tauAct .* qd));
        P_elec = sum(max(0.0, V_m .* I_m));
    elseif mode == 5
        % Hydraulic servo-valve + bulk-modulus compressible chamber pressure dynamics
        Ap      = hydCfg.pistonArea_m2;
        rArm    = hydCfg.momentArm_m;
        Ps      = hydCfg.supplyPressure_Pa;
        betaHyd = hydCfg.bulkModulus_Pa;
        Vol     = hydCfg.chamberVol_m3;
        Cl      = hydCfg.leakageCoeff;
        bHyd    = hydCfg.damping_Nms;
        etaPump = hydCfg.pumpEfficiency;
        pMaxLim = min(Tmax / max(Ap * rArm, 1e-9), Ps);

        pRefCmd = max(-pMaxLim, min(pMaxLim, (tauCmd + 0.15 * bHyd * qd) / max(Ap * rArm, 1e-9)));
        % Valve flow with load-velocity/leakage feedforward & closed-loop pressure gain
        % while preserving bulk-modulus lag (tauValve_s) and pressure limits
        tauV    = max(hydCfg.tauValve_s, 1e-3);
        qScale  = Vol / max(betaHyd * (0.20 * tauV), 1e-9);
        qMotion = Ap * rArm * qd;
        qLeak   = Cl * hydP;
        kpHyd   = max(0.5, hydCtrl.pressureKp);
        qFF     = hydCtrl.flowFeedforwardGain * (qMotion + qLeak);
        qValve  = qScale * kpHyd * (pRefCmd - hydP) .* sqrt(max(0.20, 1.0 - 0.7 * abs(hydP) / max(Ps, 1.0))) + qFF;
        hydPdot = (betaHyd / max(Vol, 1e-9)) * (qValve - qMotion - qLeak);

        tauRaw  = Ap * rArm * hydP - 0.15 * bHyd * qd;
        tauAct  = max(-Tmax, min(Tmax, tauRaw));
        I_m     = zeros(n, 1);
        P_mech  = sum(abs(tauAct .* qd));
        P_elec  = sum(Ps * abs(qValve)) / max(etaPump, 0.1);
    else
        % Pneumatic_McKibben (mode==6): antagonistic braided muscle pair (Chou-Hannaford)
        Ps      = pneuCfg.supplyPressure_Pa;
        rArm    = pneuCfg.momentArm_m;
        L0      = pneuCfg.restLength_m;
        theta0  = pneuCfg.braidAngle_rad;
        tauP    = max(pneuCfg.tauPressure_s, 1e-3);
        kPass   = pneuCfg.passiveStiffness_Nm;
        bPass   = pneuCfg.passiveDamping_Nms;
        etaComp = pneuCfg.compressorEff;

        % Normalize Chou-Hannaford geometric factor around nominal resting strain eps0=0.12
        % Positive joint rotation q contracts agonist (+strain) and extends antagonist (-strain)
        aEff    = pneuCfg.maxForce_N / max(Ps, 1.0);
        cTan    = 3.0 / (tan(theta0)^2);
        cSin    = 1.0 / (sin(theta0)^2);
        geom0   = max(0.2, cTan * ((1.0 - 0.12)^2) - cSin);
        epsAg   = max(-0.10, min(0.24, 0.12 + (rArm * q) / max(L0, 1e-3)));
        epsAnt  = max(-0.10, min(0.24, 0.12 - (rArm * q) / max(L0, 1e-3)));
        geomAg  = max(0.05, cTan * ((1.0 - epsAg).^2) - cSin) / geom0;
        geomAnt = max(0.05, cTan * ((1.0 - epsAnt).^2) - cSin) / geom0;

        % Inverse-model pressure feedforward (canceling asymmetric muscle geometry) + pressure feedback
        tauDes   = max(-Tmax, min(Tmax, tauCmd)) + 0.05 * kPass * q + 0.35 * bPass * qd;
        tScalePn = max(rArm * pneuCfg.maxForce_N, 1e-3);
        coactFrac = min(0.65, pneuCtrl.coactivationBase + pneuCtrl.coactivationGain * min(1.0, abs(tauDes) / tScalePn));
        pBase    = coactFrac * Ps;

        fAg      = pneuP(:, 1) .* aEff .* geomAg;
        fAnt     = pneuP(:, 2) .* aEff .* geomAnt;
        tauMusc  = rArm * (fAg - fAnt);
        tauBias  = pneuCtrl.geomCompGain * rArm * aEff * pBase .* (geomAg - geomAnt);
        denomPn  = max(rArm * aEff * (geomAg + geomAnt), 1e-6);
        dpFF     = (tauDes - tauBias) ./ denomPn;
        dpFb     = 0.5 * pneuCtrl.pressureKp * (tauDes - tauMusc) ./ denomPn;
        pAgCmd   = max(0.0, min(Ps, pBase + dpFF + dpFb));
        pAntCmd  = max(0.0, min(Ps, pBase - dpFF - dpFb));
        pneuPdot = ([pAgCmd, pAntCmd] - pneuP) / tauP;

        tauRaw  = tauMusc - 0.05 * kPass * q - 0.35 * bPass * qd;
        tauAct  = max(-Tmax, min(Tmax, tauRaw));
        I_m     = zeros(n, 1);
        P_mech  = sum(abs(tauAct .* qd));
        qAir    = sum(sum(max(0.0, pneuPdot) * (aEff * L0)));
        P_elec  = (sum(abs(tauAct .* qd)) + qAir) / max(etaComp, 0.1);
    end
end

%% ========================================================================
function hyd = extractHydraulicParams(cfg, s)
    hyd = struct( ...
        'supplyPressure_Pa', 2.1e7 * s, ...
        'pistonArea_m2',     3.0e-4 * s^2, ...
        'momentArm_m',       0.025 * s, ...
        'valveGain',         2.2e-4 * s^2.5, ...
        'leakageCoeff',      1.0e-12 * s^1.5, ...
        'bulkModulus_Pa',    1.4e9 * s, ...
        'chamberVol_m3',     3.0e-4 * s^2 * 0.08 * s, ...
        'pumpEfficiency',    0.82, ...
        'tauValve_s',        0.012 * sqrt(s), ...
        'damping_Nms',       3.2 * s^4.5);
    if isfield(cfg, 'actuator') && isfield(cfg.actuator, 'hydraulic') && isstruct(cfg.actuator.hydraulic)
        src = cfg.actuator.hydraulic;
        flds = fieldnames(hyd);
        for k = 1:numel(flds)
            if isfield(src, flds{k})
                hyd.(flds{k}) = double(src.(flds{k}));
            end
        end
    end
end

function pneu = extractPneumaticParams(cfg, s)
    pneu = struct( ...
        'supplyPressure_Pa',   6.0e5 * s, ...
        'maxForce_N',          4200.0 * s^3, ...
        'momentArm_m',         0.035 * s, ...
        'restLength_m',        0.22 * s, ...
        'braidAngle_rad',      deg2rad(25.0), ...
        'tauPressure_s',       0.045 * sqrt(s), ...
        'passiveStiffness_Nm', 65.0 * s^4, ...
        'passiveDamping_Nms',  3.0 * s^4.5, ...
        'compressorEff',       0.68);
    if isfield(cfg, 'actuator') && isfield(cfg.actuator, 'pneumatic') && isstruct(cfg.actuator.pneumatic)
        src = cfg.actuator.pneumatic;
        flds = fieldnames(pneu);
        for k = 1:numel(flds)
            if isfield(src, flds{k})
                pneu.(flds{k}) = double(src.(flds{k}));
            end
        end
    end
end

function hydC = extractHydraulicCtrl(cfg, s)
    hydC = struct( ...
        'pressureKp',          3.0, ...
        'pressureLeadTau_s',   0.0 * sqrt(s), ...
        'flowFeedforwardGain', 1.0, ...
        'sagBalBoost',         1.0, ...
        'rollBalBoost',        1.0, ...
        'rollRateBoost',       1.0);
    if isfield(cfg, 'control') && isfield(cfg.control, 'hydraulic') && isstruct(cfg.control.hydraulic)
        src = cfg.control.hydraulic;
        flds = fieldnames(hydC);
        for k = 1:numel(flds)
            if isfield(src, flds{k})
                hydC.(flds{k}) = double(src.(flds{k}));
            end
        end
    end
end

function pneuC = extractPneumaticCtrl(cfg, s)
    pneuC = struct( ...
        'coactivationBase',  0.22, ...
        'coactivationGain',  0.45, ...
        'pressureKp',        1.2, ...
        'pressureLeadTau_s', 0.0 * sqrt(s), ...
        'geomCompGain',      1.0, ...
        'sagBalBoost',       1.0, ...
        'rollBalBoost',      1.0, ...
        'rollRateBoost',     1.0);
    if isfield(cfg, 'control') && isfield(cfg.control, 'pneumatic') && isstruct(cfg.control.pneumatic)
        src = cfg.control.pneumatic;
        flds = fieldnames(pneuC);
        for k = 1:numel(flds)
            if isfield(src, flds{k})
                pneuC.(flds{k}) = double(src.(flds{k}));
            end
        end
    end
end

function xq = quantizeVal(x, fullScale, nLevels)
    step = (2.0 * fullScale) / max(nLevels, 1);
    xq = max(-fullScale, min(fullScale, round(x / step) * step));
end

%% ========================================================================
function [reward, isdone, walkStartTime, prevTaskState] = evalRewardAndDone( ...
        torso, yPos, yDelay, pMech, t, taskState, walkStartTime, prevTaskState, cfg)

    qx = torso(1); qy = torso(2); qz = torso(3);
    xLat = torso(7); dz = torso(8); vy = torso(10);

    rw = cfg.reward;
    sc = cfg.stoppingCriteria;
    Ts = cfg.simulation.Ts;

    reward = rw.forwardRewardWeight * vy + ...
             rw.timestepRewardWeight * Ts - ...
             rw.powerPenaltyWeight * pMech - ...
             rw.verticalPenaltyWeight * (dz^2) - ...
             rw.lateralPenaltyWeight * (xLat^2);

    angRad    = deg2rad(sc.angle);
    fellVert  = (dz <= -sc.heightChange);
    fellLat   = (abs(xLat) > sc.lateral);
    turnCmd = 0.0;
    if isfield(cfg, 'task') && isfield(cfg.task, 'turnRateCmd_radps') && isfinite(cfg.task.turnRateCmd_radps)
        turnCmd = double(cfg.task.turnRateCmd_radps);
    end
    if abs(turnCmd) > 1e-6
        yawCheck = abs(qz - turnCmd * t);
    else
        yawCheck = abs(qz);
    end
    fellAngle = (abs(qx) >= angRad) || (abs(qy) >= angRad) || (yawCheck >= angRad);

    isWalking = (cfg.control.enableStateflowTask < 0.5) || (abs(taskState - 1) < 0.5);
    if isWalking && (abs(prevTaskState - 1) >= 0.5)
        walkStartTime = t;
    end
    prevTaskState = taskState;

    stalled = isWalking && ((t - walkStartTime) > sc.timeoutTime) && ((yPos - yDelay) < sc.timeoutDistance);
    isdone  = double(fellVert || fellLat || fellAngle || stalled);
end
