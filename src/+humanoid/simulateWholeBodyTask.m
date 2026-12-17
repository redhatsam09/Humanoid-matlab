function simOut = simulateWholeBodyTask(cfg, opts)
%SIMULATEWHOLEBODYTASK Pure-MATLAB 18/20-DOF whole-body humanoid task simulator.
%   simOut = humanoid.simulateWholeBodyTask(cfg, opts) simulates a whole-body
%   humanoid (12 leg DOFs: hip/knee/ankle pitch, hip/ankle roll, hip yaw +
%   8 upper-body DOFs: waist pitch/yaw and L/R 3-DOF arms) on a 3D LIPM +
%   flywheel + unilateral 3D GRF/ZMP foot contact model with Ideal, DC_Motor,
%   SEA_Compliant, VSA_Compliant, Hydraulic, or Pneumatic_McKibben actuators.
%
%   Supported taskMode values (via cfg.task.modeName or opts.taskMode):
%     'Jump'      - Crouch preload -> leg-torque ballistic push-off -> airborne
%                   flight -> compliant SEA/VSA/fluid landing absorption.
%     'Reach'     - Whole-body damped-least-squares IK reaching to a 3D
%                   target with CoM/ZMP balance compensation & vision option.
%     'Baseball'  - Pitched 3D incoming ball trajectory -> coordinated waist
%                   and arm bat swing using J_bat*qd impact physics & vision.
%     'WalkCycle' - 3D whole-body adaptive CPG walking with lateral step
%                   placement, roll/yaw coupling, and arm momentum balance.
%     'Leaning'   - Sustained torso/pelvis leaning to leanAngleDeg over
%                   leanHoldDuration_s with ankle-hip-waist coordination.
%
%   Returns a struct compatible with humanoid.computeMetrics(simOut, cfg).

arguments
    cfg (1,1) struct = humanoid.RobotConfig('enableUpperBody', true, 'enableYaw', true, 'taskMode', 'Jump')
    opts.taskMode string = ""
    opts.substeps (1,1) double {mustBePositive, mustBeInteger} = 10
    opts.jumpTargetHeight double = []
    opts.reachTarget double = []
    opts.baseballPitchSpeed double = []
    opts.leanAngleDeg double = []
    opts.leanHoldDuration_s double = []
    opts.dynamicsMode string = ""
end

%% 1. Configuration & task resolution
s = cfg.sizing.scale;
rtScale = sqrt(s);
footScaleAbs = s;
if isfield(cfg.sizing, 'footScale')
    footScaleAbs = cfg.sizing.footScale;
end
M  = cfg.sizing.nominalMass_kg;
zc = cfg.sizing.nominalComHeight_m;
g  = 9.81;

Ts = cfg.simulation.Ts;
Tf = cfg.simulation.Tf;
nSteps = max(1, floor(Tf / Ts) + 1);
tGrid = (0:(nSteps - 1)).' * Ts;
dt = Ts / opts.substeps;

taskName = "WalkCycle";
if isfield(cfg, 'task') && isfield(cfg.task, 'modeName')
    taskName = string(cfg.task.modeName);
end
if strlength(opts.taskMode) > 0
    taskName = opts.taskMode;
end
validTasks = ["WalkCycle", "Jump", "Reach", "Baseball", "Leaning"];
if ~ismember(taskName, validTasks)
    error('humanoid:simulateWholeBodyTask:InvalidTaskMode', ...
        'taskMode must be one of WalkCycle, Jump, Reach, Baseball, Leaning.');
end

dynMode = "reduced";
if isfield(cfg, 'simulation') && isfield(cfg.simulation, 'dynamicsMode')
    dynMode = string(cfg.simulation.dynamicsMode);
end
if strlength(opts.dynamicsMode) > 0
    dynMode = opts.dynamicsMode;
end
if ~ismember(dynMode, ["reduced", "articulated"])
    error('humanoid:simulateWholeBodyTask:InvalidDynamicsMode', ...
        'dynamicsMode must be reduced or articulated.');
end
useArticulated = strcmpi(dynMode, "articulated");

enableYaw = true;
if isfield(cfg, 'dofs') && isfield(cfg.dofs, 'enableYaw')
    enableYaw = cfg.dofs.enableYaw > 0.5 || ~strcmpi(taskName, "WalkCycle");
end
enableUpper = true;
if isfield(cfg, 'dofs') && isfield(cfg.dofs, 'enableUpperBody')
    enableUpper = cfg.dofs.enableUpperBody > 0.5 || ~strcmpi(taskName, "WalkCycle");
end
actMode = cfg.actuator.mode;

% Task targets
jumpTargetH = 0.35 * s;
tPreload = 0.6 * rtScale;
if isfield(cfg, 'task')
    if isfield(cfg.task, 'jumpTargetHeight_m'), jumpTargetH = cfg.task.jumpTargetHeight_m; end
    if isfield(cfg.task, 'jumpPreloadTime_s'),  tPreload = cfg.task.jumpPreloadTime_s; end
end
if ~isempty(opts.jumpTargetHeight)
    jumpTargetH = double(opts.jumpTargetHeight);
end

reachTarget = [0.15; 0.45; 1.15] * s;
if isfield(cfg, 'task') && isfield(cfg.task, 'reachTarget_m')
    reachTarget = double(cfg.task.reachTarget_m(:));
end
if ~isempty(opts.reachTarget)
    reachTarget = double(opts.reachTarget(:));
end

ballStart = [0.15; 8.0; 1.10] * s;
strikeZone = [0.18; 0.35; 1.05] * s;
pitchSpeed = 12.0 * rtScale;
if isfield(cfg, 'task')
    if isfield(cfg.task, 'baseballBallStart_m'),  ballStart = double(cfg.task.baseballBallStart_m(:)); end
    if isfield(cfg.task, 'baseballStrikeZone_m'), strikeZone = double(cfg.task.baseballStrikeZone_m(:)); end
    if isfield(cfg.task, 'baseballPitchSpeed_mps'), pitchSpeed = double(cfg.task.baseballPitchSpeed_mps); end
end
if ~isempty(opts.baseballPitchSpeed)
    pitchSpeed = double(opts.baseballPitchSpeed);
end

leanAngleDeg = 10.0;
leanHoldDur  = 2.0 * rtScale;
if isfield(cfg, 'task')
    if isfield(cfg.task, 'leanAngleDeg'),       leanAngleDeg = double(cfg.task.leanAngleDeg); end
    if isfield(cfg.task, 'leanHoldDuration_s'), leanHoldDur  = double(cfg.task.leanHoldDuration_s); end
end
if ~isempty(opts.leanAngleDeg),       leanAngleDeg = double(opts.leanAngleDeg); end
if ~isempty(opts.leanHoldDuration_s), leanHoldDur  = double(opts.leanHoldDuration_s); end

%% 2. Physical 20-DOF whole-body parameters (Froude-consistent)
% Joint index map (20x1):
%  1..6:   R_HipP, R_Knee, R_AnkleP, L_HipP, L_Knee, L_AnkleP
%  7..10:  R_HipR, R_AnkleR, L_HipR, L_AnkleR
%  11..12: R_HipY, L_HipY
%  13..14: WaistP, WaistY
%  15..17: R_ShP, R_ShR, R_ElbP
%  18..20: L_ShP, L_ShR, L_ElbP
nJ = 20;
L_thigh = 0.40 * s;
L_shank = 0.42 * s;
L_leg   = L_thigh + L_shank;
W_hip   = 0.105 * s;
L_foot  = 0.14 * footScaleAbs;
W_foot  = 0.06 * footScaleAbs;

geom = struct( ...
    's',       s, ...
    'zHip0',   0.84 * s, ...
    'zWaist',  0.08 * s, ...
    'L_torso', 0.44 * s, ...
    'W_sh',    0.19 * s, ...
    'L_uArm',  0.28 * s, ...
    'L_fArm',  0.26 * s, ...
    'L_bat',   0.42 * s);

mt     = 0.65 * M;
lt     = 0.35 * zc;
Ipitch = 0.25 * M * zc^2;
Iroll  = 0.20 * M * zc^2;
Iyaw   = 0.12 * M * zc^2;
bpitch = 1.5 * s^4.5;
broll  = 1.5 * s^4.5;
byaw   = 1.2 * s^4.5;
bworld = cfg.simulation.worldDamping;

J_joint = [ ...
    0.45; 0.25; 0.08; 0.45; 0.25; 0.08; ...
    0.30; 0.08; 0.30; 0.08; ...
    0.18; 0.18; ...
    0.35; 0.20; ...
    0.12; 0.10; 0.06; ...
    0.12; 0.10; 0.06] * (s^5);
b_joint = 2.2 * (s^4.5) * ones(nJ, 1);
b_joint(15:20) = 1.0 * (s^4.5);

[qMin, qMax, Kp_vec, Kd_vec, Tmax_vec] = buildJointSpecs(cfg, s);

artPhys = struct( ...
    's', s, 'M', M, 'g', g, ...
    'L_thigh', L_thigh, 'L_shank', L_shank, 'L_foot', L_foot, 'W_hip', W_hip, ...
    'zWaist', geom.zWaist, 'L_torso', geom.L_torso, 'W_sh', geom.W_sh, ...
    'L_uArm', geom.L_uArm, 'L_fArm', geom.L_fArm, 'J_joint', J_joint);

actParams = buildActuatorParams(cfg, s);
KseaNom = actParams.KseaNom;
DseaNom = actParams.DseaNom;
K_vsaMin = actParams.K_vsaMin;
K_vsaMax = actParams.K_vsaMax;
D_vsaMin = actParams.D_vsaMin;
D_vsaMax = actParams.D_vsaMax;

%% 3. Initial whole-body states & task-specific state
q  = zeros(nJ, 1);
q(1:6) = deg2rad([-22; 40; -18; -22; 40; -18]);
if strcmpi(taskName, "Baseball")
    q(1:6)   = deg2rad([-28; 50; -22; -28; 50; -22]);
    q(13:14) = deg2rad([8; -28]);
    q(15:17) = deg2rad([38; -22; 82]);
    q(18:20) = deg2rad([35; 18; 75]);
elseif strcmpi(taskName, "Reach")
    q(15:17) = deg2rad([15; -8; 30]);
    q(18:20) = deg2rad([10; 8; 25]);
elseif strcmpi(taskName, "WalkCycle")
    q(1:6) = deg2rad([-30; 30; -10; -30; 30; -10]);
elseif strcmpi(taskName, "Leaning")
    q(1:6)   = deg2rad([-22; 40; -18; -22; 40; -18]);
    q(15:17) = deg2rad([8; -6; 22]);
    q(18:20) = deg2rad([8;  6; 22]);
end
qd = zeros(nJ, 1);

actState = struct( ...
    'thetaM', q, ...
    'omegaM', zeros(nJ, 1), ...
    'pLoad',  zeros(nJ, 1), ...
    'uValve', zeros(nJ, 1), ...
    'pPneu1', 0.22 * actParams.pneu.Ps * ones(nJ, 1), ...
    'pPneu2', 0.22 * actParams.pneu.Ps * ones(nJ, 1));

y0 = 0.0;
if strcmpi(taskName, "WalkCycle")
    y0 = 0.2674 * s;
end
y = y0; vy = 0.0;
xLat = 0.0; vx = 0.0;
dz = 0.0; vz = 0.0;
qx = deg2rad(-2.0); qy = 0.0; qz = 0.0;
wx = 0.0; wy = 0.0; wz = 0.0;

h0_leg = L_thigh * cos(q(1)) + L_shank * cos(q(1) + q(2));
xStepAnchor = 0.0;
cR_prev = 1.0;
cL_prev = 0.0;
omega0 = sqrt(g / max(zc, 0.05));

% Jump state machine: 1=Preload, 2=PushOff, 3=Flight, 4=Landing, 5=Settled
jumpPhase = 1;
maxJumpDz = 0.0;
tLandStart = Inf;
jumpTargetVz = sqrt(2.0 * g * max(jumpTargetH, 0.02 * s));

% Baseball pitched ball state (ballistic trajectory intersecting strikeZone)
tStrikeEst = max(0.25 * rtScale, (ballStart(2) - strikeZone(2)) / max(pitchSpeed, 1.0));
vBall0 = [ ...
    (strikeZone(1) - ballStart(1)) / tStrikeEst; ...
    (strikeZone(2) - ballStart(2)) / tStrikeEst; ...
    (strikeZone(3) - ballStart(3) + 0.5 * g * tStrikeEst^2) / tStrikeEst];
pBall = ballStart;
vBall = vBall0;
ballHit = false;
minBallDist = Inf;
tauImpactArm = zeros(nJ, 1);

% Vision alpha-beta tracker state for Baseball / Reach
pBallEst = ballStart;
vBallEst = vBall0;
reachTgtEst = reachTarget;

% Initial hand pose for minimum-jerk Reach trajectory
[pHandR0, ~] = computeArmFk(q, [xLat; y; geom.zHip0 + dz], [qx; qy; qz], 1, geom);
reachT = max(0.8 * rtScale, min(1.5 * rtScale, 0.5 * Tf));

% Leaning timing
tLeanRamp = min(0.8 * rtScale, 0.25 * Tf);
tLeanHoldEnd = min(Tf, tLeanRamp + leanHoldDur);

% Sensor pipeline state (bias, noise, quantization, discrete delay, vision noise)
sensorState = initSensorState(cfg, [qx; qy; qz; wx; wy; wz; xLat; dz; vx; vy; vz], [q; qd]);

% Adaptive CPG state for WalkCycle
cpgState = [];
tauAct_k = zeros(nJ, 1);
I_m_k    = zeros(nJ, 1);
pMech_k  = 0.0;
pElec_k  = 0.0;

%% 4. Pre-allocate logs
log_qx     = zeros(nSteps, 1);
log_qy     = zeros(nSteps, 1);
log_qz     = zeros(nSteps, 1);
log_xLat   = zeros(nSteps, 1);
log_dz     = zeros(nSteps, 1);
log_yPos   = zeros(nSteps, 1);
log_pMech  = zeros(nSteps, 1);
log_pElec  = zeros(nSteps, 1);
log_tau    = zeros(nSteps, nJ);
log_curr   = zeros(nSteps, nJ);
log_task   = zeros(nSteps, 1);
log_done   = zeros(nSteps, 1);
log_q      = zeros(nSteps, nJ);
log_qd     = zeros(nSteps, nJ);
log_zmpX   = zeros(nSteps, 1);
log_zmpY   = zeros(nSteps, 1);
log_zmpM   = zeros(nSteps, 1);
log_xSup   = zeros(nSteps, 1);
log_wEff   = zeros(nSteps, 1);
log_grfR   = zeros(nSteps, 3);
log_grfL   = zeros(nSteps, 3);
log_handR  = zeros(nSteps, 3);
log_ball   = zeros(nSteps, 3);
log_taskErr = zeros(nSteps, 1);
log_kVsa   = zeros(nSteps, 1);
log_leanCmdDeg = zeros(nSteps, 1);

zmpX_k = xLat; zmpY_k = y; zmpM_k = W_foot;
xSup_k = xLat; wEff_k = W_foot + 0.85 * W_hip;
grfR_k = [0; 0; 0.5 * M * g];
grfL_k = [0; 0; 0.5 * M * g];

%% 5. Main simulation loop
kEnd = nSteps;
for k = 1:nSteps
    t = tGrid(k);

    % 5a. Sensor pipeline (bias, noise, quantization, discrete delay, vision)
    torsoTrue = [qx; qy; qz; wx; wy; wz; xLat; dz; vx; vy; vz];
    jointTrue = [q; qd];
    [torsoMeas, jointMeas, pBallMeas, reachMeas, sensorState] = stepSensorPipeline( ...
        torsoTrue, jointTrue, pBall, reachTarget, sensorState, cfg);
    qMeas = jointMeas(1:nJ);
    qdMeas = jointMeas((nJ + 1):(2 * nJ));

    if cfg.sensors.enableVision > 0.5
        alphaVis = 0.55;
        betaVis  = 0.25;
        pBallPred = pBallEst + vBallEst * Ts;
        innov = pBallMeas - pBallPred;
        pBallEst = pBallPred + alphaVis * innov;
        vBallEst = vBallEst + (betaVis / max(Ts, 1e-3)) * innov;
        vBallEst(3) = vBallEst(3) - g * Ts;
        reachTgtEst = 0.65 * reachTgtEst + 0.35 * reachMeas;
    else
        pBallEst = pBall;
        vBallEst = vBall;
        reachTgtEst = reachTarget;
    end

    % 5b. Compute task-specific whole-body joint reference & balance targets
    [pHandR_now, pBatSweet] = computeArmFk(q, [xLat; y; geom.zHip0 + dz], [qx; qy; qz], 1, geom);
    qxPitchRef = deg2rad(-2.0);

    switch taskName
        case "Jump"
            [qRef, dzRef, taskCode, jumpPhase] = evalJumpPolicy( ...
                t, dz, vz, tPreload, jumpTargetVz, jumpPhase, qMeas, geom, cfg);
            xCoMRef = 0.0;
            yCoMRef = y0;
            vWalkRef = 0.0;
            log_taskErr(k) = max(0.0, dz);
        case "Reach"
            [qRef, xCoMRef, yCoMRef, ~] = evalReachPolicy( ...
                t, reachT, pHandR0, reachTgtEst, pHandR_now, qMeas, ...
                [torsoMeas(7); y; geom.zHip0 + torsoMeas(8)], torsoMeas(1:3), geom);
            dzRef = -0.04 * s;
            vWalkRef = 0.0;
            taskCode = 3.0;
            log_taskErr(k) = norm(reachTarget - pHandR_now);
        case "Baseball"
            [qRef, xCoMRef, yCoMRef, ~] = evalBaseballPolicy( ...
                t, tStrikeEst, pBallEst, vBallEst, strikeZone, pBatSweet, qMeas, ...
                [torsoMeas(7); y; geom.zHip0 + torsoMeas(8)], torsoMeas(1:3), geom);
            dzRef = -0.08 * s;
            vWalkRef = 0.0;
            taskCode = 4.0;
            hitDistTrue = norm(pBatSweet - pBall);
            minBallDist = min(minBallDist, hitDistTrue);
            log_taskErr(k) = hitDistTrue;
        case "Leaning"
            [qRef, qxPitchRef, dzRef, xCoMRef, yCoMRef, taskCode] = evalLeaningPolicy( ...
                t, tLeanRamp, tLeanHoldEnd, Tf, leanAngleDeg, geom);
            vWalkRef = 0.0;
            leanErr_k = abs(rad2deg(qx - qxPitchRef));
            log_leanCmdDeg(k) = rad2deg(qxPitchRef);
            log_taskErr(k) = leanErr_k;
        otherwise % WalkCycle
            hR_w = L_thigh * cos(torsoMeas(1) + qMeas(1)) + L_shank * cos(torsoMeas(1) + qMeas(1) + qMeas(2));
            hL_w = L_thigh * cos(torsoMeas(1) + qMeas(4)) + L_shank * cos(torsoMeas(1) + qMeas(4) + qMeas(5));
            phaseBias = 0.015 * s * sin(2 * pi * t / max(cfg.control.gaitPeriod, 0.2));
            cR_w = double((hR_w + phaseBias) >= hL_w - 0.008 * s);
            cL_w = double(hL_w >= (hR_w + phaseBias) - 0.008 * s);
            if cR_w < 0.5 && cL_w < 0.5
                cR_w = 1.0;
            end
            [uCpg, cpgState, cpgInfo] = humanoid.adaptiveCpgStep( ...
                cpgState, Ts, [cR_w; cL_w], torsoMeas, cfg);
            qRef = evalWalkUpperLowerRef(uCpg, cpgInfo, cfg, torsoMeas, [cR_w; cL_w], zc, L_leg);
            xCoMRef = 0.0;
            yCoMRef = y;
            dzRef = 0.0;
            vWalkRef = cfg.task.nominalSpeed * min(1.0, t / max(0.8 * rtScale, 0.2));
            taskCode = 1.0;
            log_taskErr(k) = 0.0;
    end

    % 5c. Whole-body LQR + PD + ZMP compensation torque command
    [tauCmd, tauBalLeg] = computeWholeBodyControl( ...
        qMeas, qdMeas, qRef, torsoMeas, y, xCoMRef, yCoMRef, qxPitchRef, vWalkRef, ...
        Kp_vec, Kd_vec, Tmax_vec, cfg, taskName, jumpPhase, enableYaw, enableUpper);
    dynCtrl = struct();
    dynCachedW = [NaN; NaN];
    if useArticulated
        wR_ctrl = double(cR_prev > 0.5) / max(double(cR_prev > 0.5) + double(cL_prev > 0.5), 1e-6);
        wL_ctrl = double(cL_prev > 0.5) / max(double(cR_prev > 0.5) + double(cL_prev > 0.5), 1e-6);
        dynCachedW = [wR_ctrl; wL_ctrl];
        dynCtrl = humanoid.articulatedDynamics('compute', qMeas, qdMeas, ...
            torsoMeas(1:3), dynCachedW, artPhys);
        tauCmd = max(-Tmax_vec, min(Tmax_vec, tauCmd + dynCtrl.c + dynCtrl.g));
    end

    % 5d. VSA stiffness/damping adaptation (used when actuatorMode == 4)
    if actMode == 4
        impactBoost = double(strcmpi(taskName, "Jump") && jumpPhase == 4);
        errMetric = 2.5 * abs(xLat - xCoMRef) / max(s, 1e-3) + ...
                    1.2 * abs(vx) / max(rtScale, 1e-3) + ...
                    2.0 * max(abs(qx - qxPitchRef), abs(qy));
        if strcmpi(taskName, "Jump") && jumpPhase == 1
            alphaVsa = 0.25;
        elseif impactBoost > 0.5
            alphaVsa = 0.15;
        else
            alphaVsa = min(1.0, max(0.2, 0.35 + 0.45 * tanh(errMetric)));
        end
        KseaNow = K_vsaMin + alphaVsa * (K_vsaMax - K_vsaMin);
        DseaNow = D_vsaMax - 0.65 * alphaVsa * (D_vsaMax - D_vsaMin);
    else
        KseaNow = KseaNom;
        DseaNow = DseaNom;
    end

    % 5e. Log step k
    log_qx(k)     = qx;
    log_qy(k)     = qy;
    log_qz(k)     = qz;
    log_xLat(k)   = xLat;
    log_dz(k)     = dz;
    log_yPos(k)   = y;
    log_pMech(k)  = pMech_k;
    log_pElec(k)  = pElec_k;
    log_tau(k,:)  = tauAct_k.';
    log_curr(k,:) = I_m_k.';
    log_task(k)   = taskCode;
    log_q(k,:)    = q.';
    log_qd(k,:)   = qd.';
    log_zmpX(k)   = zmpX_k;
    log_zmpY(k)   = zmpY_k;
    log_zmpM(k)   = zmpM_k;
    log_xSup(k)   = xSup_k;
    log_wEff(k)   = wEff_k;
    log_grfR(k,:) = grfR_k.';
    log_grfL(k,:) = grfL_k.';
    log_handR(k,:) = pHandR_now.';
    log_ball(k,:)  = pBall.';
    log_kVsa(k)    = KseaNow;

    % Termination check
    sc = cfg.stoppingCriteria;
    fell = (dz <= -sc.heightChange) || (abs(xLat) > sc.lateral) || ...
           (max([abs(qx), abs(qy), abs(qz)]) >= deg2rad(sc.angle));
    if fell
        log_done(k) = 1.0;
        kEnd = k;
        break;
    end
    if k == nSteps
        break;
    end

    % 5f. Continuous sub-stepped plant + actuator + 3D GRF/ZMP integration
    for sub = 1:opts.substeps
        tSub = t + (sub - 1) * dt;

        % External disturbance
        if cfg.disturbance.enable > 0.5 && ...
           tSub >= cfg.disturbance.tStart && ...
           tSub <= (cfg.disturbance.tStart + cfg.disturbance.duration)
            Fx_push = cfg.disturbance.Fx;
            Fy_push = cfg.disturbance.Fy;
            Tz_push = 0.0;
            if isfield(cfg.disturbance, 'Tz'), Tz_push = cfg.disturbance.Tz; end
        else
            Fx_push = 0.0; Fy_push = 0.0; Tz_push = 0.0;
        end

        % Actuator update (sub-stepped for SEA/VSA/Hydraulic/Pneumatic)
        [tauAct_k, I_m_k, pMech_k, pElec_k, actState] = stepActuatorN( ...
            tauCmd, q, qd, actState, actMode, actParams, KseaNow, DseaNow, Tmax_vec, dt);

        % Joint soft limits & optional yaw/upper-body locks
        tauLim = zeros(nJ, 1);
        overMax = q > qMax;
        underMin = q < qMin;
        tauLim(overMax)  = -1.0e4 * (s^4) * (q(overMax) - qMax(overMax)) - 10.0 * (s^4.5) * qd(overMax);
        tauLim(underMin) = -1.0e4 * (s^4) * (q(underMin) - qMin(underMin)) - 10.0 * (s^4.5) * qd(underMin);

        K_lock = zeros(nJ, 1);
        D_lock = b_joint;
        if ~enableYaw
            K_lock(11:12) = 3000.0 * (s^4);
            D_lock(11:12) = D_lock(11:12) + 40.0 * (s^4.5);
        end
        if ~enableUpper
            K_lock(13:20) = 3000.0 * (s^4);
            D_lock(13:20) = D_lock(13:20) + 40.0 * (s^4.5);
        end

        % Semi-implicit joint update (before vertical push-off evaluation so leg torques are live)
        wR_prev = double(cR_prev > 0.5) / max(double(cR_prev > 0.5) + double(cL_prev > 0.5), 1e-6);
        wL_prev = double(cL_prev > 0.5) / max(double(cR_prev > 0.5) + double(cL_prev > 0.5), 1e-6);
        if useArticulated
            wCurSub = [wR_prev; wL_prev];
            if sub == 1 || ~isfield(dynCtrl, 'dMR') || any(abs(wCurSub - dynCachedW) > 1e-3)
                dynSub = humanoid.articulatedDynamics('compute', q, qd, [qx; qy; qz], wCurSub, artPhys);
                dynCtrl = dynSub;
                dynCachedW = wCurSub;
            else
                dynSub = humanoid.articulatedDynamics('cachedSubstep', q, qd, [qx; qy; qz], wCurSub, ...
                    artPhys, 'cachedDyn', dynCtrl);
            end
            A_dyn  = dynSub.M + diag(dt * D_lock + (dt^2) * K_lock);
            rhsDyn = dynSub.M * qd + dt * (tauAct_k + tauImpactArm + tauLim - dynSub.c - dynSub.g - K_lock .* q);
            qd     = A_dyn \ rhsDyn;
        else
            J_eff = J_joint;
            J_eff([1 2 3 7 8])  = J_eff([1 2 3 7 8])  + wR_prev * [6.0; 3.0; 2.0; 10.0; 4.0] * (s^5);
            J_eff([4 5 6 9 10]) = J_eff([4 5 6 9 10]) + wL_prev * [6.0; 3.0; 2.0; 10.0; 4.0] * (s^5);
            denomJ = J_eff + dt * D_lock + (dt^2) * K_lock;
            qd = (J_eff .* qd + dt * (tauAct_k + tauImpactArm + tauLim - K_lock .* q)) ./ denomJ;
        end
        q  = q + dt * qd;
        tauImpactArm = zeros(nJ, 1);

        % Ground contact & vertical dynamics
        hR_s = L_thigh * cos(qx + q(1)) + L_shank * cos(qx + q(1) + q(2));
        hL_s = L_thigh * cos(qx + q(4)) + L_shank * cos(qx + q(4) + q(5));
        if strcmpi(taskName, "Jump")
            if jumpPhase == 1
                cR_s = 1.0; cL_s = 1.0;
                Kz_vert = 5200.0 * (s^2); Dz_vert = 700.0 * (s^2.5);
                Fz_total = max(0.0, M * g + Kz_vert * (dzRef - dz) - Dz_vert * vz);
                vz_dd = (Fz_total - M * g - bworld * vz) / M;
            elseif jumpPhase == 2
                % Physical push-off thrust derived from stance knee/hip/ankle torques & unilateral GRF
                [Fz_legR, Fz_legL] = computeLegExtensionThrust(q, qx, tauAct_k, L_thigh, L_shank, s);
                % Unilateral ground contact force (feet leave ground when pelvis extends past liftoff height)
                footGroundContact = double(dz <= 0.035 * s);
                if footGroundContact > 0.5
                    Fz_leg = max(0.0, Fz_legR + Fz_legL);
                    % Stance leg passive spring compression floor while crouched
                    Fz_floor = max(0.0, M * g + 2200.0 * (s^2) * (-0.01 * s - dz) - 200.0 * (s^2.5) * vz);
                    Fz_total = max(Fz_floor, Fz_leg);
                else
                    Fz_total = 0.0;
                end
                vz_dd = (Fz_total - M * g - bworld * vz) / M;
                if (vz >= 0.94 * jumpTargetVz && dz >= -0.02 * s) || (dz > 0.035 * s && vz > 0.2 * rtScale)
                    jumpPhase = 3;
                end
            elseif jumpPhase == 3
                cR_s = 0.0; cL_s = 0.0;
                Fz_total = 0.0;
                vz_dd = -g;
                maxJumpDz = max(maxJumpDz, dz);
                if vz < 0 && dz <= 0.0
                    jumpPhase = 4;
                    tLandStart = tSub;
                end
            else
                cR_s = 1.0; cL_s = 1.0;
                vsaScale = KseaNow / max(KseaNom, 1.0);
                Kz_land = (3200.0 * (0.65 + 0.35 * vsaScale)) * (s^2);
                Dz_land = (850.0 * (1.25 - 0.25 * vsaScale)) * (s^2.5);
                Fz_total = max(0.0, M * g + Kz_land * (dzRef - dz) - Dz_land * vz);
                vz_dd = (Fz_total - M * g - bworld * vz) / M;
                if jumpPhase == 4 && (tSub - tLandStart) > 0.85 * rtScale && abs(vz) < 0.08 * rtScale
                    jumpPhase = 5;
                end
            end
        elseif strcmpi(taskName, "WalkCycle")
            phaseBias = 0.015 * s * sin(2 * pi * tSub / max(cfg.control.gaitPeriod, 0.2));
            cR_s = double((hR_s + phaseBias) >= hL_s - 0.008 * s);
            cL_s = double(hL_s >= (hR_s + phaseBias) - 0.008 * s);
            if cR_s < 0.5 && cL_s < 0.5
                if (hR_s + phaseBias) >= hL_s, cR_s = 1.0; else, cL_s = 1.0; end
            end
            hStance = (cR_s * hR_s + cL_s * hL_s) / max(cR_s + cL_s, 1e-6);
            dzTarget = 0.55 * (hStance - h0_leg) - 0.018 * s * abs(sin(2 * pi * tSub / max(cfg.control.gaitPeriod, 0.2)));
            Fz_total = max(0.0, M * g + 4500.0 * (s^2) * (dzTarget - dz) - (650.0 * (s^2.5) + bworld) * vz);
            vz_dd = (Fz_total - M * g - bworld * vz) / M;
        else
            % Reach, Baseball & Leaning: grounded double-support
            cR_s = 1.0; cL_s = 1.0;
            Fz_total = max(0.0, M * g + 4800.0 * (s^2) * (dzRef - dz) - (720.0 * (s^2.5) + bworld) * vz);
            vz_dd = (Fz_total - M * g - bworld * vz) / M;
        end

        grounded = (cR_s + cL_s) > 0.5;
        wR_s = cR_s / max(cR_s + cL_s, 1e-6);
        wL_s = cL_s / max(cR_s + cL_s, 1e-6);

        % Whole-body upper-body angular momentum coupling onto torso pitch/roll/yaw
        tauArmPitchCoup = -0.18 * (tauAct_k(15) + tauAct_k(18)) - 0.12 * tauAct_k(13);
        tauArmRollCoup  =  0.15 * (tauAct_k(16) + tauAct_k(19));
        tauArmYawCoup   = -0.22 * tauAct_k(14) - 0.12 * (tauAct_k(15) - tauAct_k(18));

        if grounded
            if cR_s > 0.5 && cL_s > 0.5
                W_eff = W_foot + 0.85 * W_hip;
            else
                W_eff = W_foot;
            end
            rStrike = (cR_s > 0.5) && (cR_prev < 0.5);
            lStrike = (cL_s > 0.5) && (cL_prev < 0.5);
            if strcmpi(taskName, "WalkCycle") && ((rStrike && ~lStrike) || (lStrike && ~rStrike))
                dxCap = 0.28 * xLat + 1.15 * (vx / omega0);
                xStepAnchor = max(xLat - 0.42 * L_leg, min(xLat + 0.42 * L_leg, xLat + dxCap));
            elseif strcmpi(taskName, "Jump") && jumpPhase >= 4
                xStepAnchor = xStepAnchor + min(1.0, 4.0 * dt / rtScale) * (xLat - xStepAnchor);
            end
            cR_prev = cR_s;
            cL_prev = cL_s;

            % Rhythmic 3D gait / push-off asymmetry perturbations
            T_gait = max(cfg.control.gaitPeriod, 0.2);
            omegaGait = 2 * pi / T_gait;
            if strcmpi(taskName, "WalkCycle")
                tauGaitRoll = 1.6 * (s^4) * sin(omegaGait * tSub);
                xGaitSway   = 0.012 * s * (cR_s - cL_s);
                tauAsymYaw  = 0.012 * (tauAct_k(1) - tauAct_k(4));
            elseif strcmpi(taskName, "Jump")
                % Realistic bilateral asymmetry during explosive push-off and landing
                tauGaitRoll = 0.03 * (tauAct_k(7) - tauAct_k(9)) + 0.8 * (s^4) * sin(3.0 * tSub);
                xGaitSway   = 0.0;
                tauAsymYaw  = 0.02 * (tauAct_k(1) - tauAct_k(4)) + 0.5 * (s^4) * cos(2.5 * tSub);
            else
                tauGaitRoll = 0.0;
                xGaitSway   = 0.0;
                tauAsymYaw  = 0.008 * (tauAct_k(1) - tauAct_k(4));
            end

            % Sagittal dynamics & ZMP
            tauSagBal = (tauBalLeg(1) + tauBalLeg(4)) / 0.28 + (tauBalLeg(3) + tauBalLeg(6)) / 0.32;
            tauSagFoot = -M * g * max(-L_foot, min(L_foot, 0.25 * (y - yCoMRef) + 0.20 * L_thigh * (qx - qxPitchRef)));
            qx_dd = (mt * g * lt * (qx - qxPitchRef) - (bpitch + bworld) * wx + ...
                     0.42 * tauSagBal + tauSagFoot + tauArmPitchCoup + 0.35 * zc * Fy_push) / Ipitch;

            if strcmpi(taskName, "WalkCycle")
                F_drive_y = (2.8 * M / rtScale) * (vWalkRef - vy) - 0.45 * M * g * qx;
            else
                F_drive_y = -6.0 * M * (y - yCoMRef) - (4.5 * M / rtScale) * vy - 0.35 * M * g * (qx - qxPitchRef);
            end
            F_tract_max = cfg.contact.staticFriction * Fz_total;
            F_drive_y = max(-F_tract_max, min(F_tract_max, F_drive_y));
            vy_dd = (F_drive_y - bworld * vy + Fy_push) / M;

            % Lateral dynamics & ZMP
            tauLatBal = (tauBalLeg(7) + tauBalLeg(9)) / 0.70;
            tauAnkR   = tauBalLeg(8) + tauBalLeg(10);
            xCoP = xStepAnchor + xGaitSway + max(-W_eff, min(W_eff, 1.25 * (xLat - xStepAnchor) - 1.15 * tauAnkR / max(Fz_total, 1.0)));
            tauFootRoll = -M * g * max(-W_foot, min(W_foot, 0.35 * (xLat - xCoP) + 0.70 * zc * qy));
            qy_dd = (mt * g * lt * qy - (broll + bworld) * wy + ...
                     0.40 * tauLatBal + 0.30 * tauAnkR + tauFootRoll + tauGaitRoll + tauArmRollCoup + 0.42 * zc * Fx_push) / Iroll;

            if strcmpi(taskName, "WalkCycle")
                F_lipm_x = M * (g / zc) * (xLat - xCoP) - 2.4 * M * (xLat - xCoMRef) - (2.0 * M / rtScale) * vx;
            else
                F_lipm_x = M * (g / zc) * (xLat - xCoP) - 4.5 * M * (xLat - xCoMRef) - (3.5 * M / rtScale) * vx;
            end
            F_lipm_x = max(-F_tract_max, min(F_tract_max, F_lipm_x));
            vx_dd = (F_lipm_x - bworld * vx + Fx_push) / M;

            % Yaw dynamics (hip yaw bracing + upper-body swing reaction)
            tauYawHip = 0.0;
            if enableYaw
                tauYawHip = 0.65 * (tauAct_k(11) + tauAct_k(12));
            end
            qz_dd = (tauYawHip + tauArmYawCoup + tauAsymYaw + 0.03 * s * Fx_push + Tz_push - 24.0 * (s^4) * qz - (byaw + bworld) * wz) / Iyaw;

            % 3D GRF & unclipped signed ZMP margin
            grfR_k = [wR_s * F_lipm_x; wR_s * F_drive_y; wR_s * Fz_total];
            grfL_k = [wL_s * F_lipm_x; wL_s * F_drive_y; wL_s * Fz_total];
            fzNorm = max(Fz_total, 0.5 * M * g);
            if strcmpi(taskName, "WalkCycle")
                zmpX_k = xCoP + 0.08 * (zc / fzNorm) * Fx_push - (tauArmRollCoup * 0.08) / fzNorm;
            else
                zmpX_k = xLat - (zc / max(g + vz_dd, 0.5 * g)) * (F_lipm_x / M) + 0.08 * (zc / fzNorm) * Fx_push - (tauArmRollCoup * 0.15) / fzNorm;
            end
            zmpY_k = y - (zc / max(g + vz_dd, 0.5 * g)) * (F_drive_y / M) + 0.08 * (zc / fzNorm) * Fy_push + (tauSagFoot + 0.2 * tauArmPitchCoup) / fzNorm;
            xSup_k = xStepAnchor + xGaitSway;
            wEff_k = W_eff;
            zmpM_k = min(W_eff - abs(zmpX_k - xSup_k), L_foot - abs(zmpY_k - y));
        else
            % Airborne conservation of angular momentum
            cR_prev = 0.0; cL_prev = 0.0;
            qx_dd = (tauArmPitchCoup - bpitch * wx) / Ipitch;
            qy_dd = (tauArmRollCoup  - broll * wy) / Iroll;
            qz_dd = (tauArmYawCoup   - byaw * wz) / Iyaw;
            vx_dd = Fx_push / M;
            vy_dd = Fy_push / M;
            grfR_k = [0; 0; 0];
            grfL_k = [0; 0; 0];
            zmpX_k = NaN;
            zmpY_k = NaN;
            zmpM_k = NaN;
        end

        % Semi-implicit integration
        wx = wx + dt * qx_dd; wy = wy + dt * qy_dd; wz = wz + dt * qz_dd;
        qx = qx + dt * wx;    qy = qy + dt * wy;    qz = qz + dt * wz;
        vx = vx + dt * vx_dd; vy = vy + dt * vy_dd; vz = vz + dt * vz_dd;
        xLat = xLat + dt * vx; y = y + dt * vy; dz = dz + dt * vz;

        % Baseball ballistic integration & Jacobian-based bat-ball impact physics
        if strcmpi(taskName, "Baseball")
            pPelvisNow = [xLat; y; geom.zHip0 + dz];
            [~, pBatSub, ~, J_bat] = computeArmFk(q, pPelvisNow, [qx; qy; qz], 1, geom);
            dBatBall = norm(pBatSub - pBall);
            minBallDist = min(minBallDist, dBatBall);
            if ~ballHit && dBatBall <= 0.09 * s && tSub >= 0.4 * tStrikeEst
                ballHit = true;
                vBat = [vx; vy; vz] + cross([wx; wy; wz], pBatSub - pPelvisNow) + J_bat * qd([13 14 15 16 17]);
                nHit = vBat / max(norm(vBat), 0.1);
                vRel = vBall - vBat;
                eRest = 0.55;
                vBallNew = vBat + vRel - (1.0 + eRest) * dot(vRel, nHit) * nHit;
                mBall = 0.145 * (s^3);
                F_imp = mBall * (vBallNew - vBall) / dt;
                tauImp = -J_bat.' * F_imp;
                tauImpactArm([13 14 15 16 17]) = max(-0.8 * Tmax_vec([13 14 15 16 17]), ...
                                                 min( 0.8 * Tmax_vec([13 14 15 16 17]), tauImp));
                vBall = vBallNew;
            end
            vBall(3) = vBall(3) - g * dt;
            pBall = pBall + dt * vBall;
        end
    end
end

%% 6. Pack outputs compatible with humanoid.computeMetrics
idx = 1:kEnd;
tOut = tGrid(idx);

logsout = struct();
logsout.torsoPitch           = timeseries(log_qx(idx),     tOut, 'Name', 'torsoPitch');
logsout.torsoRoll            = timeseries(log_qy(idx),     tOut, 'Name', 'torsoRoll');
logsout.torsoYaw             = timeseries(log_qz(idx),     tOut, 'Name', 'torsoYaw');
logsout.lateralPosition      = timeseries(log_xLat(idx),   tOut, 'Name', 'lateralPosition');
logsout.verticalDisplacement = timeseries(log_dz(idx),     tOut, 'Name', 'verticalDisplacement');
logsout.forwardPosition      = timeseries(log_yPos(idx),   tOut, 'Name', 'forwardPosition');
logsout.mechPower            = timeseries(log_pMech(idx),  tOut, 'Name', 'mechPower');
logsout.elecPower            = timeseries(log_pElec(idx),  tOut, 'Name', 'elecPower');
logsout.jointTorques         = timeseries(log_tau(idx,:),  tOut, 'Name', 'jointTorques');
logsout.motorCurrents        = timeseries(log_curr(idx,:), tOut, 'Name', 'motorCurrents');
logsout.taskState            = timeseries(log_task(idx),   tOut, 'Name', 'taskState');
logsout.isdone               = timeseries(log_done(idx),   tOut, 'Name', 'isdone');
logsout.zmpX                 = timeseries(log_zmpX(idx),   tOut, 'Name', 'zmpX');
logsout.zmpY                 = timeseries(log_zmpY(idx),   tOut, 'Name', 'zmpY');
logsout.zmpMargin            = timeseries(log_zmpM(idx),   tOut, 'Name', 'zmpMargin');
logsout.zmpMarginRaw         = timeseries(log_zmpM(idx),   tOut, 'Name', 'zmpMarginRaw');
logsout.xSupCenter           = timeseries(log_xSup(idx),   tOut, 'Name', 'xSupCenter');
logsout.supportHalfWidth     = timeseries(log_wEff(idx),   tOut, 'Name', 'supportHalfWidth');
logsout.grfRight             = timeseries(log_grfR(idx,:), tOut, 'Name', 'grfRight');
logsout.grfLeft              = timeseries(log_grfL(idx,:), tOut, 'Name', 'grfLeft');

if strcmpi(taskName, "Jump")
    logsout.jumpHeight = timeseries(log_taskErr(idx), tOut, 'Name', 'jumpHeight');
elseif strcmpi(taskName, "Reach")
    logsout.reachError = timeseries(log_taskErr(idx), tOut, 'Name', 'reachError');
elseif strcmpi(taskName, "Baseball")
    logsout.baseballHitError = timeseries(log_taskErr(idx), tOut, 'Name', 'baseballHitError');
elseif strcmpi(taskName, "Leaning")
    logsout.leanError = timeseries(log_taskErr(idx), tOut, 'Name', 'leanError');
end

finiteZmp = log_zmpM(idx);
finiteZmp = finiteZmp(isfinite(finiteZmp));
zmpMinVal = NaN;
if ~isempty(finiteZmp)
    zmpMinVal = min(finiteZmp);
end

leanErrRms = NaN;
if strcmpi(taskName, "Leaning")
    holdMask = (tOut >= tLeanRamp) & (tOut <= tLeanHoldEnd);
    if any(holdMask)
        leanErrRms = sqrt(mean((rad2deg(log_qx(idx(holdMask))) - log_leanCmdDeg(idx(holdMask))).^2));
    else
        leanErrRms = sqrt(mean(log_taskErr(idx).^2));
    end
end

simOut = struct();
simOut.tout    = tOut;
simOut.yout    = log_taskErr(idx);
simOut.logsout = logsout;
simOut.meta    = struct( ...
    'taskMode',          char(taskName), ...
    'dynamicsMode',      char(dynMode), ...
    'numDofs',           nJ, ...
    'jointAngles',       log_q(idx,:), ...
    'jointVelocities',   log_qd(idx,:), ...
    'grfRight',          log_grfR(idx,:), ...
    'grfLeft',           log_grfL(idx,:), ...
    'zmpX',              log_zmpX(idx), ...
    'zmpY',              log_zmpY(idx), ...
    'zmpMargin',         log_zmpM(idx), ...
    'zmpMarginRaw',      log_zmpM(idx), ...
    'zmpMarginMin_m',    zmpMinVal, ...
    'zmpMarginRawMin_m', zmpMinVal, ...
    'handRightPos_m',    log_handR(idx,:), ...
    'ballPos_m',         log_ball(idx,:), ...
    'vsaStiffness_Nm',   log_kVsa(idx), ...
    'jumpHeight_m',      ternScalar(strcmpi(taskName, "Jump"), max(maxJumpDz, max(log_dz(idx))), NaN), ...
    'reachError_m',      ternScalar(strcmpi(taskName, "Reach"), log_taskErr(kEnd), NaN), ...
    'baseballHitError_m',ternScalar(strcmpi(taskName, "Baseball"), minBallDist, NaN), ...
    'leanError_deg',     leanErrRms, ...
    'ballHit',           ballHit);

end

%% ========================================================================
function val = ternScalar(cond, a, b)
    if cond, val = a; else, val = b; end
end

function [qMin, qMax, Kp, Kd, Tmax] = buildJointSpecs(cfg, s)
    jl = cfg.jointLimits;
    qMin = deg2rad([ ...
        jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit; ...
        jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit; ...
        jl.hipRollLowerLimit;    jl.ankleRollLowerLimit; ...
        jl.hipRollLowerLimit;    jl.ankleRollLowerLimit; ...
        -25; -25; -25; -45; -30; -90; 0; -30; -30; 0]);
    qMax = deg2rad([ ...
        jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit; ...
        jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit; ...
        jl.hipRollUpperLimit;    jl.ankleRollUpperLimit; ...
        jl.hipRollUpperLimit;    jl.ankleRollUpperLimit; ...
        25; 25; 35; 45; 120; 30; 125; 120; 90; 125]);

    c = cfg.controller;
    kpHy = fieldOr(c, 'hipYawStiffness', 70.0 * s^4);
    kdHy = fieldOr(c, 'hipYawDamping', 1.5 * s^4.5);
    kpWp = fieldOr(c, 'waistPitchStiffness', 140.0 * s^4);
    kdWp = fieldOr(c, 'waistPitchDamping', 4.0 * s^4.5);
    kpWy = fieldOr(c, 'waistYawStiffness', 110.0 * s^4);
    kdWy = fieldOr(c, 'waistYawDamping', 3.0 * s^4.5);
    kpSh = fieldOr(c, 'shoulderStiffness', 45.0 * s^4);
    kdSh = fieldOr(c, 'shoulderDamping', 1.5 * s^4.5);
    kpEl = fieldOr(c, 'elbowStiffness', 35.0 * s^4);
    kdEl = fieldOr(c, 'elbowDamping', 1.0 * s^4.5);

    Kp = [ ...
        c.hipFrontalStiffness; c.kneeStiffness; c.ankleStiffness; ...
        c.hipFrontalStiffness; c.kneeStiffness; c.ankleStiffness; ...
        c.hipRollStiffness;    c.ankleRollStiffness; ...
        c.hipRollStiffness;    c.ankleRollStiffness; ...
        kpHy; kpHy; kpWp; kpWy; ...
        kpSh; kpSh; kpEl; kpSh; kpSh; kpEl];
    Kd = [ ...
        c.hipFrontalDamping; c.kneeDamping; c.ankleDamping; ...
        c.hipFrontalDamping; c.kneeDamping; c.ankleDamping; ...
        c.hipRollDamping;    c.ankleRollDamping; ...
        c.hipRollDamping;    c.ankleRollDamping; ...
        kdHy; kdHy; kdWp; kdWy; ...
        kdSh; kdSh; kdEl; kdSh; kdSh; kdEl];
    tl = cfg.torqueLimits;
    tHy = fieldOr(tl, 'hipYaw', 50.0 * s^4);
    tWp = fieldOr(tl, 'waistPitch', 120.0 * s^4);
    tWy = fieldOr(tl, 'waistYaw', 90.0 * s^4);
    tSh = fieldOr(tl, 'shoulder', 50.0 * s^4);
    tEl = fieldOr(tl, 'elbow', 40.0 * s^4);
    Tmax = [ ...
        tl.hipFrontal; tl.knee; tl.ankle; ...
        tl.hipFrontal; tl.knee; tl.ankle; ...
        tl.hipRoll;    tl.ankleRoll; ...
        tl.hipRoll;    tl.ankleRoll; ...
        tHy; tHy; tWp; tWy; ...
        tSh; tSh; tEl; tSh; tSh; tEl];
end

function v = fieldOr(st, fname, defaultVal)
    if isfield(st, fname)
        v = st.(fname);
    else
        v = defaultVal;
    end
end

function ap = buildActuatorParams(cfg, s)
    a = cfg.actuator;
    ap = struct();
    ap.s       = s;
    ap.N_gear  = a.gearRatio;
    ap.Kt      = a.Kt;
    ap.Ke      = a.Ke;
    ap.Ra      = a.Ra;
    ap.Vmax    = a.Vmax;
    ap.Imax    = a.Imax;
    ap.Jref    = max(a.Jrotor * a.gearRatio^2, 1e-4);
    ap.bRotor  = a.bRotor;
    ap.bRef    = a.bRotor * a.gearRatio^2;
    ap.eta     = max(a.etaGear, 0.1);
    ap.KseaNom = a.seaStiffness;
    ap.DseaNom = a.seaDamping;
    ap.K_vsaMin = fieldOr(a, 'vsaStiffnessMin', 120.0 * s^4);
    ap.K_vsaMax = fieldOr(a, 'vsaStiffnessMax', 700.0 * s^4);
    ap.D_vsaMin = fieldOr(a, 'vsaDampingMin',   1.5 * s^4.5);
    ap.D_vsaMax = fieldOr(a, 'vsaDampingMax',   8.0 * s^4.5);

    % Hydraulic params (mode 5)
    hCfg = struct();
    if isfield(a, 'hydraulic') && isstruct(a.hydraulic)
        hCfg = a.hydraulic;
    end
    hydKp = 1.6;
    if isfield(cfg, 'control') && isfield(cfg.control, 'hydraulic') && isfield(cfg.control.hydraulic, 'pressureKp')
        hydKp = cfg.control.hydraulic.pressureKp;
    end
    PsH = fieldOr(hCfg, 'supplyPressure_Pa', fieldOr(a, 'hydMaxPressure_Pa', 2.1e7 * s));
    ApH = fieldOr(hCfg, 'pistonArea_m2',     fieldOr(a, 'hydPistonArea_m2',  3.0e-4 * s^2));
    rH  = fieldOr(hCfg, 'momentArm_m',       fieldOr(a, 'hydMomentArm_m',    0.025 * s));
    ap.hyd = struct( ...
        'Ps',       PsH, ...
        'Ap',       ApH, ...
        'rArm',     rH, ...
        'kv',       fieldOr(hCfg, 'valveGain',      2.2e-4 * s^2.5), ...
        'cLeak',    fieldOr(hCfg, 'leakageCoeff',   fieldOr(a, 'hydLeakageCoeff', 1.0e-12 * s^1.5)), ...
        'beta',     fieldOr(hCfg, 'bulkModulus_Pa', fieldOr(a, 'hydBulkMod_Pa',   1.4e9 * s)), ...
        'V0',       fieldOr(hCfg, 'chamberVol_m3',  ApH * 0.08 * s), ...
        'etaPump',  max(0.1, fieldOr(hCfg, 'pumpEfficiency', fieldOr(a, 'hydEta', 0.82))), ...
        'tauValve', max(1e-4, fieldOr(hCfg, 'tauValve_s',    fieldOr(a, 'hydValveTau_s', 0.012 * sqrt(s)))), ...
        'damping',  fieldOr(hCfg, 'damping_Nms',    3.2 * s^4.5), ...
        'Tmax',     fieldOr(hCfg, 'maxTorque_Nm',   PsH * ApH * rH), ...
        'Kp',       hydKp);

    % Pneumatic McKibben params (mode 6)
    pCfg = struct();
    if isfield(a, 'pneumatic') && isstruct(a.pneumatic)
        pCfg = a.pneumatic;
    end
    ap.pneu = struct( ...
        'Ps',         fieldOr(pCfg, 'supplyPressure_Pa',   fieldOr(a, 'pneuMaxPressure_Pa', 6.0e5 * s)), ...
        'Fmax',       fieldOr(pCfg, 'maxForce_N',          fieldOr(a, 'pneuK_N',            4200.0 * s^3)), ...
        'rArm',       fieldOr(pCfg, 'momentArm_m',         fieldOr(a, 'pneuMomentArm_m',    0.035 * s)), ...
        'L0',         fieldOr(pCfg, 'restLength_m',        fieldOr(a, 'pneuRestLength_m',   0.22 * s)), ...
        'braidAngle', fieldOr(pCfg, 'braidAngle_rad',      deg2rad(25.0)), ...
        'tauP',       max(1e-4, fieldOr(pCfg, 'tauPressure_s', fieldOr(a, 'pneuTau_s', 0.045 * sqrt(s)))), ...
        'kPass',      fieldOr(pCfg, 'passiveStiffness_Nm', 65.0 * s^4), ...
        'dPass',      fieldOr(pCfg, 'passiveDamping_Nms',  fieldOr(a, 'pneuDamping_Nms',    3.0 * s^4.5)), ...
        'etaComp',    max(0.1, fieldOr(pCfg, 'compressorEff', fieldOr(a, 'pneuEta', 0.68))));
    ap.pneu.Vch = pi * ((0.015 * s)^2) * ap.pneu.L0;
end

function [Fz_legR, Fz_legL] = computeLegExtensionThrust(q, qx, tauAct, L_thigh, L_shank, s)
    % Virtual-work vertical thrust from knee/hip extension & ankle plantarflexion
    th1R = qx + q(1);
    th2R = qx + q(1) + q(2);
    J_zR = [-L_thigh * sin(th1R) - L_shank * sin(th2R); -L_shank * sin(th2R)];
    fKneeHipR = (J_zR(1) * tauAct(1) + J_zR(2) * tauAct(2)) / (dot(J_zR, J_zR) + (0.045 * s)^2);
    fAnkR = -tauAct(3) / max(0.12 * s, 1e-3);
    Fz_legR = max(0.0, fKneeHipR + fAnkR);

    th1L = qx + q(4);
    th2L = qx + q(4) + q(5);
    J_zL = [-L_thigh * sin(th1L) - L_shank * sin(th2L); -L_shank * sin(th2L)];
    fKneeHipL = (J_zL(1) * tauAct(4) + J_zL(2) * tauAct(5)) / (dot(J_zL, J_zL) + (0.045 * s)^2);
    fAnkL = -tauAct(6) / max(0.12 * s, 1e-3);
    Fz_legL = max(0.0, fKneeHipL + fAnkL);
end

function ss = initSensorState(cfg, torso0, joint0)
    sn = cfg.sensors;
    needRng = (sn.enableNoise > 0.5) || (sn.enableVision > 0.5);
    if needRng
        rngStream = RandStream('mt19937ar', 'Seed', sn.noiseSeed);
    else
        rngStream = [];
    end
    dSteps = max(0, round(fieldOr(sn, 'sensorDelaySteps', 0)));
    ss = struct( ...
        'rngStream',   rngStream, ...
        'delaySteps',  dSteps, ...
        'torsoBuf',    repmat(torso0(:), 1, dSteps + 1), ...
        'jointBuf',    repmat(joint0(:), 1, dSteps + 1), ...
        'bufIdx',      1);
end

function [torsoMeas, jointMeas, pBallMeas, reachMeas, ss] = stepSensorPipeline( ...
        torsoTrue, jointTrue, pBallTrue, reachTrue, ss, cfg)
    sn = cfg.sensors;
    s = cfg.sizing.scale;
    rtS = sqrt(s);
    nJ = numel(jointTrue) / 2;

    torsoNoisy = torsoTrue;
    jointNoisy = jointTrue;

    % IMU biases (accelerometer bias mapped to attitude tilt + gyro bias)
    bAcc = fieldOr(sn, 'imuBiasAccel_mps2', 0.0);
    bGyr = fieldOr(sn, 'imuBiasGyro_radps', 0.0);
    if bAcc ~= 0.0
        tiltBias = atan2(bAcc, 9.81);
        torsoNoisy(1) = torsoNoisy(1) + tiltBias;
        torsoNoisy(2) = torsoNoisy(2) + 0.5 * tiltBias;
    end
    if bGyr ~= 0.0
        torsoNoisy(4:6) = torsoNoisy(4:6) + bGyr;
    end

    % Gaussian sensor noise
    if sn.enableNoise > 0.5 && ~isempty(ss.rngStream)
        wT = randn(ss.rngStream, 11, 1);
        wJ = randn(ss.rngStream, 2 * nJ, 1);
        torsoNoisy = torsoNoisy + [ ...
            sn.imuAngleNoiseStd * wT(1:3); ...
            sn.imuRateNoiseStd  * wT(4:6); ...
            (0.003 * s)         * wT(7:8); ...
            (0.012 * rtS)       * wT(9:11)];
        jointNoisy = jointNoisy + [ ...
            sn.angleNoiseStd * wJ(1:nJ); ...
            sn.velNoiseStd   * wJ((nJ+1):(2*nJ))];
    end

    % Optional ADC quantization
    qBits = round(fieldOr(sn, 'quantBits', 0));
    if qBits > 0
        levels = max(2, 2^qBits - 1);
        tSpan = [pi; pi; pi; 20/rtS; 20/rtS; 20/rtS; 2*s; 2*s; 10*rtS; 10*rtS; 10*rtS];
        torsoNoisy = round((torsoNoisy ./ tSpan) * (levels / 2)) .* (tSpan / (levels / 2));
        jSpan = [pi * ones(nJ, 1); (20 / rtS) * ones(nJ, 1)];
        jointNoisy = round((jointNoisy ./ jSpan) * (levels / 2)) .* (jSpan / (levels / 2));
    end

    % Optional discrete sensor delay buffer
    if ss.delaySteps > 0
        nBuf = ss.delaySteps + 1;
        ss.torsoBuf(:, ss.bufIdx) = torsoNoisy;
        ss.jointBuf(:, ss.bufIdx) = jointNoisy;
        readIdx = mod(ss.bufIdx, nBuf) + 1;
        torsoMeas = ss.torsoBuf(:, readIdx);
        jointMeas = ss.jointBuf(:, readIdx);
        ss.bufIdx = readIdx;
    else
        torsoMeas = torsoNoisy;
        jointMeas = jointNoisy;
    end

    % Vision target/ball noise
    pBallMeas = pBallTrue;
    reachMeas = reachTrue;
    if sn.enableVision > 0.5 && ~isempty(ss.rngStream)
        visStd = fieldOr(sn, 'visionNoiseStd_m', fieldOr(sn, 'visionNoiseStd', 0.015 * s));
        pBallMeas = pBallTrue + visStd * randn(ss.rngStream, 3, 1);
        reachMeas = reachTrue + visStd * randn(ss.rngStream, 3, 1);
    end
end

function [pHand, pBat, J_hand, J_bat] = computeArmFk(q, pPelvis, attTorso, sideSign, geom)
    % SideSign = +1 for Right arm (15:17), -1 for Left arm (18:20)
    [pHand, pBat] = evalArmFkPos(q, pPelvis, attTorso, sideSign, geom);
    if nargout > 2
        if sideSign > 0
            actIdx = [13, 14, 15, 16, 17];
        else
            actIdx = [13, 14, 18, 19, 20];
        end
        J_hand = zeros(3, 5);
        J_bat  = zeros(3, 5);
        epsJ = 1e-5;
        for c = 1:5
            qp = q;
            qp(actIdx(c)) = qp(actIdx(c)) + epsJ;
            [ph, pb] = evalArmFkPos(qp, pPelvis, attTorso, sideSign, geom);
            J_hand(:, c) = (ph - pHand) / epsJ;
            J_bat(:, c)  = (pb - pBat)  / epsJ;
        end
    end
end

function [pHand, pBat] = evalArmFkPos(q, pPelvis, attTorso, sideSign, geom)
    qx = attTorso(1); qy = attTorso(2); qz = attTorso(3);
    waistP = q(13); waistY = q(14);
    if sideSign > 0
        shP = q(15); shR = q(16); elbP = q(17);
    else
        shP = q(18); shR = q(19); elbP = q(20);
    end

    thetaP = qx + waistP;
    thetaY = qz + waistY;
    thetaR = qy;

    cY = cos(thetaY); sY = sin(thetaY);
    cP = cos(thetaP); sP = sin(thetaP);
    cR = cos(thetaR); sR = sin(thetaR);
    R_torso = [ ...
        cY * cR - sY * sP * sR, -sY * cP, cY * sR + sY * sP * cR; ...
        sY * cR + cY * sP * sR,  cY * cP, sY * sR - cY * sP * cR; ...
       -cP * sR,                 sP,      cP * cR];

    pWaist = pPelvis + [0; 0; geom.zWaist];
    pShLocal = [sideSign * geom.W_sh; 0; geom.L_torso];

    uArmLocal = [ ...
        sideSign * geom.L_uArm * sin(shR); ...
        geom.L_uArm * sin(shP) * cos(shR); ...
       -geom.L_uArm * cos(shP) * cos(shR)];
    fArmLocal = [ ...
        sideSign * geom.L_fArm * sin(shR); ...
        geom.L_fArm * sin(shP + elbP) * cos(shR); ...
       -geom.L_fArm * cos(shP + elbP) * cos(shR)];

    pHandLocal = pShLocal + uArmLocal + fArmLocal;
    pHand = pWaist + R_torso * pHandLocal;

    batDirLocal = [0.45; 0.88; -0.10];
    batDirLocal = batDirLocal / max(norm(batDirLocal), 1e-6);
    pBat = pHand + R_torso * (geom.L_bat * batDirLocal);
end

function [qRef, dzRef, taskCode, jumpPhase] = evalJumpPolicy(t, dz, vz, tPreload, vTakeoff, jumpPhase, q, geom, cfg)
    s = geom.s;
    qRef = zeros(20, 1);
    if jumpPhase == 1
        frac = min(1.0, t / max(tPreload, 0.05));
        sF = 0.5 - 0.5 * cos(pi * frac);
        qRef(1:6)   = deg2rad([-22; 40; -18; -22; 40; -18]) + sF * deg2rad([-28; 45; -17; -28; 45; -17]);
        qRef(13)    = sF * deg2rad(12);
        qRef(15:17) = sF * deg2rad([-30; -12; 25]);
        qRef(18:20) = sF * deg2rad([-30; 12; 25]);
        dzRef = -0.22 * s * sF;
        taskCode = 2.1;
        if t >= tPreload
            jumpPhase = 2;
        end
    elseif jumpPhase == 2
        qRef(1:6)   = deg2rad([-5; 10; -18; -5; 10; -18]);
        qRef(13)    = deg2rad(-2);
        qRef(15:17) = deg2rad([88; -15; 40]);
        qRef(18:20) = deg2rad([88; 15; 40]);
        dzRef = 0.04 * s;
        taskCode = 2.2;
        if vz >= 0.96 * vTakeoff && dz >= -0.02 * s
            jumpPhase = 3;
        end
    elseif jumpPhase == 3
        tuck = max(0.0, min(1.0, vz / max(vTakeoff, 0.5)));
        qRef(1:6)   = deg2rad([-26 - 14 * tuck; 50 + 25 * tuck; -24 - 11 * tuck; ...
                               -26 - 14 * tuck; 50 + 25 * tuck; -24 - 11 * tuck]);
        qRef(15:17) = deg2rad([45; -15; 50]);
        qRef(18:20) = deg2rad([45; 15; 50]);
        dzRef = dz;
        taskCode = 2.3;
    elseif jumpPhase == 4
        crouchAbs = min(0.20 * s, max(0.0, -0.08 * vz / max(sqrt(s), 0.1)));
        qRef(1:6)   = deg2rad([-36; 68; -32; -36; 68; -32]);
        qRef(13)    = deg2rad(8);
        qRef(15:17) = deg2rad([20; -18; 45]);
        qRef(18:20) = deg2rad([20; 18; 45]);
        dzRef = -0.10 * s - crouchAbs;
        taskCode = 2.4;
    else
        qRef(1:6)   = deg2rad([-22; 40; -18; -22; 40; -18]);
        qRef(15:17) = deg2rad([10; -8; 25]);
        qRef(18:20) = deg2rad([10; 8; 25]);
        dzRef = 0.0;
        taskCode = 2.5;
    end
    qRef(7:12) = q(7:12) * 0.0;
    if isfield(cfg.control, 'taskSchedule') && dz < -0.5 * s
        dzRef = 0.0;
    end
end

function [qRef, xCoMRef, yCoMRef, errDist] = evalReachPolicy(t, reachT, p0, pTgt, pNow, q, pPelvis, attTorso, geom)
    s = geom.s;
    tau = min(1.0, max(0.0, t / reachT));
    minJerk = 10 * tau^3 - 15 * tau^4 + 6 * tau^5;
    pDes = p0 + minJerk * (pTgt - p0);

    actIdx = [13, 14, 15, 16, 17];
    qIk = q;
    for iter = 1:4
        [pCur, ~, J_hand] = computeArmFk(qIk, pPelvis, attTorso, 1, geom);
        ePos = pDes - pCur;
        if norm(ePos) < 1e-4
            break;
        end
        lambda = 0.02 * s;
        dq = (J_hand.' * J_hand + (lambda^2) * eye(numel(actIdx))) \ (J_hand.' * ePos);
        qIk(actIdx) = qIk(actIdx) + 0.65 * max(-0.25, min(0.25, dq));
    end

    qRef = qIk;
    qRef(1:6) = deg2rad([-24; 44; -20; -24; 44; -20]);
    qRef(18) = -0.35 * qIk(15) + deg2rad(10);
    qRef(19) = deg2rad(15) + 0.25 * abs(qIk(16));
    qRef(20) = deg2rad(30);

    xCoMRef = max(-0.04 * s, min(0.04 * s, -0.15 * (pDes(1) - pPelvis(1))));
    yCoMRef = max(-0.05 * s, min(0.05 * s, -0.12 * (pDes(2) - pPelvis(2))));
    errDist = norm(pTgt - pNow);
end

function [qRef, xCoMRef, yCoMRef, hitDist] = evalBaseballPolicy(t, tStrike, pBall, vBall, strikeZone, pBatNow, q, pPelvis, attTorso, geom)
    s = geom.s;
    qRef = zeros(20, 1);
    qRef(1:6) = deg2rad([-28; 50; -22; -28; 50; -22]);

    tToZone = max(0.0, (strikeZone(2) - pBall(2)) / min(-0.5, vBall(2)));
    if vBall(2) < -0.5 && t <= tStrike + 0.05 && tToZone < 1.2 * tStrike
        pAim = pBall + vBall * tToZone + [0; 0; -0.5 * 9.81 * tToZone^2];
    else
        pAim = strikeZone;
    end

    qStrike = qRef;
    qStrike(13:17) = deg2rad([10; 8; 48; -18; 58]);
    actIdx = [13, 14, 15, 16, 17];
    for iter = 1:12
        [~, pBatCur, ~, J_bat] = computeArmFk(qStrike, pPelvis, attTorso, 1, geom);
        eBat = pAim - pBatCur;
        if norm(eBat) < 1e-4 * s, break; end
        dq = (J_bat.' * J_bat + (0.01 * s)^2 * eye(numel(actIdx))) \ (J_bat.' * eBat);
        qStrike(actIdx) = qStrike(actIdx) + 0.75 * max(-0.35, min(0.35, dq));
    end

    qWindup = zeros(20, 1);
    qWindup(13:17) = deg2rad([8; -32; 38; -26; 86]);

    tWindup = 0.25 * tStrike;
    tSwingEnd = 1.15 * tStrike;
    if t < tWindup
        qRef(13:17) = qWindup(13:17);
        qRef(18:20) = deg2rad([38; 18; 78]);
        xCoMRef = -0.02 * s;
        yCoMRef = -0.02 * s;
    elseif t <= tSwingEnd
        tau = min(1.20, max(0.0, (t - tWindup) / max(0.98 * tStrike - tWindup, 0.08)));
        tauClamped = min(1.0, tau);
        swingPhase = 0.5 - 0.5 * cos(pi * tauClamped);
        qRef(13:17) = (1.0 - swingPhase) * qWindup(13:17) + swingPhase * qStrike(13:17);
        if tau > 1.05
            qRef(14) = qStrike(14) + deg2rad(18) * (tau - 1.05) / 0.15;
        end
        qRef(18:20) = deg2rad([28 - 18 * swingPhase; 20; 65]);
        xCoMRef = 0.01 * s * (2 * swingPhase - 1);
        yCoMRef = 0.02 * s * swingPhase;
    else
        qRef(13:14) = deg2rad([4; 12]);
        qRef(15:17) = deg2rad([42; 6; 45]);
        qRef(18:20) = deg2rad([15; 15; 40]);
        xCoMRef = 0.0;
        yCoMRef = 0.0;
    end
    if any(isnan(q))
        hitDist = NaN;
    else
        hitDist = norm(pBatNow - pBall);
    end
end

function [qRef, qxPitchRef, dzRef, xCoMRef, yCoMRef, taskCode] = evalLeaningPolicy( ...
        t, tRamp, tHoldEnd, Tf, leanAngleDeg, geom)
    s = geom.s;
    leanRad = max(-deg2rad(22.0), min(deg2rad(22.0), deg2rad(leanAngleDeg)));
    qBase = deg2rad(-2.0);
    tReturn = min(Tf - tHoldEnd, 0.8 * sqrt(s));

    if t < tRamp
        f = min(1.0, max(0.0, t / max(tRamp, 0.05)));
        blend = 10 * f^3 - 15 * f^4 + 6 * f^5;
        taskCode = 6.1;
    elseif t <= tHoldEnd || tReturn <= 0.15
        blend = 1.0;
        taskCode = 6.2;
    else
        f = min(1.0, max(0.0, (t - tHoldEnd) / max(tReturn, 0.05)));
        blend = 1.0 - (10 * f^3 - 15 * f^4 + 6 * f^5);
        taskCode = 6.3;
    end

    qxPitchRef = (1.0 - blend) * qBase + blend * leanRad;
    leanFrac   = qxPitchRef / max(abs(leanRad), 1e-3) * sign(leanRad);
    if abs(leanRad) < 1e-6
        leanFrac = 0.0;
    end

    % Coordinated ankle-hip-waist-arm leaning posture keeping CoM inside foot polygon
    qRef = zeros(20, 1);
    hipBend = -22.0 + 12.0 * abs(leanFrac);
    kneeBend = 40.0 + 10.0 * abs(leanFrac);
    ankBend = -18.0 - 6.0 * leanFrac;
    qRef(1:6) = deg2rad([hipBend; kneeBend; ankBend; hipBend; kneeBend; ankBend]);
    qRef(13)  = 0.45 * qxPitchRef;
    qRef(15:17) = deg2rad([8.0 - 25.0 * leanFrac; -8.0; 28.0]);
    qRef(18:20) = deg2rad([8.0 - 25.0 * leanFrac;  8.0; 28.0]);

    dzRef   = -0.04 * s * abs(leanFrac);
    xCoMRef = 0.0;
    % Slight counter-pelvis CoM shift keeps total ZMP safely centered inside [-L_foot, L_foot]
    yCoMRef = -0.035 * s * sin(qxPitchRef);
end

function qRef = evalWalkUpperLowerRef(uCpg, cpgInfo, cfg, torsoMeas, contact, zc, L_leg)
    s = cfg.sizing.scale;
    jl = cfg.jointLimits;
    Lp = deg2rad([jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit; ...
                  jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit]);
    Up = deg2rad([jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit; ...
                  jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit]);
    qRef = zeros(20, 1);
    qRef(1:6) = (Lp + Up) / 2 + uCpg .* (Up - Lp) / 2;

    % Capture-point & CPG lateral roll references
    qy = torsoMeas(2);
    xLat = torsoMeas(7);
    vx = torsoMeas(9);
    omega0 = sqrt(9.81 / max(zc, 0.05));
    stanceBias = -0.25 * qy - 0.20 * (xLat / s);
    dxCap = 0.28 * xLat + 1.15 * (vx / omega0);
    qSwing = asin(max(-0.42, min(0.42, dxCap / L_leg)));
    swR = double(contact(1) < 0.5);
    swL = double(contact(2) < 0.5);
    qRef(7)  = (1.0 - swR) * stanceBias + swR * qSwing;
    qRef(8)  = -0.70 * swR * qSwing;
    qRef(9)  = (1.0 - swL) * stanceBias + swL * qSwing;
    qRef(10) = -0.70 * swL * qSwing;
    if isfield(cpgInfo, 'rollMod4')
        qRef(7:10) = qRef(7:10) + 0.5 * cpgInfo.rollMod4(:);
    end

    qRef(11) = cpgInfo.hipYawMod;
    qRef(12) = -cpgInfo.hipYawMod;
    qRef(13) = deg2rad(2.0);
    qRef(14) = -0.8 * cpgInfo.hipYawMod;
    qRef(15) = -0.45 * sin(cpgInfo.phaseR);
    qRef(16) = deg2rad(-6.0);
    qRef(17) = deg2rad(22.0);
    qRef(18) = -0.45 * sin(cpgInfo.phaseL);
    qRef(19) = deg2rad(6.0);
    qRef(20) = deg2rad(22.0);
end

function [tauCmd, tauBalLeg] = computeWholeBodyControl( ...
        q, qd, qRef, torso, yPos, xRef, yRef, qxPitchRef, vWalkRef, ...
        Kp, Kd, Tmax, cfg, taskName, jumpPhase, enableYaw, enableUpper)

    s = cfg.sizing.scale;
    qx = torso(1); qy = torso(2); qz = torso(3);
    wx = torso(4); wy = torso(5); wz = torso(6);
    xLat = torso(7); vx = torso(9); vy = torso(10);

    % Joint-space impedance PD
    tauPD = Kp .* (qRef - q) - Kd .* qd;

    % Whole-body LQR balance modulation on legs (zeroed during Jump airborne flight)
    tauBalLeg = zeros(12, 1);
    isAirborne = strcmpi(taskName, "Jump") && (jumpPhase == 3);
    if ~isAirborne
        K_sag = cfg.control.lqrSagittalGain;
        K_lat = cfg.control.lqrLateralGain;
        K_ap  = cfg.control.anklePitchGain;
        K_ar  = cfg.control.ankleRollGain;

        ePitch = qx - qxPitchRef;
        if ~strcmpi(taskName, "WalkCycle")
            eY  = max(-0.4 * s, min(0.4 * s, yPos - yRef));
            eVy = vy;
        else
            eY  = 0.0;
            eVy = vy - vWalkRef;
        end
        balMult = 1.0;
        if strcmpi(taskName, "Leaning")
            balMult = 2.40;
        end
        uSag  = -balMult * (0.55 * K_sag(1) * ePitch + 1.25 * K_sag(2) * wx - 0.55 * K_sag(4) * eVy - 0.35 * K_sag(3) * eY);
        uAnkP = -balMult * (0.60 * K_ap(1)  * ePitch + 1.10 * K_ap(2)  * wx - 0.25 * K_sag(4) * eVy);

        tauBalLeg(1) = 0.14 * uSag;
        tauBalLeg(4) = 0.14 * uSag;
        tauBalLeg(3) = 0.16 * uAnkP;
        tauBalLeg(6) = 0.16 * uAnkP;

        if strcmpi(taskName, "Jump") && jumpPhase == 2
            % Explosive knee/hip/ankle extension feedforward during takeoff push-off
            tauBalLeg(1) = tauBalLeg(1) + 45.0 * (s^4);
            tauBalLeg(4) = tauBalLeg(4) + 45.0 * (s^4);
            tauBalLeg(2) = -75.0 * (s^4);
            tauBalLeg(5) = -75.0 * (s^4);
            tauBalLeg(3) = tauBalLeg(3) - 35.0 * (s^4);
            tauBalLeg(6) = tauBalLeg(6) - 35.0 * (s^4);
        end

        eX = xLat - xRef;
        uLat  = -(K_lat(1) * qy + K_lat(2) * wy + 0.45 * abs(K_lat(3)) * eX + 0.45 * abs(K_lat(4)) * vx);
        uAnkR = -(K_ar(1)  * qy + K_ar(2)  * wy + 0.45 * abs(K_lat(3)) * eX + 0.45 * abs(K_lat(4)) * vx);
        tauBalLeg(7)  = 0.30 * uLat;
        tauBalLeg(9)  = 0.30 * uLat;
        tauBalLeg(8)  = 0.25 * uAnkR;
        tauBalLeg(10) = 0.25 * uAnkR;

        if enableYaw
            K_yaw = [8.0 * cfg.sizing.torqueScale, 1.5 * (s^4.5)];
            if isfield(cfg.control, 'lqrYawGain') && any(cfg.control.lqrYawGain ~= 0)
                K_yaw = cfg.control.lqrYawGain;
            end
            uYaw = -(K_yaw(1) * qz + K_yaw(2) * wz);
            tauBalLeg(11) = 0.5 * uYaw;
            tauBalLeg(12) = 0.5 * uYaw;
        end
    end

    tauCmd = tauPD;
    tauCmd(1:12) = tauCmd(1:12) + tauBalLeg;
    if ~enableYaw
        tauCmd(11:12) = 0.0;
    end
    if ~enableUpper
        tauCmd(13:20) = 0.0;
    else
        tauCmd(13) = tauCmd(13) - 8.0 * (s^4.5) * wx;
        tauCmd(14) = tauCmd(14) - 5.0 * (s^4.5) * wz;
    end
    tauCmd = max(-Tmax, min(Tmax, tauCmd));
end

function [tauAct, I_m, P_mech, P_elec, actState] = stepActuatorN( ...
        tauCmd, q, qd, actState, mode, ap, Ksea, Dsea, Tmax, dt)

    nJ = numel(tauCmd);
    pRef = max(0.005 * ap.Vmax * ap.Imax, 1e-3);

    if mode == 1
        tauAct = max(-Tmax, min(Tmax, tauCmd));
        I_m    = zeros(nJ, 1);
        P_mech = sum(abs(tauAct .* qd));
        P_elec = P_mech;
        actState.thetaM = q;
        actState.omegaM = qd;

    elseif mode == 2
        omegaMotor = ap.N_gear * qd;
        sCmd   = 0.5 * (1.0 + tanh((tauCmd .* qd) / pRef));
        etaCmd = (1.0 / ap.eta) + (ap.eta - 1.0 / ap.eta) * sCmd;
        I_cmd  = max(-ap.Imax, min(ap.Imax, tauCmd ./ (ap.N_gear * ap.Kt * etaCmd)));
        V_req  = I_cmd * ap.Ra + ap.Ke * omegaMotor;
        V_m    = max(-ap.Vmax, min(ap.Vmax, V_req));
        I_m    = max(-ap.Imax, min(ap.Imax, (V_m - ap.Ke * omegaMotor) / ap.Ra));
        sOut   = 0.5 * (1.0 + tanh(((ap.N_gear * ap.Kt * I_m) .* qd) / pRef));
        etaOut = (1.0 / ap.eta) + (ap.eta - 1.0 / ap.eta) * sOut;
        tauRaw = ap.N_gear * ap.Kt * etaOut .* I_m - ap.N_gear * ap.bRotor * omegaMotor;
        tauAct = max(-Tmax, min(Tmax, tauRaw));
        P_mech = sum(abs(tauAct .* qd));
        P_elec = sum(max(0.0, V_m .* I_m));
        actState.thetaM = q;
        actState.omegaM = qd;

    elseif mode == 3 || mode == 4
        nActSub = 4;
        dtAct = dt / nActSub;
        thetaM = actState.thetaM;
        omegaM = actState.omegaM;
        kdSea  = 0.25 * sqrt(ap.Jref * max(Ksea, 1e-3));
        tauSea = zeros(nJ, 1);
        I_m    = zeros(nJ, 1);
        V_m    = zeros(nJ, 1);
        for aSub = 1:nActSub
            tauSea      = Ksea * (thetaM - q) + Dsea * (omegaM - qd);
            tauMotorCmd = tauCmd + 0.5 * (tauCmd - tauSea) - kdSea * (omegaM - qd);
            omegaMotor  = ap.N_gear * omegaM;
            sCmd   = 0.5 * (1.0 + tanh((tauMotorCmd .* omegaM) / pRef));
            etaCmd = (1.0 / ap.eta) + (ap.eta - 1.0 / ap.eta) * sCmd;
            I_cmd  = max(-ap.Imax, min(ap.Imax, tauMotorCmd ./ (ap.N_gear * ap.Kt * etaCmd)));
            V_req  = I_cmd * ap.Ra + ap.Ke * omegaMotor;
            V_m    = max(-ap.Vmax, min(ap.Vmax, V_req));
            I_m    = max(-ap.Imax, min(ap.Imax, (V_m - ap.Ke * omegaMotor) / ap.Ra));
            sOut   = 0.5 * (1.0 + tanh(((ap.N_gear * ap.Kt * I_m) .* omegaM) / pRef));
            etaOut = (1.0 / ap.eta) + (ap.eta - 1.0 / ap.eta) * sOut;
            tauMotorOut = ap.N_gear * ap.Kt * etaOut .* I_m;
            omegaMdot   = (tauMotorOut - ap.bRef * omegaM - tauSea) / ap.Jref;
            omegaM = omegaM + dtAct * omegaMdot;
            thetaM = thetaM + dtAct * omegaM;
        end
        actState.thetaM = thetaM;
        actState.omegaM = omegaM;
        tauAct = max(-Tmax, min(Tmax, tauSea));
        P_mech = sum(abs(tauAct .* qd));
        P_elec = sum(max(0.0, V_m .* I_m));

    elseif mode == 5
        % Physical servo-hydraulic actuator: semi-implicit bulk-modulus pressure + valve lag
        h = ap.hyd;
        nActSub = 4;
        dtAct = dt / nActSub;
        pLoad  = actState.pLoad;
        uValve = actState.uValve;
        Tlim   = min(Tmax, h.Tmax);
        tauDes = max(-Tlim, min(Tlim, tauCmd));
        pDes   = tauDes / max(h.Ap * h.rArm, 1e-8);

        Ch = h.V0 / max(2.0 * h.beta, 1.0);
        cOverDt = Ch / dtAct;
        alphaV  = dtAct / h.tauValve;
        gammaV  = alphaV / (1.0 + alphaV);
        qFlowMotion = h.Ap * h.rArm * qd;

        Qvalve = zeros(nJ, 1);
        for aSub = 1:nActSub
            dpRatio = max(0.05, 1.0 - sign(uValve) .* (pLoad / h.Ps));
            gQ = h.kv * sqrt(dpRatio);
            uV0 = (uValve / (1.0 + alphaV)) + gammaV * (h.Kp * (pDes / h.Ps) + qFlowMotion ./ max(gQ, 1e-9));
            denomP = cOverDt + h.cLeak + gQ .* gammaV * (h.Kp / h.Ps);
            pNew   = (cOverDt * pLoad + gQ .* uV0 - qFlowMotion) ./ denomP;
            uNew   = uV0 - gammaV * (h.Kp / h.Ps) * pNew;
            satMask = abs(uNew) > 1.0;
            if any(satMask)
                uNew(satMask) = max(-1.0, min(1.0, uNew(satMask)));
                pNew(satMask) = (cOverDt * pLoad(satMask) + gQ(satMask) .* uNew(satMask) - qFlowMotion(satMask)) ./ ...
                                (cOverDt + h.cLeak);
            end
            pLoad  = max(-h.Ps, min(h.Ps, pNew));
            uValve = uNew;
            Qvalve = gQ .* uValve;
        end
        actState.pLoad  = pLoad;
        actState.uValve = uValve;
        tauAct = max(-Tlim, min(Tlim, h.Ap * h.rArm * pLoad - h.damping * qd));
        I_m    = zeros(nJ, 1);
        P_mech = sum(abs(tauAct .* qd));
        P_elec = sum((h.Ps * (abs(Qvalve) + h.cLeak * abs(pLoad))) / h.etaPump);

    else
        % Physical antagonistic McKibben pneumatic artificial muscle pair (mode == 6)
        pn = ap.pneu;
        eps0 = 0.125;
        eps1 = max(0.0, min(0.24, eps0 + (pn.rArm * q) / max(pn.L0, 1e-3)));
        eps2 = max(0.0, min(0.24, eps0 - (pn.rArm * q) / max(pn.L0, 1e-3)));

        aB = 3.0 / (tan(pn.braidAngle)^2);
        bB = 1.0 / (sin(pn.braidAngle)^2);
        f1 = max(0.05, (aB * ((1.0 - eps1).^2) - bB) / max(aB - bB, 1e-3));
        f2 = max(0.05, (aB * ((1.0 - eps2).^2) - bB) / max(aB - bB, 1e-3));

        Tscale = max(pn.Fmax * pn.rArm, 1e-3);
        tauDes = max(-Tmax, min(Tmax, tauCmd));
        pAvg   = min(0.65, 0.22 + 0.32 * min(1.0, abs(tauDes) / Tscale));
        deltaP = (tauDes / Tscale - pAvg .* (f1 - f2)) ./ max(f1 + f2, 0.1);
        p1Cmd  = pn.Ps * max(0.05, min(1.0, pAvg + deltaP));
        p2Cmd  = pn.Ps * max(0.05, min(1.0, pAvg - deltaP));

        nActSub = 4;
        dtAct = dt / nActSub;
        alphaP = dtAct / pn.tauP;
        p1 = actState.pPneu1;
        p2 = actState.pPneu2;
        p1Dot = zeros(nJ, 1);
        p2Dot = zeros(nJ, 1);
        for aSub = 1:nActSub
            p1New = (p1 + alphaP * p1Cmd) / (1.0 + alphaP);
            p2New = (p2 + alphaP * p2Cmd) / (1.0 + alphaP);
            p1Dot = (p1New - p1) / dtAct;
            p2Dot = (p2New - p2) / dtAct;
            p1 = p1New;
            p2 = p2New;
        end
        actState.pPneu1 = p1;
        actState.pPneu2 = p2;

        tauMusc = Tscale * ((p1 / pn.Ps) .* f1 - (p2 / pn.Ps) .* f2);
        tauAct  = max(-Tmax, min(Tmax, tauMusc - pn.dPass * qd - 0.08 * pn.kPass * q));
        I_m     = zeros(nJ, 1);
        P_mech  = sum(abs(tauAct .* qd));
        compWork = pn.Vch * 1.8 * (max(0.0, p1Dot) + max(0.0, p2Dot)) + max(0.0, tauAct .* qd);
        P_elec   = sum(compWork / pn.etaComp);
    end
end
